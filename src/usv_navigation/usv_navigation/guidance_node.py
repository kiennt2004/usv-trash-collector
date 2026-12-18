#!/usr/bin/env python3
"""
Node Dẫn đường & Điều khiển Chuyển động USV (`guidance_node`).

Thay thế / bổ sung chế độ điều khiển quỹ đạo tốc độ thấp thân thiện cho thân tàu
vi sai hai chân vịt `0.55 x 0.32 x 0.20 m` (`2.65 kg`) theo chuẩn REP-103 FLU
(`.agents/rules/usv-ros2.md`, `enable_stamped_cmd_vel: false`, không dùng NumPy):

1. **Path Segment & Reeds-Shepp Cusp Detector**:
   - Nhận quỹ đạo `/plan` (`nav_msgs/msg/Path` từ `SmacPlannerHybrid` `REEDS_SHEPP`).
   - Xác định chiều chuyển động `direction in {+1, -1}` (`+1` tiến, `-1` lùi) qua
     tích vô hướng giữa vector đoạn dịch chuyển `(x_{k+1} - x_k, y_{k+1} - y_k)` và
     hướng mũi tàu nhúng trong tư thế `(cos(yaw_k), sin(yaw_k))`.
   - Phát hiện điểm đảo chiều (cusp): giảm tốc mượt về `|v| < 0.05 m/s` tại đỉnh
     cusp trước khi lật dấu vận tốc để tránh giật cơ khí quanh `v ~ 0`.

2. **Bidirectional ILOS (Integral Line-of-Sight)** tỉ lệ hóa theo `L = 0.55 m`:
   - `lookahead_fwd_m = 1.10` (`2L`), `lookahead_rev_m = 0.60` (`~1L`),
     `ki_sideslip = 0.08` (`1/s`), `anti_windup_emax_m = 0.60`.
   - Sai số lệch ngang `e_y = -(x - x_k)*sin(chi_path) + (y - y_k)*cos(chi_path)`
     (`e_y > 0` khi tàu lệch sang TRÁI đường đi).
   - Bộ tích phân chống bão hòa có điều kiện (Conditional Anti-Windup) triệt tiêu
     độ trôi dạt ngang do dòng chảy mặt nước mà không gây vọt lố khi ở xa đường đi.
   - Bám lùi ổn định không suy biến (`Reverse Singularity`-free): điều khiển hướng
     đuôi tàu `chi_stern_d`, suy ra góc mũi mong muốn `psi_d = wrap_to_pi(chi_stern_d + pi)`.

3. **MRPP Speed Governor (Modified Regulated Pure Pursuit)**:
   - `v_mag = min(v_curvature, v_trash_dist, v_limit)` với `v_cruise = 0.75 m/s`,
     `v_rev_max = 0.32 m/s`, `r_min = 0.45 m`.
   - Giảm tốc theo độ cong cục bộ `|kappa|` trên cửa sổ nhìn trước (kẹp `>= 0.15 m/s`).
   - Giảm tốc tuyến tính chống sóng mũi (`Fn << 0.1`) khi tiếp cận rác từ
     `d_decel_start_m = 2.2 m` (`0.75 m/s`) xuống `d_capture_zone_m = 0.65 m` (`0.25 m/s`).

4. **Co-axial Hull Visual Servoing & 4-Layer Anti-Chattering + Safety Interlock**:
   - `EMERGENCY_STOP`: `person_alert == True` hoặc `system_status == STATUS_FAULT`
     -> cắt tức thời `v = 0.0, w = 0.0` (bỏ qua trễ slew-rate).
   - `VISUAL_CAPTURE` (`d <= 1.4 m`): lọc thông thấp `pan_angle_rad` (`alpha_hull = 0.25`),
     trễ Schmitt `PIVOT_TURN` (`32 deg` / `25 deg`), vùng chết `3.5 deg`, bão hòa mượt
     lớp biên `18.0 deg` (thay cho `sign()`), giới hạn gia tốc `ax_max = 0.80 m/s^2`,
     `az_max = 1.50 rad/s^2`, và nhường quyền sạch sẽ khi `POST_CAPTURE_360_SCAN`.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import List, Optional, Sequence, Tuple

from usv_navigation.mission_utils import yaw_from_quaternion
from usv_navigation.trash_registry import camera_flu_to_base, map_to_base

try:
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import PoseStamped, Twist
    from nav_msgs.msg import Odometry, Path
    from std_msgs.msg import Bool, String

    RCLPY_AVAILABLE = True
except ImportError:  # pragma: no cover - hỗ trợ chạy pytest thuần không cần môi trường ROS 2
    rclpy = None  # type: ignore[assignment]
    Node = object  # type: ignore[assignment,misc]
    PoseStamped = None  # type: ignore[assignment]
    Twist = None  # type: ignore[assignment]
    Odometry = None  # type: ignore[assignment]
    Path = None  # type: ignore[assignment]
    String = None  # type: ignore[assignment]
    Bool = None  # type: ignore[assignment]
    RCLPY_AVAILABLE = False

try:
    from usv_interfaces.msg import DetectedObject, EnvironmentState, MountPoseState

    USV_INTERFACES_AVAILABLE = True
except ImportError:  # pragma: no cover - fallback hằng số hợp đồng dữ liệu khi chưa build msg
    DetectedObject = None  # type: ignore[assignment]
    EnvironmentState = None  # type: ignore[assignment]
    MountPoseState = None  # type: ignore[assignment]
    USV_INTERFACES_AVAILABLE = False

# Hằng số hợp đồng usv_interfaces (khớp DetectedObject.msg & EnvironmentState.msg)
CLASS_TRASH: int = 0
CLASS_OBSTACLE: int = 1
CLASS_PERSON: int = 2

STATUS_READY: int = 0
STATUS_RUNNING: int = 1
STATUS_DEGRADED: int = 2
STATUS_FAULT: int = 3

# Hằng số trạng thái phối hợp với mission_manager_node
MISSION_STATE_SCAN_360: str = "POST_CAPTURE_360_SCAN"
MISSION_STATE_EMERGENCY: str = "EMERGENCY_STOP"

# Chế độ hoạt động của bộ dẫn đường
MODE_IDLE: str = "IDLE"
MODE_DISABLED: str = "DISABLED"
MODE_EMERGENCY_STOP: str = "EMERGENCY_STOP"
MODE_YIELD_SCAN_360: str = "YIELD_SCAN_360"
MODE_ILOS_FORWARD: str = "ILOS_FORWARD"
MODE_ILOS_REVERSE: str = "ILOS_REVERSE"
MODE_CUSP_BRAKE: str = "CUSP_BRAKE"
MODE_VISUAL_CAPTURE: str = "VISUAL_CAPTURE"
MODE_VISUAL_PIVOT: str = "VISUAL_PIVOT"
MODE_GOAL_ALIGN: str = "GOAL_ALIGN"
MODE_GOAL_REACHED: str = "GOAL_REACHED"
MODE_REAR_UNVERIFIED: str = "REAR_UNVERIFIED_HOLD"

Pose2D = Tuple[float, float, float]
Point2D = Tuple[float, float]


def sanitize_finite(value: float, fallback: float = 0.0) -> float:
    """Đảm bảo giá trị thực hữu hạn; thay thế NaN / Inf bằng `fallback`."""
    val = float(value)
    return val if math.isfinite(val) else float(fallback)


def clamp(value: float, low: float, high: float) -> float:
    """Kẹp giá trị số thực hữu hạn vào đoạn `[low, high]`."""
    lo = min(float(low), float(high))
    hi = max(float(low), float(high))
    val = sanitize_finite(value, 0.0)
    if val < lo:
        return lo
    if val > hi:
        return hi
    return val


def wrap_to_pi(angle_rad: float) -> float:
    """Chuẩn hóa góc (rad) về khoảng `(-pi, +pi]` bảo toàn chính xác số thực trong `(-pi, pi]`."""
    ang = sanitize_finite(angle_rad, 0.0)
    if -math.pi < ang <= math.pi:
        return ang
    return math.atan2(math.sin(ang), math.cos(ang))


def slew_limit(current: float, target: float, max_rate: float, dt: float) -> float:
    """Giới hạn tốc độ biến thiên vận tốc theo gia tốc tối đa `max_rate * dt`."""
    cur = sanitize_finite(current, 0.0)
    tgt = sanitize_finite(target, 0.0)
    rate = abs(sanitize_finite(max_rate, 0.0))
    step_dt = max(0.0, sanitize_finite(dt, 0.0))
    if rate <= 0.0 or step_dt <= 0.0:
        return cur
    max_delta = rate * step_dt
    delta = tgt - cur
    if delta > max_delta:
        return cur + max_delta
    if delta < -max_delta:
        return cur - max_delta
    return tgt


def menger_curvature(p0: Point2D, p1: Point2D, p2: Point2D) -> float:
    """
    Tính độ cong Menger `|kappa| = 2 * |cross(P1-P0, P2-P0)| / (|P0P1| * |P1P2| * |P2P0|)`.

    Cho giá trị chính xác `1 / R` với mọi bộ 3 điểm nằm trên cung tròn bán kính `R`
    mà không phụ thuộc NumPy hay mật độ chia lưới.
    """
    ax, ay = float(p0[0]), float(p0[1])
    bx, by = float(p1[0]), float(p1[1])
    cx, cy = float(p2[0]), float(p2[1])

    d_ab = math.hypot(bx - ax, by - ay)
    d_bc = math.hypot(cx - bx, cy - by)
    d_ca = math.hypot(cx - ax, cy - ay)
    denom = d_ab * d_bc * d_ca
    if denom < 1.0e-9:
        return 0.0
    cross = abs((bx - ax) * (cy - ay) - (by - ay) * (cx - ax))
    return (2.0 * cross) / denom


@dataclass
class GuidanceConfig:
    """Bộ tham số cấu hình dẫn đường ILOS + MRPP + Co-axial Visual Servoing cho USV 0.55 m."""

    enabled: bool = True
    control_rate_hz: float = 20.0

    # 1. Kích thước thân tàu & Bidirectional ILOS
    hull_length_m: float = 0.55
    lookahead_fwd_m: float = 1.10
    lookahead_rev_m: float = 0.60
    ki_sideslip: float = 0.08
    anti_windup_emax_m: float = 0.60
    z_int_max: float = 8.0

    # 2. Phát hiện điểm đảo chiều Reeds-Shepp (Cusp) & Tol đích Nav2
    cusp_decel_dist_m: float = 0.80
    cusp_reach_tol_m: float = 0.10
    cusp_switch_speed_m_s: float = 0.05
    goal_xy_tolerance_m: float = 0.16
    goal_yaw_tolerance_rad: float = 0.14
    goal_decel_dist_m: float = 0.80

    # 3. MRPP Speed Governor & nén sóng mũi (Fn << 0.1)
    v_cruise: float = 0.75
    v_rev_max: float = 0.32
    r_min: float = 0.28
    kappa_thresh: float = 0.90
    v_curvature_min: float = 0.15
    d_decel_start_m: float = 2.20
    d_capture_zone_m: float = 0.65
    v_capture: float = 0.25

    # 4. Co-axial Hull Visual Servoing & 4 lớp chống chattering
    enable_coaxial_capture: bool = True
    visual_capture_dist_m: float = 1.40
    alpha_hull: float = 0.25
    pivot_enter_rad: float = math.radians(32.0)
    pivot_exit_rad: float = math.radians(25.0)
    deadband_rad: float = math.radians(3.5)
    saturation_rad: float = math.radians(18.0)
    camera_x_mount_m: float = 0.14
    max_collectible_width_m: float = 0.18
    trash_obs_timeout_sec: float = 0.45
    target_lock_match_radius_m: float = 0.65
    target_lock_timeout_sec: float = 3.0

    # 5. Giới hạn đi lùi khi phía sau chưa được camera xác minh
    rear_gate_enabled: bool = True
    rear_unverified_timeout_sec: float = 6.0
    v_rev_unverified: float = 0.15

    # 5b. Giới hạn vận tốc góc & gia tốc (Slew-rate limiter)
    wz_max: float = 1.00
    ax_max: float = 0.80
    az_max: float = 1.50


@dataclass
class PathSegment:
    """Một đoạn thẳng có hướng trên quỹ đạo Reeds-Shepp `P_k -> P_{k+1}`."""

    x0: float
    y0: float
    yaw0: float
    x1: float
    y1: float
    yaw1: float
    length: float
    chi_path: float
    direction: int  # +1: tiến (forward), -1: lùi (reverse)
    ends_at_cusp: bool = False


@dataclass
class TrashTargetObservation:
    """Quan sát mục tiêu rác gần nhất đã quy chiếu về khung thân tàu `base_link` (FLU)."""

    distance_m: float
    x_base_m: float
    y_base_m: float
    optical_angle_rad: float = 0.0
    timestamp_sec: float = 0.0


@dataclass
class GuidanceStepResult:
    """Kết quả một chu kỳ điều khiển 20 Hz của `GuidanceLawCore`."""

    vx: float
    wz: float
    v_raw: float
    w_raw: float
    mode: str
    should_publish: bool = True
    direction: int = 1
    cross_track_error_m: float = 0.0
    desired_heading_rad: float = 0.0
    heading_error_rad: float = 0.0
    curvature_inv_m: float = 0.0
    z_int: float = 0.0
    phi_cam_filt_rad: float = 0.0
    in_pivot_turn: bool = False
    active_segment_idx: int = 0


@dataclass
class GuidanceLawCore:
    """
    Lõi thuật toán dẫn đường Python thuần (ZERO `numpy`, ZERO `rclpy`).

    Tích hợp khép kín:
      - Phân đoạn Reeds-Shepp & phát hiện điểm đảo chiều (Cusp) dừng mượt `|v| < 0.05 m/s`.
      - Luật dẫn đường Bidirectional ILOS có tích phân chống bão hòa bù dòng chảy ngang.
      - Bộ điều tốc MRPP giảm tốc theo độ cong & khoảng cách tiếp cận rác (triệt sóng mũi).
      - Điều khiển thị giác đồng trục thân tàu - cổ servo 4 lớp chống chattering & ngắt khẩn cấp.
    """

    config: GuidanceConfig = field(default_factory=GuidanceConfig)

    segments: List[PathSegment] = field(default_factory=list, init=False)
    active_seg_idx: int = field(default=0, init=False)
    z_int: float = field(default=0.0, init=False)

    current_vx: float = field(default=0.0, init=False)
    current_wz: float = field(default=0.0, init=False)
    last_step_sec: Optional[float] = field(default=None, init=False)

    raw_pan_rad: float = field(default=0.0, init=False)
    phi_cam_filt: float = field(default=0.0, init=False)
    optical_err_filt: float = field(default=0.0, init=False)
    is_pan_moving: bool = field(default=False, init=False)
    in_pivot_turn: bool = field(default=False, init=False)

    latest_trash: Optional[TrashTargetObservation] = field(default=None, init=False)
    # Cổng an toàn đi lùi: phía sau đã được camera nhìn trong vài giây gần đây hay chưa
    rear_clear: bool = field(default=True, init=False)
    reverse_requested: bool = field(default=False, init=False)
    _rear_wait_start_sec: Optional[float] = field(default=None, init=False)
    locked_target_map: Optional[Point2D] = field(default=None, init=False)
    locked_target_ts_sec: float = field(default=0.0, init=False)
    emergency_stop: bool = field(default=False, init=False)
    mission_state: str = field(default="", init=False)

    # -------------------- 1. Phân đoạn đường đi & Cusp Detector --------------------

    @staticmethod
    def build_segments(
        poses: Sequence[Pose2D],
        min_segment_len_m: float = 1.0e-4,
    ) -> List[PathSegment]:
        """
        Chuyển danh sách tư thế `[(x_k, y_k, yaw_k), ...]` từ `SmacPlannerHybrid` thành chuỗi
        `PathSegment` kèm chiều tiến/lùi `direction in {+1, -1}` và cờ đỉnh đảo chiều `ends_at_cusp`.
        """
        cleaned: List[Pose2D] = []
        for x, y, yaw in poses:
            fx, fy, fyaw = float(x), float(y), float(yaw)
            if not (math.isfinite(fx) and math.isfinite(fy) and math.isfinite(fyaw)):
                continue
            if not cleaned:
                cleaned.append((fx, fy, wrap_to_pi(fyaw)))
                continue
            px, py, _ = cleaned[-1]
            if math.hypot(fx - px, fy - py) >= min_segment_len_m:
                cleaned.append((fx, fy, wrap_to_pi(fyaw)))
            else:
                # Cập nhật góc hướng cuối nếu hai điểm trùng vị trí
                cleaned[-1] = (px, py, wrap_to_pi(fyaw))

        if len(cleaned) < 2:
            return []

        segs: List[PathSegment] = []
        for k in range(len(cleaned) - 1):
            x0, y0, yaw0 = cleaned[k]
            x1, y1, yaw1 = cleaned[k + 1]
            dx = x1 - x0
            dy = y1 - y0
            length = math.hypot(dx, dy)
            if length < min_segment_len_m:
                continue
            chi_path = math.atan2(dy, dx)
            # Tích vô hướng giữa vector dịch chuyển và vector mũi tàu nhúng trong pose_k
            dot = dx * math.cos(yaw0) + dy * math.sin(yaw0)
            if abs(dot) < 1.0e-9:
                dot = dx * math.cos(yaw1) + dy * math.sin(yaw1)
            direction = 1 if dot >= 0.0 else -1
            segs.append(
                PathSegment(
                    x0=x0,
                    y0=y0,
                    yaw0=yaw0,
                    x1=x1,
                    y1=y1,
                    yaw1=yaw1,
                    length=length,
                    chi_path=chi_path,
                    direction=direction,
                    ends_at_cusp=False,
                )
            )

        for k in range(len(segs) - 1):
            if segs[k].direction != segs[k + 1].direction:
                segs[k].ends_at_cusp = True

        return segs

    def set_path(
        self,
        poses: Sequence[Pose2D],
        robot_pose: Optional[Pose2D] = None,
        reset_integrator: bool = False,
    ) -> int:
        """
        Nạp quỹ đạo mới từ `/plan`. Giữ liên tục vận tốc slew và bộ tích phân dòng chảy
        `z_int` khi Nav2 tái lập kế hoạch cùng chiều ở 1 Hz.
        """
        prev_dir: Optional[int] = None
        if self.segments and 0 <= self.active_seg_idx < len(self.segments):
            prev_dir = self.segments[self.active_seg_idx].direction

        self.segments = self.build_segments(poses)
        self.active_seg_idx = 0

        if not self.segments:
            self.z_int = 0.0
            return 0

        # Nếu biết vị trí tàu hiện tại, bám vào đoạn gần nhất TRƯỚC đỉnh cusp đầu tiên
        # để không nhảy cóc qua nhánh đảo chiều K-turn có tọa độ chồng lấp.
        if robot_pose is not None:
            rx, ry = float(robot_pose[0]), float(robot_pose[1])
            first_cusp = self._next_regime_end_idx(0)
            best_idx = 0
            best_dist = float("inf")
            for idx in range(0, first_cusp + 1):
                seg = self.segments[idx]
                s = clamp(self._along_track(rx, ry, seg), 0.0, seg.length)
                px = seg.x0 + s * math.cos(seg.chi_path)
                py = seg.y0 + s * math.sin(seg.chi_path)
                dist = math.hypot(rx - px, ry - py)
                if dist < best_dist:
                    best_dist = dist
                    best_idx = idx
            self.active_seg_idx = best_idx

        new_dir = self.segments[self.active_seg_idx].direction
        if reset_integrator or (prev_dir is not None and prev_dir != new_dir):
            self.z_int = 0.0

        return len(self.segments)

    def clear_path(self) -> None:
        """Xóa quỹ đạo đang bám."""
        self.segments = []
        self.active_seg_idx = 0

    def get_cusp_indices(self) -> List[int]:
        """Trả về danh sách chỉ số đoạn `k` kết thúc tại một đỉnh đảo chiều (cusp)."""
        return [idx for idx, seg in enumerate(self.segments) if seg.ends_at_cusp]

    @staticmethod
    def _along_track(x: float, y: float, seg: PathSegment) -> float:
        return (x - seg.x0) * math.cos(seg.chi_path) + (y - seg.y0) * math.sin(seg.chi_path)

    @staticmethod
    def compute_cross_track_error(x: float, y: float, seg: PathSegment) -> float:
        """
        Sai số lệch ngang `e_y` đối với đoạn `P_k -> P_{k+1}`:
        `e_y = -(x - x_k)*sin(chi_path) + (y - y_k)*cos(chi_path)` (`e_y > 0`: lệch TRÁI).
        """
        return -(float(x) - seg.x0) * math.sin(seg.chi_path) + (
            float(y) - seg.y0
        ) * math.cos(seg.chi_path)

    def _next_regime_end_idx(self, start_idx: int) -> int:
        """Tìm chỉ số đoạn cuối của nhánh cùng chiều hiện tại (đỉnh cusp tiếp theo hoặc đích cuối)."""
        if not self.segments:
            return 0
        idx = max(0, min(int(start_idx), len(self.segments) - 1))
        while idx < len(self.segments) - 1:
            if self.segments[idx].ends_at_cusp:
                return idx
            idx += 1
        return len(self.segments) - 1

    def _advance_non_cusp_segments(self, x: float, y: float) -> Tuple[int, float]:
        """
        Tiến chỉ số `active_seg_idx` dọc theo các đoạn cùng chiều mà KHÔNG vượt qua đỉnh cusp.
        Trả về `(regime_end_idx, s_current)`.
        """
        regime_end = self._next_regime_end_idx(self.active_seg_idx)
        while self.active_seg_idx < regime_end:
            seg = self.segments[self.active_seg_idx]
            s = self._along_track(x, y, seg)
            if s >= seg.length:
                self.active_seg_idx += 1
                continue
            # Cho phép chuyển mượt tại góc gãy nội bộ khi đã sát đỉnh P_{k+1} và chiếu dương lên đoạn kế
            if s >= seg.length - 0.12:
                next_seg = self.segments[self.active_seg_idx + 1]
                if self._along_track(x, y, next_seg) >= 0.0:
                    self.active_seg_idx += 1
                    continue
            break

        cur_seg = self.segments[self.active_seg_idx]
        return (regime_end, self._along_track(x, y, cur_seg))

    def _remaining_distance_to_idx(self, s_cur: float, end_idx: int) -> float:
        """Tổng chiều dài cung còn lại từ hình chiếu hiện tại `s_cur` tới cuối đoạn `end_idx`."""
        cur_seg = self.segments[self.active_seg_idx]
        rem = max(0.0, cur_seg.length - max(0.0, s_cur))
        for idx in range(self.active_seg_idx + 1, end_idx + 1):
            rem += self.segments[idx].length
        return rem

    def _sample_point_along_regime(
        self,
        s_start_on_active: float,
        arc_offset_m: float,
        end_idx: int,
    ) -> Point2D:
        """Lấy tọa độ điểm trên nhánh cùng chiều cách vị trí chiếu hiện tại một cung `arc_offset_m`."""
        idx = self.active_seg_idx
        seg = self.segments[idx]
        s_pos = clamp(s_start_on_active, 0.0, seg.length) + max(0.0, arc_offset_m)

        while idx < end_idx and s_pos > seg.length:
            s_pos -= seg.length
            idx += 1
            seg = self.segments[idx]

        s_clamped = clamp(s_pos, 0.0, seg.length)
        px = seg.x0 + s_clamped * math.cos(seg.chi_path)
        py = seg.y0 + s_clamped * math.sin(seg.chi_path)
        return (px, py)

    # -------------------- 2. Bidirectional ILOS + Anti-Windup --------------------

    def compute_ilos_heading(
        self,
        x: float,
        y: float,
        seg: PathSegment,
        dt: float,
    ) -> Tuple[float, float, float]:
        """
        Tính `(psi_d, e_y, z_int)` theo luật dẫn đường Bidirectional ILOS:
          - Tiến (`direction = +1`):
            `psi_d = wrap_to_pi(chi_path - atan2(e_y + ki * z_int, lookahead_fwd_m))`
          - Lùi (`direction = -1`, vector vận tốc hướng dọc đuôi tàu `psi + pi`):
            `chi_stern_d = chi_path - atan2(e_y + ki * z_int, lookahead_rev_m)`
            `psi_d = wrap_to_pi(chi_stern_d + pi)`
        """
        e_y = self.compute_cross_track_error(x, y, seg)
        delta = max(
            1.0e-3,
            self.config.lookahead_fwd_m
            if seg.direction >= 0
            else self.config.lookahead_rev_m,
        )
        ki = self.config.ki_sideslip

        if abs(e_y) <= self.config.anti_windup_emax_m:
            denom = delta * delta + (e_y + ki * self.z_int) ** 2
            z_dot = (delta * e_y) / max(denom, 1.0e-9)
        else:
            z_dot = 0.0

        step_dt = max(0.0, sanitize_finite(dt, 0.0))
        if step_dt > 0.0 and self.config.z_int_max > 0.0:
            self.z_int = clamp(
                self.z_int + z_dot * step_dt,
                -self.config.z_int_max,
                self.config.z_int_max,
            )

        los_corr = math.atan2(e_y + ki * self.z_int, delta)
        if seg.direction >= 0:
            psi_d = wrap_to_pi(seg.chi_path - los_corr)
        else:
            chi_stern_d = seg.chi_path - los_corr
            psi_d = wrap_to_pi(chi_stern_d + math.pi)

        return (psi_d, e_y, self.z_int)

    # -------------------- 3. MRPP Speed Governor --------------------

    def estimate_lookahead_curvature(self, x: float, y: float) -> float:
        """
        Ước lượng độ cong cục bộ `|kappa|` (`1/m`) trên cửa sổ nhìn trước của nhánh hiện tại
        (dừng tại đỉnh cusp để không nhầm góc lật 180° của cusp thành cua gắt ngang).
        """
        if not self.segments or not (0 <= self.active_seg_idx < len(self.segments)):
            return 0.0

        regime_end = self._next_regime_end_idx(self.active_seg_idx)
        cur_seg = self.segments[self.active_seg_idx]
        s_cur = clamp(self._along_track(x, y, cur_seg), 0.0, cur_seg.length)
        rem = self._remaining_distance_to_idx(s_cur, regime_end)
        lookahead_win = max(
            0.30,
            self.config.lookahead_fwd_m
            if cur_seg.direction >= 0
            else self.config.lookahead_rev_m,
        )
        window = min(rem, lookahead_win)
        if window < 0.08 or self.active_seg_idx == regime_end:
            return 0.0

        p0 = self._sample_point_along_regime(s_cur, 0.0, regime_end)
        p_q1 = self._sample_point_along_regime(s_cur, 0.25 * window, regime_end)
        p_mid = self._sample_point_along_regime(s_cur, 0.50 * window, regime_end)
        p_q3 = self._sample_point_along_regime(s_cur, 0.75 * window, regime_end)
        p_end = self._sample_point_along_regime(s_cur, window, regime_end)

        k_full = menger_curvature(p0, p_mid, p_end)
        k_near = menger_curvature(p0, p_q1, p_mid)
        k_far = menger_curvature(p_mid, p_q3, p_end)
        return max(k_full, k_near, k_far)

    def compute_mrpp_speed(
        self,
        abs_kappa: float,
        trash_dist_m: Optional[float] = None,
        direction: int = 1,
    ) -> float:
        """
        Tính độ lớn vận tốc dài `v_mag = min(v_curvature, v_trash_dist, v_limit)`:
          - Điều tiết độ cong: `v_cruise * (kappa_thresh / |kappa|)` khi `|kappa| > kappa_thresh`
            (kẹp dưới tại `v_curvature_min = 0.15 m/s`).
          - Giảm tốc tuyến tính nén sóng mũi (`Fn << 0.1`) từ `d_decel_start_m = 2.2 m`
            (`v_cruise = 0.75 m/s`) xuống `d_capture_zone_m = 0.65 m` (`v_capture = 0.25 m/s`).
          - Kẹp trần theo chiều chuyển động: `0.75 m/s` (tiến) hoặc `0.32 m/s` (lùi).
        """
        v_limit = self.config.v_cruise if direction >= 0 else self.config.v_rev_max
        kappa = abs(sanitize_finite(abs_kappa, 0.0))

        if kappa > self.config.kappa_thresh and self.config.kappa_thresh > 0.0:
            v_curvature = max(
                self.config.v_curvature_min,
                self.config.v_cruise * (self.config.kappa_thresh / kappa),
            )
        else:
            v_curvature = self.config.v_cruise

        if trash_dist_m is None or not math.isfinite(float(trash_dist_m)):
            v_trash_dist = self.config.v_cruise
        else:
            d = max(0.0, float(trash_dist_m))
            if d >= self.config.d_decel_start_m:
                v_trash_dist = self.config.v_cruise
            elif d <= self.config.d_capture_zone_m:
                v_trash_dist = self.config.v_capture
            else:
                span = max(
                    self.config.d_decel_start_m - self.config.d_capture_zone_m,
                    1.0e-6,
                )
                ratio = (d - self.config.d_capture_zone_m) / span
                v_trash_dist = self.config.v_capture + ratio * (
                    self.config.v_cruise - self.config.v_capture
                )

        return max(0.0, min(v_curvature, v_trash_dist, v_limit))

    # -------------------- 4. Co-axial Visual Servoing & Safety --------------------

    def update_mount_state(
        self,
        pan_angle_rad: float,
        is_pan_moving: bool = False,
    ) -> float:
        """
        Cập nhật góc cổ servo ST3215 (`pan_angle_rad`) từ `/usv/camera_mount_state` và
        lọc thông thấp bậc 1 (`alpha_hull = 0.25`) để tách băng thông khỏi vòng servo 50 Hz.
        """
        self.raw_pan_rad = sanitize_finite(pan_angle_rad, 0.0)
        self.is_pan_moving = bool(is_pan_moving)
        alpha = clamp(self.config.alpha_hull, 0.0, 1.0)
        self.phi_cam_filt = alpha * self.raw_pan_rad + (1.0 - alpha) * self.phi_cam_filt
        return self.phi_cam_filt

    def update_safety_state(
        self,
        person_alert: bool = False,
        system_status: int = STATUS_RUNNING,
    ) -> bool:
        """
        Kiểm tra khóa liên động an toàn (`person_alert` hoặc `STATUS_FAULT`).
        Khi kích hoạt, xóa tức thời bộ nhớ slew-rate về `(0.0, 0.0)` không trễ!
        """
        is_fault = bool(person_alert) or (int(system_status) == STATUS_FAULT)
        self.emergency_stop = is_fault
        if is_fault:
            self.current_vx = 0.0
            self.current_wz = 0.0
            self.in_pivot_turn = False
        return self.emergency_stop

    def update_locked_target(
        self,
        x_map: Optional[float],
        y_map: Optional[float],
        now_sec: float = 0.0,
    ) -> None:
        """
        Cập nhật (hoặc mở khóa khi truyền `None` / NaN / Inf) tọa độ mục tiêu rác Stage 2
        đang được `mission_manager` khóa trên khung `map` để tránh bị rác phụ bên cạnh cướp lái.
        """
        if x_map is None or y_map is None:
            self.locked_target_map = None
            self.locked_target_ts_sec = 0.0
            return
        fx, fy = float(x_map), float(y_map)
        if not (math.isfinite(fx) and math.isfinite(fy)):
            self.locked_target_map = None
            self.locked_target_ts_sec = 0.0
            return
        self.locked_target_map = (fx, fy)
        self.locked_target_ts_sec = sanitize_finite(now_sec, 0.0)

    def _is_target_lock_active(self, now_sec: float) -> bool:
        """Kiểm tra khóa mục tiêu Stage 2 còn hiệu lực theo `target_lock_timeout_sec`."""
        if self.locked_target_map is None:
            return False
        now = sanitize_finite(now_sec, 0.0)
        if (now - self.locked_target_ts_sec) > self.config.target_lock_timeout_sec:
            self.locked_target_map = None
            self.locked_target_ts_sec = 0.0
            return False
        return True

    def update_mission_state(self, mission_state: str) -> None:
        """
        Đồng bộ trạng thái từ `/usv/mission_state`.
        Khi vào `POST_CAPTURE_360_SCAN`, giải phóng quỹ đạo cũ, xóa khóa mục tiêu và nhường `/cmd_vel` sạch sẽ.
        """
        state_str = (mission_state or "").strip()
        self.mission_state = state_str
        if state_str == MISSION_STATE_SCAN_360:
            self.clear_path()
            self.update_locked_target(None, None)
            self.current_vx = 0.0
            self.current_wz = 0.0
            self.in_pivot_turn = False
            self.z_int = 0.0
            self.latest_trash = None
            self.optical_err_filt = 0.0
        elif state_str == MISSION_STATE_EMERGENCY:
            self.current_vx = 0.0
            self.current_wz = 0.0
            self.in_pivot_turn = False

    def update_trash_observation(
        self,
        distance_m: Optional[float],
        optical_angle_rad: float = 0.0,
        x_base_m: Optional[float] = None,
        y_base_m: Optional[float] = None,
        now_sec: float = 0.0,
    ) -> None:
        """Cập nhật trực tiếp mục tiêu rác gần nhất (hoặc truyền `None` khi hết rác)."""
        if distance_m is None or not math.isfinite(float(distance_m)):
            self.latest_trash = None
            self.optical_err_filt = 0.0
            return

        dist = max(0.0, float(distance_m))
        opt_ang = sanitize_finite(optical_angle_rad, 0.0)
        xb = float(x_base_m) if x_base_m is not None else dist * math.cos(self.raw_pan_rad + opt_ang)
        yb = float(y_base_m) if y_base_m is not None else dist * math.sin(self.raw_pan_rad + opt_ang)

        alpha = clamp(self.config.alpha_hull, 0.0, 1.0)
        if abs(opt_ang) < 1.0e-12 and abs(self.optical_err_filt) < 1.0e-12:
            self.optical_err_filt = 0.0
        else:
            self.optical_err_filt = alpha * opt_ang + (1.0 - alpha) * self.optical_err_filt

        self.latest_trash = TrashTargetObservation(
            distance_m=dist,
            x_base_m=xb,
            y_base_m=yb,
            optical_angle_rad=opt_ang,
            timestamp_sec=sanitize_finite(now_sec, 0.0),
        )

    def ingest_env_objects(
        self,
        objects: Sequence[object],
        frame_id: str = "camera_link",
        robot_pose: Optional[Pose2D] = None,
        now_sec: float = 0.0,
    ) -> Optional[TrashTargetObservation]:
        """
        Trích xuất mục tiêu `CLASS_TRASH` hợp lệ từ danh sách `DetectedObject` của `/usv/env_state`
        và quy đổi về `base_link` (FLU):
          - Nếu đang có khóa mục tiêu Stage 2 còn hạn (`<= target_lock_timeout_sec`) và có
            `robot_pose`, ưu tiên chọn mảnh rác khớp gần nhất trong bán kính `target_lock_match_radius_m`
            quanh mục tiêu khóa (và bỏ qua rác vãng lai gần hơn nằm ngoài bán kính khớp!).
          - Nếu không có khóa mục tiêu (hoặc chưa có `robot_pose`), chọn mảnh rác gần tàu nhất.
        """
        fid = (frame_id or "camera_link").strip().lstrip("/")
        ts = sanitize_finite(now_sec, 0.0)
        candidates: List[TrashTargetObservation] = []

        for obj in objects:
            if int(getattr(obj, "class_id", -1)) != CLASS_TRASH:
                continue
            if not bool(getattr(obj, "range_valid", False)):
                continue
            size_valid = bool(getattr(obj, "size_valid", False))
            width_m = float(getattr(obj, "width_plane_m", 0.0))
            if size_valid and width_m > self.config.max_collectible_width_m:
                continue

            xm = float(getattr(obj, "x_m", 0.0))
            ym = float(getattr(obj, "y_m", 0.0))
            if not (math.isfinite(xm) and math.isfinite(ym)):
                continue

            opt_ang = 0.0
            if fid == "base_link":
                xb, yb = xm, ym
                opt_ang = wrap_to_pi(math.atan2(yb, xb) - self.raw_pan_rad)
            elif fid in ("map", "odom"):
                if robot_pose is None:
                    continue
                xb, yb = map_to_base(xm, ym, robot_pose)
                opt_ang = wrap_to_pi(math.atan2(yb, xb) - self.raw_pan_rad)
            else:
                xb, yb = camera_flu_to_base(
                    xm,
                    ym,
                    self.raw_pan_rad,
                    cam_x_mount_m=self.config.camera_x_mount_m,
                )
                opt_ang = math.atan2(ym, xm) if (abs(xm) > 1.0e-6 or abs(ym) > 1.0e-6) else 0.0

            if xb < -0.10:
                # Bỏ qua mảnh rác đã trôi hẳn ra phía sau khoang mũi tàu
                continue

            dist = math.hypot(xb, yb)
            candidates.append(
                TrashTargetObservation(
                    distance_m=dist,
                    x_base_m=xb,
                    y_base_m=yb,
                    optical_angle_rad=opt_ang,
                    timestamp_sec=ts,
                )
            )

        best_obs: Optional[TrashTargetObservation] = None
        if self._is_target_lock_active(ts) and robot_pose is not None:
            assert self.locked_target_map is not None
            lx_base, ly_base = map_to_base(
                self.locked_target_map[0],
                self.locked_target_map[1],
                robot_pose,
            )
            best_lock_err = self.config.target_lock_match_radius_m
            for cand in candidates:
                lock_err = math.hypot(cand.x_base_m - lx_base, cand.y_base_m - ly_base)
                if lock_err <= best_lock_err:
                    best_lock_err = lock_err
                    best_obs = cand
        else:
            for cand in candidates:
                if best_obs is None or cand.distance_m < best_obs.distance_m:
                    best_obs = cand

        if best_obs is not None:
            self.update_trash_observation(
                distance_m=best_obs.distance_m,
                optical_angle_rad=best_obs.optical_angle_rad,
                x_base_m=best_obs.x_base_m,
                y_base_m=best_obs.y_base_m,
                now_sec=ts,
            )
        elif not self.is_pan_moving:
            # Khi cổ servo đứng yên mà không có mục tiêu hợp lệ (hoặc chỉ có rác vãng lai ngoài khóa)
            # -> xóa quan sát cũ để tàu không bị kéo chệch khỏi mục tiêu Stage 2 đang khóa!
            self.update_trash_observation(None, now_sec=ts)

        return self.latest_trash

    def compute_coaxial_visual_command(
        self,
        heading_err_override: Optional[float] = None,
    ) -> Tuple[float, float, float, bool]:
        """
        Tính `(v_raw, w_raw, heading_err, in_pivot_turn)` cho chế độ `VISUAL_CAPTURE`
        với 4 lớp chống chattering:
          1. `phi_cam_filt` đã qua bộ lọc thông thấp `alpha_hull = 0.25`.
          2. Trễ Schmitt quanh `30 deg`: vào `PIVOT_TURN` (`v = 0`) khi `|phi_cam_filt| > 32 deg`,
             thoát về tiến thu gom mượt (`v = v_capture`) chỉ khi `|phi_cam_filt| < 25 deg`.
          3. Vùng chết (Deadband): `|heading_err| <= 3.5 deg` -> `w_raw = 0.0`.
          4. Bão hòa lớp biên mượt: `w_raw = wz_max * clamp(heading_err / radians(18.0), -1, 1)`.
        """
        abs_phi = abs(self.phi_cam_filt)
        if not self.in_pivot_turn and abs_phi > self.config.pivot_enter_rad:
            self.in_pivot_turn = True
        elif self.in_pivot_turn and abs_phi < self.config.pivot_exit_rad:
            self.in_pivot_turn = False

        v_raw = 0.0 if self.in_pivot_turn else self.config.v_capture

        if heading_err_override is not None:
            heading_err = wrap_to_pi(heading_err_override)
        else:
            heading_err = wrap_to_pi(self.phi_cam_filt + self.optical_err_filt)

        if abs(heading_err) <= self.config.deadband_rad:
            w_raw = 0.0
        else:
            sat_rad = max(self.config.saturation_rad, 1.0e-6)
            w_raw = self.config.wz_max * max(-1.0, min(1.0, heading_err / sat_rad))

        return (v_raw, w_raw, heading_err, self.in_pivot_turn)

    # -------------------- 5. Chu kỳ Điều khiển Tổng hợp 20 Hz --------------------

    def _resolve_dt(self, now_sec: float, dt_override: Optional[float]) -> float:
        default_dt = 1.0 / max(self.config.control_rate_hz, 1.0)
        if dt_override is not None:
            dt = max(0.0, sanitize_finite(dt_override, default_dt))
            self.last_step_sec = sanitize_finite(now_sec, 0.0)
            return dt
        now = sanitize_finite(now_sec, 0.0)
        if self.last_step_sec is None:
            dt = default_dt
        else:
            raw_dt = now - self.last_step_sec
            dt = clamp(raw_dt, 0.0, 0.50) if raw_dt >= 0.0 else default_dt
        self.last_step_sec = now
        return dt

    def _apply_slew(self, v_target: float, w_target: float, dt: float) -> Tuple[float, float]:
        # Bảo vệ đảo dấu vận tốc dài: luôn ép giảm tốc qua |v| < cusp_switch_speed_m_s trước khi đổi dấu
        v_goal = sanitize_finite(v_target, 0.0)
        if (
            self.current_vx * v_goal < 0.0
            and abs(self.current_vx) >= self.config.cusp_switch_speed_m_s
        ):
            v_goal = 0.0

        self.current_vx = clamp(
            slew_limit(self.current_vx, v_goal, self.config.ax_max, dt),
            -self.config.v_rev_max,
            self.config.v_cruise,
        )
        self.current_wz = clamp(
            slew_limit(self.current_wz, w_target, self.config.az_max, dt),
            -self.config.wz_max,
            self.config.wz_max,
        )
        return (self.current_vx, self.current_wz)

    def step(
        self,
        robot_pose: Optional[Pose2D],
        now_sec: float,
        dt_override: Optional[float] = None,
    ) -> GuidanceStepResult:
        """Thực thi một nhịp dẫn đường 20 Hz theo thứ tự ưu tiên an toàn & nhiệm vụ."""
        if not self.config.enabled:
            self.current_vx = 0.0
            self.current_wz = 0.0
            return GuidanceStepResult(
                vx=0.0,
                wz=0.0,
                v_raw=0.0,
                w_raw=0.0,
                mode=MODE_DISABLED,
                should_publish=False,
                phi_cam_filt_rad=self.phi_cam_filt,
            )

        # Ưu tiên 1: Ngắt khẩn cấp (person_alert / STATUS_FAULT / EMERGENCY_STOP) - KHÔNG TRỄ SLEW!
        if self.emergency_stop or self.mission_state == MISSION_STATE_EMERGENCY:
            self.current_vx = 0.0
            self.current_wz = 0.0
            self.in_pivot_turn = False
            self.last_step_sec = sanitize_finite(now_sec, 0.0)
            return GuidanceStepResult(
                vx=0.0,
                wz=0.0,
                v_raw=0.0,
                w_raw=0.0,
                mode=MODE_EMERGENCY_STOP,
                should_publish=True,
                phi_cam_filt_rad=self.phi_cam_filt,
            )

        # Ưu tiên 2: Nhường quyền điều khiển /cmd_vel cho mission_manager khi quét 360° tại chỗ
        if self.mission_state == MISSION_STATE_SCAN_360:
            self.current_vx = 0.0
            self.current_wz = 0.0
            self.in_pivot_turn = False
            self.last_step_sec = sanitize_finite(now_sec, 0.0)
            return GuidanceStepResult(
                vx=0.0,
                wz=0.0,
                v_raw=0.0,
                w_raw=0.0,
                mode=MODE_YIELD_SCAN_360,
                should_publish=False,
                phi_cam_filt_rad=self.phi_cam_filt,
            )

        dt = self._resolve_dt(now_sec, dt_override)
        now = sanitize_finite(now_sec, 0.0)

        # Kiểm tra hạn khóa mục tiêu Stage 2 và loại bỏ quan sát rác vãng lai ngoài bán kính khóa
        if self._is_target_lock_active(now) and robot_pose is not None and self.latest_trash is not None:
            assert self.locked_target_map is not None
            lx_b, ly_b = map_to_base(
                self.locked_target_map[0],
                self.locked_target_map[1],
                robot_pose,
            )
            if (
                math.hypot(self.latest_trash.x_base_m - lx_b, self.latest_trash.y_base_m - ly_b)
                > self.config.target_lock_match_radius_m
            ):
                self.latest_trash = None
                self.optical_err_filt = 0.0

        # Hết hạn quan sát rác quá cũ
        if (
            self.latest_trash is not None
            and (now - self.latest_trash.timestamp_sec) > self.config.trash_obs_timeout_sec
        ):
            self.latest_trash = None
            self.optical_err_filt = 0.0

        active_trash = self.latest_trash

        # Ưu tiên 3: Chế độ VISUAL_CAPTURE đồng trục khi có rác trong tầm <= 1.4 m
        if (
            self.config.enable_coaxial_capture
            and active_trash is not None
            and active_trash.distance_m <= self.config.visual_capture_dist_m
        ):
            v_raw, w_raw, h_err, in_pivot = self.compute_coaxial_visual_command()
            vx, wz = self._apply_slew(v_raw, w_raw, dt)
            return GuidanceStepResult(
                vx=vx,
                wz=wz,
                v_raw=v_raw,
                w_raw=w_raw,
                mode=MODE_VISUAL_PIVOT if in_pivot else MODE_VISUAL_CAPTURE,
                should_publish=True,
                direction=1,
                heading_error_rad=h_err,
                z_int=self.z_int,
                phi_cam_filt_rad=self.phi_cam_filt,
                in_pivot_turn=in_pivot,
                active_segment_idx=self.active_seg_idx,
            )

        # Khi rời khỏi vùng VISUAL_CAPTURE, hạ cờ trễ pivot
        self.in_pivot_turn = False

        # Chưa có /odom hoặc chưa có quỹ đạo /plan
        if robot_pose is None or not self.segments:
            was_moving = abs(self.current_vx) > 1.0e-6 or abs(self.current_wz) > 1.0e-6
            vx, wz = self._apply_slew(0.0, 0.0, dt)
            return GuidanceStepResult(
                vx=vx,
                wz=wz,
                v_raw=0.0,
                w_raw=0.0,
                mode=MODE_IDLE,
                should_publish=was_moving,
                z_int=self.z_int,
                phi_cam_filt_rad=self.phi_cam_filt,
            )

        rx = sanitize_finite(robot_pose[0], 0.0)
        ry = sanitize_finite(robot_pose[1], 0.0)
        rpsi = wrap_to_pi(robot_pose[2])

        regime_end, s_cur = self._advance_non_cusp_segments(rx, ry)
        rem_dist = self._remaining_distance_to_idx(s_cur, regime_end)
        end_seg = self.segments[regime_end]

        # Kiểm tra chạm đỉnh đảo chiều Reeds-Shepp (Cusp)
        if end_seg.ends_at_cusp:
            at_cusp = rem_dist <= self.config.cusp_reach_tol_m or (
                self.active_seg_idx == regime_end
                and s_cur >= end_seg.length - self.config.cusp_reach_tol_m
            )
            if at_cusp:
                if abs(self.current_vx) < self.config.cusp_switch_speed_m_s:
                    # Tàu đã giảm tốc an toàn về |v| < 0.05 m/s -> chuyển qua đỉnh cusp sang nhánh mới!
                    self.active_seg_idx = regime_end + 1
                    self.z_int = 0.0
                    regime_end, s_cur = self._advance_non_cusp_segments(rx, ry)
                    rem_dist = self._remaining_distance_to_idx(s_cur, regime_end)
                    end_seg = self.segments[regime_end]
                else:
                    vx, wz = self._apply_slew(0.0, 0.0, dt)
                    return GuidanceStepResult(
                        vx=vx,
                        wz=wz,
                        v_raw=0.0,
                        w_raw=0.0,
                        mode=MODE_CUSP_BRAKE,
                        should_publish=True,
                        direction=self.segments[self.active_seg_idx].direction,
                        z_int=self.z_int,
                        phi_cam_filt_rad=self.phi_cam_filt,
                        active_segment_idx=self.active_seg_idx,
                    )

        # Kiểm tra cập đích cuối của quỹ đạo /plan (khớp SimpleGoalChecker của Nav2)
        if not end_seg.ends_at_cusp and rem_dist <= self.config.goal_xy_tolerance_m:
            goal_yaw = self.segments[-1].yaw1
            yaw_err = wrap_to_pi(goal_yaw - rpsi)
            if abs(yaw_err) <= self.config.goal_yaw_tolerance_rad:
                w_raw = 0.0
                mode = MODE_GOAL_REACHED
            else:
                sat_rad = max(self.config.saturation_rad, 1.0e-6)
                w_raw = self.config.wz_max * clamp(yaw_err / sat_rad, -1.0, 1.0)
                mode = MODE_GOAL_ALIGN
            vx, wz = self._apply_slew(0.0, w_raw, dt)
            return GuidanceStepResult(
                vx=vx,
                wz=wz,
                v_raw=0.0,
                w_raw=w_raw,
                mode=mode,
                should_publish=True,
                direction=self.segments[self.active_seg_idx].direction,
                desired_heading_rad=goal_yaw,
                heading_error_rad=yaw_err,
                z_int=self.z_int,
                phi_cam_filt_rad=self.phi_cam_filt,
                active_segment_idx=self.active_seg_idx,
            )

        # Ưu tiên 4: Bám quỹ đạo Bidirectional ILOS + Điều tốc MRPP
        seg = self.segments[self.active_seg_idx]
        psi_d, e_y, z_val = self.compute_ilos_heading(rx, ry, seg, dt)
        heading_err = wrap_to_pi(psi_d - rpsi)
        sat_rad = max(self.config.saturation_rad, 1.0e-6)
        w_raw = self.config.wz_max * clamp(heading_err / sat_rad, -1.0, 1.0)

        abs_kappa = self.estimate_lookahead_curvature(rx, ry)
        trash_dist = active_trash.distance_m if active_trash is not None else None
        v_mag = self.compute_mrpp_speed(
            abs_kappa=abs_kappa,
            trash_dist_m=trash_dist,
            direction=seg.direction,
        )

        # Đường bao giảm tốc mượt khi tiến vào đỉnh cusp hoặc đích cuối
        if end_seg.ends_at_cusp and rem_dist < self.config.cusp_decel_dist_m:
            eff_dist = max(0.0, rem_dist - 0.5 * self.config.cusp_reach_tol_m)
            v_cusp = max(0.04, math.sqrt(2.0 * 0.60 * self.config.ax_max * eff_dist))
            v_mag = min(v_mag, v_cusp)
        elif not end_seg.ends_at_cusp and (
            self.config.goal_decel_dist_m > 0.0 and rem_dist < self.config.goal_decel_dist_m
        ):
            v_goal = max(0.10, math.sqrt(2.0 * 0.60 * self.config.ax_max * max(0.0, rem_dist)))
            v_mag = min(v_mag, v_goal)

        # Chống phóng ngược hướng khi góc mũi lệch quá lớn (> 45°..85°): xoay hướng trước rồi mới đẩy ga
        abs_herr = abs(heading_err)
        if abs_herr > math.radians(45.0):
            if abs_herr >= math.radians(85.0):
                v_mag = 0.0
            else:
                v_mag *= (math.radians(85.0) - abs_herr) / math.radians(40.0)

        # Cổng an toàn khi lùi: camera không nhận diện vật cản nên phía sau chỉ đáng tin khi
        # đã được quét gần đây. Chưa quét -> dừng tại chỗ xin camera xoay ra sau; quá timeout
        # vẫn không xác minh được -> lùi bò chậm (`v_rev_unverified`) để nhiệm vụ không kẹt.
        if seg.direction < 0 and self.config.rear_gate_enabled and not self.rear_clear:
            self.reverse_requested = True
            if self._rear_wait_start_sec is None:
                self._rear_wait_start_sec = now
            if (now - self._rear_wait_start_sec) < self.config.rear_unverified_timeout_sec:
                vx, wz = self._apply_slew(0.0, 0.0, dt)
                return GuidanceStepResult(
                    vx=vx,
                    wz=wz,
                    v_raw=0.0,
                    w_raw=0.0,
                    mode=MODE_REAR_UNVERIFIED,
                    should_publish=True,
                    direction=seg.direction,
                    cross_track_error_m=e_y,
                    desired_heading_rad=psi_d,
                    heading_error_rad=heading_err,
                    z_int=z_val,
                    phi_cam_filt_rad=self.phi_cam_filt,
                    active_segment_idx=self.active_seg_idx,
                )
            v_mag = min(v_mag, self.config.v_rev_unverified)
        else:
            self.reverse_requested = False
            self._rear_wait_start_sec = None

        v_raw = float(seg.direction) * v_mag
        vx, wz = self._apply_slew(v_raw, w_raw, dt)
        mode = MODE_ILOS_FORWARD if seg.direction >= 0 else MODE_ILOS_REVERSE

        return GuidanceStepResult(
            vx=vx,
            wz=wz,
            v_raw=v_raw,
            w_raw=w_raw,
            mode=mode,
            should_publish=True,
            direction=seg.direction,
            cross_track_error_m=e_y,
            desired_heading_rad=psi_d,
            heading_error_rad=heading_err,
            curvature_inv_m=abs_kappa,
            z_int=z_val,
            phi_cam_filt_rad=self.phi_cam_filt,
            in_pivot_turn=False,
            active_segment_idx=self.active_seg_idx,
        )


# ============================================================================
# ROS 2 Node Wrapper (`GuidanceNode`) - Graceful fallback khi không có rclpy
# ============================================================================


class GuidanceNode(Node):  # type: ignore[misc]
    """
    Node ROS 2 xuất lệnh vận tốc `geometry_msgs/msg/Twist` (unstamped, 20 Hz) lên `/cmd_vel`
    kết hợp `/plan` (`SmacPlannerHybrid`), `/odom`, `/usv/env_state`, `/usv/camera_mount_state`,
    và `/usv/mission_state`.
    """

    def __init__(self) -> None:
        if not RCLPY_AVAILABLE:
            raise RuntimeError("rclpy is required to instantiate GuidanceNode")
        super().__init__("guidance_node")

        # Khai báo đầy đủ tham số cấu hình ROS 2
        self.declare_parameter("enabled", True)
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("plan_topic", "/plan")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("env_state_topic", "/usv/env_state")
        self.declare_parameter("mount_state_topic", "/usv/camera_mount_state")
        self.declare_parameter("mission_state_topic", "/usv/mission_state")
        self.declare_parameter("target_trash_topic", "/usv/target_trash_pose")
        self.declare_parameter("control_rate_hz", 20.0)

        self.declare_parameter("hull_length_m", 0.55)
        self.declare_parameter("lookahead_fwd_m", 1.10)
        self.declare_parameter("lookahead_rev_m", 0.60)
        self.declare_parameter("ki_sideslip", 0.08)
        self.declare_parameter("anti_windup_emax_m", 0.60)
        self.declare_parameter("z_int_max", 8.0)

        self.declare_parameter("cusp_decel_dist_m", 0.80)
        self.declare_parameter("cusp_reach_tol_m", 0.10)
        self.declare_parameter("cusp_switch_speed_m_s", 0.05)
        self.declare_parameter("goal_xy_tolerance_m", 0.16)
        self.declare_parameter("goal_yaw_tolerance_rad", 0.14)
        self.declare_parameter("goal_decel_dist_m", 0.80)

        self.declare_parameter("v_cruise", 0.75)
        self.declare_parameter("v_rev_max", 0.32)
        self.declare_parameter("r_min", 0.28)
        self.declare_parameter("kappa_thresh", 0.90)
        self.declare_parameter("v_curvature_min", 0.15)
        self.declare_parameter("d_decel_start_m", 2.20)
        self.declare_parameter("d_capture_zone_m", 0.65)
        self.declare_parameter("v_capture", 0.25)

        self.declare_parameter("enable_coaxial_capture", True)
        self.declare_parameter("visual_capture_dist_m", 1.40)
        self.declare_parameter("alpha_hull", 0.25)
        self.declare_parameter("pivot_enter_deg", 32.0)
        self.declare_parameter("pivot_exit_deg", 25.0)
        self.declare_parameter("deadband_deg", 3.5)
        self.declare_parameter("saturation_deg", 18.0)
        self.declare_parameter("camera_x_mount_m", 0.14)
        self.declare_parameter("max_collectible_width_m", 0.18)
        self.declare_parameter("trash_obs_timeout_sec", 0.45)
        self.declare_parameter("target_lock_match_radius_m", 0.65)
        self.declare_parameter("target_lock_timeout_sec", 3.0)

        self.declare_parameter("wz_max", 1.00)
        self.declare_parameter("ax_max", 0.80)
        self.declare_parameter("az_max", 1.50)

        cfg = GuidanceConfig(
            enabled=bool(self.get_parameter("enabled").value),
            control_rate_hz=float(self.get_parameter("control_rate_hz").value),
            hull_length_m=float(self.get_parameter("hull_length_m").value),
            lookahead_fwd_m=float(self.get_parameter("lookahead_fwd_m").value),
            lookahead_rev_m=float(self.get_parameter("lookahead_rev_m").value),
            ki_sideslip=float(self.get_parameter("ki_sideslip").value),
            anti_windup_emax_m=float(self.get_parameter("anti_windup_emax_m").value),
            z_int_max=float(self.get_parameter("z_int_max").value),
            cusp_decel_dist_m=float(self.get_parameter("cusp_decel_dist_m").value),
            cusp_reach_tol_m=float(self.get_parameter("cusp_reach_tol_m").value),
            cusp_switch_speed_m_s=float(self.get_parameter("cusp_switch_speed_m_s").value),
            goal_xy_tolerance_m=float(self.get_parameter("goal_xy_tolerance_m").value),
            goal_yaw_tolerance_rad=float(self.get_parameter("goal_yaw_tolerance_rad").value),
            goal_decel_dist_m=float(self.get_parameter("goal_decel_dist_m").value),
            v_cruise=float(self.get_parameter("v_cruise").value),
            v_rev_max=float(self.get_parameter("v_rev_max").value),
            r_min=float(self.get_parameter("r_min").value),
            kappa_thresh=float(self.get_parameter("kappa_thresh").value),
            v_curvature_min=float(self.get_parameter("v_curvature_min").value),
            d_decel_start_m=float(self.get_parameter("d_decel_start_m").value),
            d_capture_zone_m=float(self.get_parameter("d_capture_zone_m").value),
            v_capture=float(self.get_parameter("v_capture").value),
            enable_coaxial_capture=bool(self.get_parameter("enable_coaxial_capture").value),
            visual_capture_dist_m=float(self.get_parameter("visual_capture_dist_m").value),
            alpha_hull=float(self.get_parameter("alpha_hull").value),
            pivot_enter_rad=math.radians(float(self.get_parameter("pivot_enter_deg").value)),
            pivot_exit_rad=math.radians(float(self.get_parameter("pivot_exit_deg").value)),
            deadband_rad=math.radians(float(self.get_parameter("deadband_deg").value)),
            saturation_rad=math.radians(float(self.get_parameter("saturation_deg").value)),
            camera_x_mount_m=float(self.get_parameter("camera_x_mount_m").value),
            max_collectible_width_m=float(self.get_parameter("max_collectible_width_m").value),
            trash_obs_timeout_sec=float(self.get_parameter("trash_obs_timeout_sec").value),
            target_lock_match_radius_m=float(
                self.get_parameter("target_lock_match_radius_m").value
            ),
            target_lock_timeout_sec=float(
                self.get_parameter("target_lock_timeout_sec").value
            ),
            wz_max=float(self.get_parameter("wz_max").value),
            ax_max=float(self.get_parameter("ax_max").value),
            az_max=float(self.get_parameter("az_max").value),
        )

        self.core = GuidanceLawCore(config=cfg)
        self.robot_pose: Optional[Pose2D] = None

        cmd_vel_topic = str(self.get_parameter("cmd_vel_topic").value)
        plan_topic = str(self.get_parameter("plan_topic").value)
        odom_topic = str(self.get_parameter("odom_topic").value)
        env_topic = str(self.get_parameter("env_state_topic").value)
        mount_topic = str(self.get_parameter("mount_state_topic").value)
        mission_topic = str(self.get_parameter("mission_state_topic").value)
        target_trash_topic = str(self.get_parameter("target_trash_topic").value)

        self.cmd_vel_pub = self.create_publisher(Twist, cmd_vel_topic, 10)
        self.mode_pub = self.create_publisher(String, "/usv/guidance_mode", 10)
        self.reverse_req_pub = self.create_publisher(Bool, "/usv/reverse_request", 10)
        self.rear_clear_sub = self.create_subscription(
            Bool, "/usv/rear_clear", self._rear_clear_cb, 10
        )

        self.odom_sub = self.create_subscription(Odometry, odom_topic, self._odom_cb, 10)
        self.plan_sub = self.create_subscription(Path, plan_topic, self._plan_cb, 10)
        self.mission_sub = self.create_subscription(
            String, mission_topic, self._mission_state_cb, 10
        )
        self.target_trash_sub = self.create_subscription(
            PoseStamped, target_trash_topic, self._target_trash_cb, 10
        )

        if USV_INTERFACES_AVAILABLE:
            self.mount_sub = self.create_subscription(
                MountPoseState, mount_topic, self._mount_cb, 20
            )
            self.env_sub = self.create_subscription(
                EnvironmentState, env_topic, self._env_cb, 10
            )
        else:
            self.mount_sub = None
            self.env_sub = None
            self.get_logger().warn(
                "usv_interfaces chưa sẵn sàng -> chạy chế độ bám quỹ đạo ILOS + MRPP thuần."
            )

        rate_hz = max(1.0, cfg.control_rate_hz)
        self.timer = self.create_timer(1.0 / rate_hz, self._control_tick)

        self.get_logger().info(
            f"GuidanceNode khởi tạo: cmd_vel='{cmd_vel_topic}' @ {rate_hz:.1f} Hz, "
            f"ILOS(Lf={cfg.lookahead_fwd_m:.2f}m, Lr={cfg.lookahead_rev_m:.2f}m, "
            f"ki={cfg.ki_sideslip:.2f}), MRPP(v=[-{cfg.v_rev_max:.2f}, +{cfg.v_cruise:.2f}] m/s)"
        )

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1.0e-9

    def _publish_twist(self, vx: float, wz: float) -> None:
        msg = Twist()
        msg.linear.x = float(sanitize_finite(vx, 0.0))
        msg.angular.z = float(sanitize_finite(wz, 0.0))
        self.cmd_vel_pub.publish(msg)

    def _odom_cb(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        self.robot_pose = (float(p.x), float(p.y), float(yaw))

    def _plan_cb(self, msg: Path) -> None:
        if self.core.mission_state == MISSION_STATE_SCAN_360:
            return
        poses: List[Pose2D] = []
        for ps in msg.poses:
            p = ps.pose.position
            q = ps.pose.orientation
            yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
            poses.append((float(p.x), float(p.y), float(yaw)))
        self.core.set_path(poses, robot_pose=self.robot_pose)

    def _mission_state_cb(self, msg: String) -> None:
        self.core.update_mission_state(msg.data)

    def _target_trash_cb(self, msg: PoseStamped) -> None:
        now = self._now_sec()
        fid = (msg.header.frame_id or "").strip().lstrip("/").lower()
        px = float(msg.pose.position.x)
        py = float(msg.pose.position.y)
        if fid in ("", "none") or not (math.isfinite(px) and math.isfinite(py)):
            self.core.update_locked_target(None, None, now)
        else:
            self.core.update_locked_target(px, py, now)

    def _mount_cb(self, msg: MountPoseState) -> None:
        self.core.update_mount_state(
            pan_angle_rad=float(msg.pan_angle_rad),
            is_pan_moving=bool(msg.is_pan_moving),
        )

    def _env_cb(self, msg: EnvironmentState) -> None:
        now_sec = self._now_sec()
        was_emergency = self.core.emergency_stop
        is_emergency = self.core.update_safety_state(
            person_alert=bool(msg.person_alert),
            system_status=int(msg.system_status),
        )
        if is_emergency:
            if not was_emergency:
                self.get_logger().warn(
                    f"EMERGENCY_STOP kích hoạt! person_alert={msg.person_alert}, "
                    f"system_status={msg.system_status}"
                )
            # Xuất lệnh dừng (0.0, 0.0) tức thời ngay trong callback mà không đợi nhịp timer!
            if bool(self.get_parameter("enabled").value):
                self._publish_twist(0.0, 0.0)
            return

        stamp_sec = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1.0e-9
        if stamp_sec > 0.0 and (now_sec - stamp_sec) > self.core.config.trash_obs_timeout_sec:
            return

        obs_ts = stamp_sec if stamp_sec > 0.0 else now_sec
        self.core.ingest_env_objects(
            objects=msg.objects,
            frame_id=str(msg.frame_id),
            robot_pose=self.robot_pose,
            now_sec=obs_ts,
        )

    def _rear_clear_cb(self, msg: Bool) -> None:
        self.core.rear_clear = bool(msg.data)

    def _control_tick(self) -> None:
        self.core.config.enabled = bool(self.get_parameter("enabled").value)
        res = self.core.step(robot_pose=self.robot_pose, now_sec=self._now_sec())
        self.mode_pub.publish(String(data=res.mode))
        self.reverse_req_pub.publish(Bool(data=bool(self.core.reverse_requested)))
        if res.should_publish:
            self._publish_twist(res.vx, res.wz)


def main(args: Optional[Sequence[str]] = None) -> None:
    if not RCLPY_AVAILABLE:
        raise RuntimeError("rclpy is not available in this Python environment")
    rclpy.init(args=args)
    node = GuidanceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.core.config.enabled and node.core.mission_state != MISSION_STATE_SCAN_360:
            node._publish_twist(0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
