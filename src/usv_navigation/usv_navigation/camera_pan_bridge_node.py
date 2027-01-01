#!/usr/bin/env python3
"""
Node Cầu nối Phần cứng Servo Số Feetech ST3215 & Tri nhận Camera AI (`camera_pan_bridge_node`).

Tuân thủ nghiêm ngặt kiến trúc USV Thu gom Rác Tự hành (.agents/rules/usv-ros2.md)
và hợp đồng dữ liệu 2 chiều `usv_interfaces` (.agents/skills/usv-interfaces/SKILL.md):
  1. Giao thức & Trình điều khiển Servo Số Feetech ST3215 (`ST3215Protocol`, `ST3215Driver`):
     - Khung gói tin bán song công STS/SCS chuẩn:
       `0xFF 0xFF ID LEN INST PARAMS... CHECKSUM`,
       `CHECKSUM = (~(ID + LEN + INST + sum(PARAMS))) & 0xFF`.
     - Ánh xạ góc chuẩn ROS REP-103 FLU `pan_angle_rad` (`+` quay TRÁI, `-` quay PHẢI,
       kẹp biên `[-max_pan_rad, +max_pan_rad]`, mặc định `±135°`, hỗ trợ cấu hình `±150°`
       và đảo chiều lắp đặt `invert_servo_dir`) <-> xung 12-bit (`0..4095`, tâm `2048 = 0.0 rad`).
     - Giao tiếp `pyserial` (`1000000` bps, `timeout=0.005s`) khi có cổng `/dev/ttyUSB0`,
       tự động fallback mượt sang chế độ mô phỏng `dry_run` không crash khi chạy trên WSL2,
       theo dõi chính xác `is_pan_moving = abs(omega_pan) > 0.15` rad/s.
  2. Bộ Điều khiển Cổ Xoay 3 Chế độ & Phát `/usv/camera_mount_state` (`MountPoseState` @ 50 Hz):
     - Đọc góc nghiêng `roll_rad`, `pitch_rad` từ `/usv/imu/data`.
     - Chế độ (a) `EXTERNAL_CMD`: Bám lệnh `/usv/mission_pan_cmd` (ưu tiên tuyệt đối khi
       `mission_manager` đang dừng quét xác nhận `POST_CAPTURE_360_SCAN`).
     - Chế độ (b) `IBVS_TRASH`: Visual Servoing khóa mục tiêu `CLASS_TRASH` trên ảnh
       (`norm_x_error` thuộc `[-1, +1]`, `+` lệch trái -> tăng `+pan_angle_rad` sang trái)
       với bộ lọc EMA (`alpha = 0.35`), vùng chết `|e| <= 0.04` chống rung và luật P+D
       giới hạn tốc độ biến thiên (slew-rate limit).
     - Chế độ (c) `STANDALONE_SWEEP`: Tự động quét theo nấc có thời gian dừng ổn định
       (dwell stabilization) khi chạy độc lập chưa có lệnh ngoài hoặc mục tiêu rác.
  3. Cầu nối Tri nhận Camera AI Thực (`/usv/env_state` -> `/camera_obstacles` `PointCloud2` @ 10 Hz):
     - Loại bỏ bản tin trễ (`now - header.stamp > 0.35 s` khi `stamp > 0`).
     - Ngắt khẩn cấp: xuất `Twist` bằng `0` lên `/cmd_vel` ngay khi `person_alert == True`
       hoặc `system_status == STATUS_FAULT`.
     - Khi `not is_pan_moving`: trải điểm ngang vuông góc tia nhìn theo bề rộng vật cản
       `width_plane_m` (bước `~0.06 m`, bán kính dự phòng `0.12 m` khi `not size_valid`)
       cho `CLASS_OBSTACLE` và rác quá khổ (`CLASS_TRASH` có `width_plane_m > 0.18 m`),
       kết hợp biên bờ `ShorelineContour` (`mask_valid == True`), biến đổi sang lưới nhớ
       tạm thời `15.0 s` trên khung `odom` (`grid_cell_m = 0.10`), xóa ô hết hạn và chiếu
       ngược về `base_link` (`z = 0.10 m`) cấp cho Nav2 Costmap.
  4. Lõi tính toán viết bằng Python thuần 100% (KHÔNG phụ thuộc `numpy`), tự động fallback
     khi chưa nạp `rclpy` hoặc `pyserial` để `pytest` chạy độc lập mọi nơi.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
import struct
from typing import Any, Deque, Dict, List, Optional, Sequence, Tuple

try:
    import serial  # type: ignore[import-untyped]

    SERIAL_AVAILABLE = True
except ImportError:  # pragma: no cover
    serial = None  # type: ignore[assignment]
    SERIAL_AVAILABLE = False

try:
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import TransformStamped, Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, PointCloud2, PointField
    from std_msgs.msg import Bool, Float32, Header, String
    from tf2_ros import TransformBroadcaster

    RCLPY_AVAILABLE = True
except ImportError:  # pragma: no cover
    rclpy = None  # type: ignore[assignment]
    Node = object  # type: ignore[assignment,misc]
    Twist = None  # type: ignore[assignment]
    TransformStamped = None  # type: ignore[assignment]
    TransformBroadcaster = None  # type: ignore[assignment]
    Odometry = None  # type: ignore[assignment]
    Imu = None  # type: ignore[assignment]
    PointCloud2 = None  # type: ignore[assignment]
    PointField = None  # type: ignore[assignment]
    Bool = None  # type: ignore[assignment]
    Float32 = None  # type: ignore[assignment]
    Header = None  # type: ignore[assignment]
    String = None  # type: ignore[assignment]
    RCLPY_AVAILABLE = False

try:
    from usv_interfaces.msg import (
        DetectedObject,
        EnvironmentState,
        MountPoseState,
        ShorelineContour,
    )

    USV_INTERFACES_AVAILABLE = True
except ImportError:  # pragma: no cover
    DetectedObject = None  # type: ignore[assignment]
    EnvironmentState = None  # type: ignore[assignment]
    MountPoseState = None  # type: ignore[assignment]
    ShorelineContour = None  # type: ignore[assignment]
    USV_INTERFACES_AVAILABLE = False

from usv_navigation.trash_registry import base_to_map, camera_flu_to_base, map_to_base

# ============================================================================
# Hằng số hợp đồng dữ liệu usv_interfaces (dùng được cả khi không có rclpy)
# ============================================================================
CLASS_TRASH: int = 0
CLASS_OBSTACLE: int = 1
CLASS_PERSON: int = 2

STATUS_READY: int = 0
STATUS_RUNNING: int = 1
STATUS_DEGRADED: int = 2
STATUS_FAULT: int = 3

CONTOUR_SHORE: int = 0
CONTOUR_OBSTACLE: int = 1

# ============================================================================
from usv_navigation.pan_scan_scheduler import (
    PAN_MODE_EXTERNAL,  # noqa: F401
    PAN_MODE_IBVS,  # noqa: F401
    PAN_MODE_SWEEP,  # noqa: F401
    STATE_SCAN_360,
    PanControllerConfig,
    PanControllerCore,
    SimPanServo,
    quat_to_rpy,
    sanitize_finite,
)
from usv_navigation.pca9685_driver import Pca9685PanTiltDriver

def pack_pointcloud2_bytes(points_xyz: Sequence[Tuple[float, float, float]]) -> bytes:
    """Đóng gói nhị phân mảng điểm (x, y, z) chuẩn FLOAT32 little-endian (12 byte/điểm)."""
    point_step = 12
    buf = bytearray(point_step * len(points_xyz))
    for idx, (px, py, pz) in enumerate(points_xyz):
        struct.pack_into("<fff", buf, idx * point_step, float(px), float(py), float(pz))
    return bytes(buf)


# ============================================================================
# 3. CẦU NỐI TRI NHẬN CAMERA AI THỰC -> LƯỚI NHỚ TẠM THỜI 15S (/camera_obstacles)
# ============================================================================


@dataclass
class PerceptionBridgeConfig:
    """Tham số cầu nối `/usv/env_state` -> lưới nhớ 15.0s trên `odom` -> `/camera_obstacles`."""

    cam_x_mount_m: float = 0.14
    cam_y_mount_m: float = 0.0
    cam_z_mount_m: float = 0.27
    max_stale_age_sec: float = 0.35
    max_collectible_width_m: float = 0.18
    lateral_point_spacing_m: float = 0.06
    fallback_obstacle_radius_m: float = 0.12
    max_obstacle_width_m: float = 4.0
    min_range_m: float = 0.15
    max_range_m: float = 12.0
    voxel_decay_sec: float = 25.0
    grid_cell_m: float = 0.10
    obstacle_z_base_m: float = 0.10
    pan_history_max_len: int = 150
    # Đường biên tiếp giáp vật/nước: nội suy dày để không có khe lọt thân tàu 0.32 m
    contour_point_spacing_m: float = 0.08
    contour_max_bridge_gap_m: float = 1.0
    # Bờ nhớ lâu hơn vật cản (None = dùng chung voxel_decay_sec; Node ROS đặt mặc định 60.0 s)
    shore_decay_sec: Optional[float] = None
    # "Bóng che" phía sau chuỗi điểm vật cản (vùng bị chính vật che khuất)
    obstacle_shadow_enabled: bool = True
    obstacle_shadow_depth_m: float = 0.60
    # Theo dõi vùng quanh thân đã được camera quét (cổng an toàn khi đi lùi)
    camera_hfov_rad: float = math.radians(66.0)
    rear_verify_window_sec: float = 10.0
    rear_dead_zone_half_rad: float = math.radians(12.0)
    rear_check_half_rad: float = math.radians(50.0)


@dataclass(frozen=True)
class EnvIngestResult:
    """Kết quả xử lý một bản tin `/usv/env_state`."""

    accepted: bool
    emergency_stop: bool
    stale_rejected: bool
    pan_moving_skipped: bool
    added_points_count: int
    promoted_oversized_trash_count: int


def extract_msg_stamp_sec(msg: Any) -> float:
    """Trích mốc thời gian `stamp` (giây) từ ROS Header hoặc đối tượng giả lập trong pytest."""
    if hasattr(msg, "stamp_sec") and getattr(msg, "stamp_sec") is not None:
        return sanitize_finite(float(getattr(msg, "stamp_sec")), 0.0)
    header = getattr(msg, "header", None)
    if header is None:
        return 0.0
    stamp = getattr(header, "stamp", None)
    if stamp is None:
        return 0.0
    sec = float(getattr(stamp, "sec", 0))
    nanosec = float(getattr(stamp, "nanosec", 0))
    return sanitize_finite(sec + nanosec * 1.0e-9, 0.0)


def densify_polyline(
    points: Sequence[Tuple[float, float]],
    spacing_m: float,
    closed: bool = False,
    max_gap_m: Optional[float] = None,
) -> List[Tuple[float, float]]:
    """
    Nội suy tuyến tính giữa các điểm liên tiếp sao cho khoảng cách <= `spacing_m`.

    Chuỗi 10–25 điểm từ Camera AI thưa hơn bề ngang thân tàu (0.32 m) nên phải làm dày
    trước khi đưa vào costmap, nếu không Smac có thể lách thân tàu qua khe giữa hai điểm.
    Bỏ qua điểm không hữu hạn. `closed=True` nối thêm cạnh cuối -> đầu.
    `max_gap_m`: cạnh dài hơn ngưỡng này KHÔNG nội suy (hai điểm coi như rời nhau) để một
    chuỗi lỗi/lẫn hai bên bờ không tạo bức tường ngang qua lòng kênh.
    """
    clean = [
        (float(p[0]), float(p[1]))
        for p in points
        if math.isfinite(float(p[0])) and math.isfinite(float(p[1]))
    ]
    if len(clean) <= 1:
        return list(clean)
    step = max(1.0e-3, float(spacing_m))
    out: List[Tuple[float, float]] = [clean[0]]
    seq = list(clean) + ([clean[0]] if closed and len(clean) >= 3 else [])
    for (x0, y0), (x1, y1) in zip(seq[:-1], seq[1:]):
        seg_len = math.hypot(x1 - x0, y1 - y0)
        if max_gap_m is not None and seg_len > float(max_gap_m):
            out.append((x1, y1))
            continue
        n = max(1, int(math.ceil(seg_len / step)))
        for k in range(1, n + 1):
            t = float(k) / float(n)
            out.append((x0 + t * (x1 - x0), y0 + t * (y1 - y0)))
    return out


def extrude_shadow_points(
    points: Sequence[Tuple[float, float]],
    origin_xy: Tuple[float, float],
    depth_m: float,
    step_m: float = 0.10,
) -> List[Tuple[float, float]]:
    """
    Sinh "bóng che" phía sau chuỗi điểm vật cản: từ mỗi điểm kéo dài theo hướng tia nhìn
    `origin -> điểm` thêm `depth_m` (không gồm chính điểm gốc). Camera chỉ thấy mép nước phía
    trước, độ dày thật của vật bị chính nó che khuất nên vùng sau đó không được coi là nước trống.
    """
    ox, oy = float(origin_xy[0]), float(origin_xy[1])
    depth = max(0.0, float(depth_m))
    step = max(1.0e-3, float(step_m))
    if depth <= 0.0:
        return []
    out: List[Tuple[float, float]] = []
    n_steps = max(1, int(math.ceil(depth / step)))
    for px, py in points:
        dx = float(px) - ox
        dy = float(py) - oy
        r = math.hypot(dx, dy)
        if r < 1.0e-6:
            continue
        ux, uy = dx / r, dy / r
        for k in range(1, n_steps + 1):
            d = min(depth, k * step)
            out.append((float(px) + d * ux, float(py) + d * uy))
    return out


class PerceptionBridgeCore:
    """
    Lõi xử lý tri nhận Camera AI Python thuần (không phụ thuộc NumPy hay rclpy):
      - Kiểm tra an toàn khẩn cấp (`person_alert == True` hoặc `STATUS_FAULT`) và lọc trễ `> 0.35s`.
      - Nội suy chính xác `pan_angle_rad` tại thời điểm chụp ảnh `header.stamp` từ lịch sử 50 Hz.
      - Trải điểm ngang vuông góc tia nhìn theo `width_plane_m` (bước `~0.06 m`; bán kính dự phòng
        `0.12 m` khi `not size_valid`) cho `CLASS_OBSTACLE` và `CLASS_TRASH` quá khổ (`> 0.18 m`).
      - Tích hợp điểm biên bờ U-Net `ShorelineContour` (`mask_valid == True`).
      - Duy trì lưới nhớ tạm thời `15.0 s` trên khung `odom` (`grid_cell_m = 0.10`), tự xóa ô
        quá hạn và chiếu ngược về `base_link` (`z = 0.10 m`) xuất `PointCloud2`.
    """

    def __init__(self, config: Optional[PerceptionBridgeConfig] = None) -> None:
        self.config: PerceptionBridgeConfig = (
            config if config is not None else PerceptionBridgeConfig()
        )
        self.temporal_memory: Dict[Tuple[int, int], Tuple[float, float, float]] = {}
        self.robot_pose_odom: Optional[Tuple[float, float, float]] = None
        self._odom_history: Deque[Tuple[float, float, float, float]] = deque(
            maxlen=max(10, int(self.config.pan_history_max_len))
        )
        self.latest_pan_rad: float = 0.0
        self.latest_is_pan_moving: bool = False
        self._mount_history: Deque[Tuple[float, float, bool]] = deque(
            maxlen=max(10, int(self.config.pan_history_max_len))
        )
        self.emergency_active: bool = False
        self.stale_rejected_count: int = 0
        # Thời gian nhớ riêng từng ô (bờ dài hơn vật cản) & tập ô "bóng che" chưa được đo thật
        self._entry_decay: Dict[Tuple[int, int], float] = {}
        self._shadow_keys: set = set()
        # Bản đồ quét theo góc (ô 10° trong base_link): lần cuối camera nhìn thấy hướng đó
        self._sector_seen: Dict[int, float] = {}

    # ------------------ Bản đồ quét theo góc (cổng an toàn đi lùi) ------------------

    SECTOR_DEG: float = 10.0

    def _sector_index(self, bearing_rad: float) -> int:
        deg = math.degrees(bearing_rad) % 360.0
        return int(deg // self.SECTOR_DEG) % int(round(360.0 / self.SECTOR_DEG))

    def _sector_center_rad(self, idx: int) -> float:
        return math.radians((idx + 0.5) * self.SECTOR_DEG)

    def record_view_coverage(self, pan_angle_rad: float, now_sec: float) -> None:
        """Ghi nhận các hướng (khung base_link) nằm trong HFOV của camera tại góc pan hiện tại."""
        half = 0.5 * float(self.config.camera_hfov_rad)
        n_sec = int(round(360.0 / self.SECTOR_DEG))
        for idx in range(n_sec):
            c = self._sector_center_rad(idx)
            dev = math.atan2(math.sin(c - float(pan_angle_rad)), math.cos(c - float(pan_angle_rad)))
            if abs(dev) <= half:
                self._sector_seen[idx] = sanitize_finite(now_sec, 0.0)

    def _rear_required_sectors(self) -> List[int]:
        n_sec = int(round(360.0 / self.SECTOR_DEG))
        dead = float(self.config.rear_dead_zone_half_rad)
        chk = float(self.config.rear_check_half_rad)
        req: List[int] = []
        for idx in range(n_sec):
            c = self._sector_center_rad(idx)
            dev = abs(math.atan2(math.sin(c - math.pi), math.cos(c - math.pi)))
            # Vùng mù ±12° ngay sau đuôi (servo chỉ xoay ±135°) không thể xác minh bằng camera
            if dead < dev <= chk:
                req.append(idx)
        return req

    def rear_clear(self, now_sec: float) -> bool:
        """True nếu toàn bộ vùng quan sát được phía sau đã được camera nhìn trong cửa sổ gần đây."""
        window = max(0.5, float(self.config.rear_verify_window_sec))
        t_now = sanitize_finite(now_sec, 0.0)
        for idx in self._rear_required_sectors():
            seen = self._sector_seen.get(idx)
            if seen is None or (t_now - seen) > window:
                return False
        return True

    def rear_unseen_side(self, now_sec: float) -> int:
        """+1: cần quay camera sang TRÁI-sau (pan +); -1: sang PHẢI-sau (pan -); 0: đã đủ."""
        window = max(0.5, float(self.config.rear_verify_window_sec))
        t_now = sanitize_finite(now_sec, 0.0)
        left_missing = 0
        right_missing = 0
        for idx in self._rear_required_sectors():
            seen = self._sector_seen.get(idx)
            if seen is None or (t_now - seen) > window:
                # bearing 90..180 deg là TRÁI-sau, 180..270 deg là PHẢI-sau
                if self._sector_center_rad(idx) < math.pi:
                    left_missing += 1
                else:
                    right_missing += 1
        if left_missing == 0 and right_missing == 0:
            return 0
        return 1 if left_missing >= right_missing else -1

    def update_odom_pose(
        self,
        x_odom: float,
        y_odom: float,
        yaw_odom: float,
        timestamp_sec: Optional[float] = None,
    ) -> None:
        """Cập nhật tư thế tàu `(x, y, yaw)` trên khung `odom` (kèm lịch sử theo dấu thời gian)."""
        pose = (
            sanitize_finite(x_odom, 0.0),
            sanitize_finite(y_odom, 0.0),
            sanitize_finite(yaw_odom, 0.0),
        )
        self.robot_pose_odom = pose
        if timestamp_sec is not None:
            ts = sanitize_finite(timestamp_sec, 0.0)
            if ts > 0.0:
                if self._odom_history and ts < self._odom_history[-1][0]:
                    self._odom_history.clear()
                self._odom_history.append((ts, pose[0], pose[1], pose[2]))

    def lookup_odom_at_stamp(self, stamp_sec: float) -> Optional[Tuple[float, float, float]]:
        """Nội suy tuyến tính `(x, y, yaw)` tại thời điểm chụp `stamp_sec`."""
        if self.robot_pose_odom is None:
            return None
        if stamp_sec <= 0.0 or not self._odom_history:
            return self.robot_pose_odom
        if stamp_sec <= self._odom_history[0][0]:
            _, x0, y0, yaw0 = self._odom_history[0]
            return (x0, y0, yaw0)
        if stamp_sec >= self._odom_history[-1][0]:
            _, x1, y1, yaw1 = self._odom_history[-1]
            return (x1, y1, yaw1)
        for idx in range(len(self._odom_history) - 1, 0, -1):
            t0, x0, y0, yaw0 = self._odom_history[idx - 1]
            t1, x1, y1, yaw1 = self._odom_history[idx]
            if t0 <= stamp_sec <= t1:
                span = t1 - t0
                if span <= 1.0e-9:
                    return (x1, y1, yaw1)
                ratio = (stamp_sec - t0) / span
                dyaw = math.atan2(math.sin(yaw1 - yaw0), math.cos(yaw1 - yaw0))
                iyaw = yaw0 + ratio * dyaw
                iyaw = math.atan2(math.sin(iyaw), math.cos(iyaw))
                return (
                    x0 + ratio * (x1 - x0),
                    y0 + ratio * (y1 - y0),
                    iyaw,
                )
        return self.robot_pose_odom

    def record_mount_sample(
        self,
        timestamp_sec: float,
        pan_angle_rad: float,
        is_pan_moving: bool,
    ) -> None:
        """Lưu mẫu góc xoay 50 Hz để nội suy đúng góc camera tại `capture_stamp` của ảnh AI."""
        ts = sanitize_finite(timestamp_sec, 0.0)
        pan = sanitize_finite(pan_angle_rad, 0.0)
        moving = bool(is_pan_moving)
        self.latest_pan_rad = pan
        self.latest_is_pan_moving = moving
        if self._mount_history and ts < self._mount_history[-1][0]:
            self._mount_history.clear()
        self._mount_history.append((ts, pan, moving))

    def lookup_mount_at_stamp(self, stamp_sec: float) -> Tuple[float, bool]:
        """Nội suy tuyến tính `(pan_angle_rad, is_pan_moving)` tại thời điểm chụp `stamp_sec`."""
        if stamp_sec <= 0.0 or not self._mount_history:
            return (self.latest_pan_rad, self.latest_is_pan_moving)

        if stamp_sec <= self._mount_history[0][0]:
            _, pan0, mov0 = self._mount_history[0]
            return (pan0, mov0 or self.latest_is_pan_moving)

        if stamp_sec >= self._mount_history[-1][0]:
            _, pan1, mov1 = self._mount_history[-1]
            return (pan1, mov1 or self.latest_is_pan_moving)

        for idx in range(len(self._mount_history) - 1, 0, -1):
            t0, p0, m0 = self._mount_history[idx - 1]
            t1, p1, m1 = self._mount_history[idx]
            if t0 <= stamp_sec <= t1:
                span = t1 - t0
                if span <= 1.0e-9:
                    return (p1, m0 or m1 or self.latest_is_pan_moving)
                ratio = (stamp_sec - t0) / span
                interp_pan = p0 + ratio * (p1 - p0)
                return (interp_pan, m0 or m1 or self.latest_is_pan_moving)

        return (self.latest_pan_rad, self.latest_is_pan_moving)

    @staticmethod
    def spread_obstacle_lateral_points(
        x_m: float,
        y_m: float,
        width_plane_m: float,
        size_valid: bool,
        spacing_m: float = 0.06,
        fallback_radius_m: float = 0.12,
        max_width_m: float = 4.0,
    ) -> List[Tuple[float, float]]:
        """
        Trải đều chuỗi điểm ngang vuông góc với tia nhìn qua tâm vật cản `(x_m, y_m)`.

        - Nếu `size_valid == True` và `width_plane_m > 0`: trải trên toàn bộ bề rộng thực
          `[-width_plane_m / 2, +width_plane_m / 2]` với khoảng cách điểm `<= spacing_m` (`~0.06 m`).
        - Nếu `not size_valid` (VD hộp bao chạm mép ảnh): dùng bán kính dự phòng
          `fallback_radius_m = 0.12 m` (tổng bề rộng `0.24 m`).
        Giúp Nav2 Costmap thổi phồng (inflate) đúng kích thước vật lý thật của phao/trụ cầu/gỗ nổi!
        """
        cx = float(x_m)
        cy = float(y_m)
        if not (math.isfinite(cx) and math.isfinite(cy)):
            return []

        if bool(size_valid) and math.isfinite(float(width_plane_m)) and float(width_plane_m) > 0.0:
            eff_width = min(max(0.0, float(max_width_m)), float(width_plane_m))
        else:
            eff_width = 2.0 * max(0.0, float(fallback_radius_m))

        half_w = 0.5 * eff_width
        if half_w <= 1.0e-5:
            return [(cx, cy)]

        r = math.hypot(cx, cy)
        if r > 1.0e-6:
            ux = cx / r
            uy = cy / r
        else:
            ux = 1.0
            uy = 0.0

        # Vector đơn vị vuông góc tia nhìn (+trái trong hệ FLU)
        nx = -uy
        ny = ux

        step = max(1.0e-3, float(spacing_m))
        n_half = max(1, int(math.ceil(half_w / step)))
        pts: List[Tuple[float, float]] = []
        for k in range(-n_half, n_half + 1):
            offset = (float(k) / float(n_half)) * half_w
            pts.append((cx + offset * nx, cy + offset * ny))
        return pts

    def transform_point_to_odom(
        self,
        px: float,
        py: float,
        frame_id: str,
        pan_angle_rad: float,
    ) -> Optional[Tuple[float, float]]:
        """
        Biến đổi điểm phẳng `(px, py)` từ `msg.frame_id` (`camera_link`, `base_link`,
        `odom`, `map`) sang khung cố định cục bộ `odom`.
        """
        if not (math.isfinite(float(px)) and math.isfinite(float(py))):
            return None
        if self.robot_pose_odom is None:
            return None

        fid = str(frame_id or "camera_link").strip().lstrip("/")
        if fid in ("odom", "map"):
            return (float(px), float(py))
        if fid == "base_link":
            return base_to_map(float(px), float(py), self.robot_pose_odom)

        # Mặc định camera_link: xoay theo pan_angle_rad tại thời điểm chụp + tịnh tiến cam_x_mount_m=0.14
        xb, yb = camera_flu_to_base(
            float(px),
            float(py),
            pan_angle_rad,
            cam_x_mount_m=self.config.cam_x_mount_m,
            cam_y_mount_m=self.config.cam_y_mount_m,
        )
        return base_to_map(xb, yb, self.robot_pose_odom)

    def _insert_odom_point(
        self,
        wx: float,
        wy: float,
        seen_sec: float,
        decay_sec: Optional[float] = None,
        is_shadow: bool = False,
    ) -> bool:
        if self.robot_pose_odom is None:
            return False
        rx, ry, _ = self.robot_pose_odom
        dist = math.hypot(wx - rx, wy - ry)
        if dist < self.config.min_range_m or dist > self.config.max_range_m:
            return False
        cell = max(1.0e-3, float(self.config.grid_cell_m))
        key = (int(round(wx / cell)), int(round(wy / cell)))
        if is_shadow:
            # Điểm đo thật luôn ưu tiên hơn bóng che giả định trong cùng một ô
            if key in self.temporal_memory and key not in self._shadow_keys:
                return False
            self._shadow_keys.add(key)
        else:
            self._shadow_keys.discard(key)
        self.temporal_memory[key] = (wx, wy, seen_sec)
        if decay_sec is None:
            self._entry_decay.pop(key, None)
        else:
            self._entry_decay[key] = float(decay_sec)
        return True

    def _ingest_contour(
        self,
        contour: Any,
        frame_id: str,
        pan_at_capture: float,
        t_now: float,
    ) -> int:
        """Nội suy dày chuỗi điểm, đưa vào lưới nhớ odom (+ bóng che nếu là vật cản)."""
        ctype = int(getattr(contour, "contour_type", CONTOUR_SHORE))
        closed = bool(getattr(contour, "closed", False))
        raw_odom: List[Tuple[float, float]] = []
        for pt in getattr(contour, "boundary_points_m", ()):
            odom_pt = self.transform_point_to_odom(
                float(getattr(pt, "x", float("nan"))),
                float(getattr(pt, "y", float("nan"))),
                frame_id,
                pan_at_capture,
            )
            if odom_pt is not None:
                raw_odom.append(odom_pt)
        if not raw_odom:
            return 0

        dense = densify_polyline(
            raw_odom,
            self.config.contour_point_spacing_m,
            closed=closed,
            max_gap_m=self.config.contour_max_bridge_gap_m,
        )
        is_obstacle = ctype == CONTOUR_OBSTACLE
        decay = None
        if not is_obstacle and self.config.shore_decay_sec is not None:
            decay = float(self.config.shore_decay_sec)

        added = 0
        for wx, wy in dense:
            if self._insert_odom_point(wx, wy, t_now, decay_sec=decay):
                added += 1

        if is_obstacle and self.config.obstacle_shadow_enabled and self.robot_pose_odom is not None:
            rx, ry, ryaw = self.robot_pose_odom
            ox, oy = base_to_map(
                float(self.config.cam_x_mount_m),
                float(self.config.cam_y_mount_m),
                (rx, ry, ryaw),
            )
            for sx, sy in extrude_shadow_points(
                dense,
                (ox, oy),
                float(self.config.obstacle_shadow_depth_m),
                step_m=float(self.config.grid_cell_m),
            ):
                if self._insert_odom_point(sx, sy, t_now, is_shadow=True):
                    added += 1
        return added

    def ingest_env_state(self, msg: Any, now_sec: float) -> EnvIngestResult:
        """
        Xử lý bản tin `EnvironmentState` (`/usv/env_state`):
          1. Ưu tiên kiểm tra `person_alert` / `STATUS_FAULT` -> báo cắt vận tốc khẩn cấp.
          2. Loại bỏ bản tin trễ (`now_sec - stamp_sec > 0.35 s` khi `stamp_sec > 0`).
          3. Nếu `not is_pan_moving`: ghi nhận vật cản (trải điểm ngang theo `width_plane_m`),
             rác quá khổ (`width_plane_m > max_collectible_width_m`), và biên bờ U-Net vào
             lưới nhớ tạm thời `odom` 15.0 giây.
        """
        t_now = sanitize_finite(now_sec, 0.0)
        person_alert = bool(getattr(msg, "person_alert", False))
        sys_status = int(getattr(msg, "system_status", STATUS_RUNNING))

        if person_alert or sys_status == STATUS_FAULT:
            self.emergency_active = True
            return EnvIngestResult(
                accepted=False,
                emergency_stop=True,
                stale_rejected=False,
                pan_moving_skipped=False,
                added_points_count=0,
                promoted_oversized_trash_count=0,
            )

        self.emergency_active = False

        stamp_sec = extract_msg_stamp_sec(msg)
        if stamp_sec > 0.0 and (t_now - stamp_sec) > float(self.config.max_stale_age_sec):
            self.stale_rejected_count += 1
            return EnvIngestResult(
                accepted=False,
                emergency_stop=False,
                stale_rejected=True,
                pan_moving_skipped=False,
                added_points_count=0,
                promoted_oversized_trash_count=0,
            )

        if self.robot_pose_odom is None:
            return EnvIngestResult(
                accepted=False,
                emergency_stop=False,
                stale_rejected=False,
                pan_moving_skipped=False,
                added_points_count=0,
                promoted_oversized_trash_count=0,
            )

        pan_at_capture, moving_at_capture = self.lookup_mount_at_stamp(stamp_sec)
        if moving_at_capture:
            return EnvIngestResult(
                accepted=True,
                emergency_stop=False,
                stale_rejected=False,
                pan_moving_skipped=True,
                added_points_count=0,
                promoted_oversized_trash_count=0,
            )

        header = getattr(msg, "header", None)
        header_fid = getattr(header, "frame_id", "") if header is not None else ""
        frame_id = str(getattr(msg, "frame_id", "") or header_fid or "camera_link")

        added_count = 0
        promoted_trash = 0

        saved_pose = self.robot_pose_odom
        pose_at_capture = self.lookup_odom_at_stamp(stamp_sec)
        if pose_at_capture is not None:
            self.robot_pose_odom = pose_at_capture

        try:
            # A. Vật cản & rác quá khổ -> trải điểm ngang theo width_plane_m
            for obj in getattr(msg, "objects", ()):
                if not bool(getattr(obj, "range_valid", False)):
                    continue
                cid = int(getattr(obj, "class_id", -1))
                size_valid = bool(getattr(obj, "size_valid", False))
                width_m = sanitize_finite(getattr(obj, "width_plane_m", 0.0), 0.0)

                is_obstacle = cid == CLASS_OBSTACLE
                is_oversized_trash = (
                    cid == CLASS_TRASH
                    and size_valid
                    and width_m > float(self.config.max_collectible_width_m)
                )
                if not (is_obstacle or is_oversized_trash):
                    continue

                if is_oversized_trash:
                    promoted_trash += 1

                spread_pts = self.spread_obstacle_lateral_points(
                    x_m=float(getattr(obj, "x_m", float("nan"))),
                    y_m=float(getattr(obj, "y_m", float("nan"))),
                    width_plane_m=width_m,
                    size_valid=size_valid,
                    spacing_m=self.config.lateral_point_spacing_m,
                    fallback_radius_m=self.config.fallback_obstacle_radius_m,
                    max_width_m=self.config.max_obstacle_width_m,
                )
                # Ghi từ tâm ra hai mép ngoài để hai ô rìa trái/phải luôn giữ đúng biên vật lý ±width/2
                mid = len(spread_pts) // 2
                ordered_pts = [spread_pts[mid]] if spread_pts else []
                for step_i in range(1, mid + 1):
                    if mid - step_i >= 0:
                        ordered_pts.append(spread_pts[mid - step_i])
                    if mid + step_i < len(spread_pts):
                        ordered_pts.append(spread_pts[mid + step_i])
                odom_spread: List[Tuple[float, float]] = []
                for sx, sy in ordered_pts:
                    odom_pt = self.transform_point_to_odom(sx, sy, frame_id, pan_at_capture)
                    if odom_pt is not None and self._insert_odom_point(odom_pt[0], odom_pt[1], t_now):
                        added_count += 1
                        odom_spread.append(odom_pt)

                if odom_spread and self.config.obstacle_shadow_enabled and self.robot_pose_odom is not None:
                    rx, ry, ryaw = self.robot_pose_odom
                    ox, oy = base_to_map(
                        float(self.config.cam_x_mount_m),
                        float(self.config.cam_y_mount_m),
                        (rx, ry, ryaw),
                    )
                    for sh_x, sh_y in extrude_shadow_points(
                        odom_spread,
                        (ox, oy),
                        float(self.config.obstacle_shadow_depth_m),
                        step_m=float(self.config.grid_cell_m),
                    ):
                        if self._insert_odom_point(sh_x, sh_y, t_now, is_shadow=True):
                            added_count += 1

            # B. Đường biên bờ kè U-Net ShorelineContour (mask_valid == True)
            for contour in getattr(msg, "shorelines", ()):
                if not bool(getattr(contour, "mask_valid", False)):
                    continue
                added_count += self._ingest_contour(contour, frame_id, pan_at_capture, t_now)

            # C. Ghi nhận các hướng camera vừa nhìn thấy (cho cổng an toàn khi đi lùi)
            self.record_view_coverage(pan_at_capture, t_now)
        finally:
            self.robot_pose_odom = saved_pose

        return EnvIngestResult(
            accepted=True,
            emergency_stop=False,
            stale_rejected=False,
            pan_moving_skipped=False,
            added_points_count=added_count,
            promoted_oversized_trash_count=promoted_trash,
        )

    def prune_and_project_to_base(self, now_sec: float) -> List[Tuple[float, float, float]]:
        """
        Xóa các ô quá hạn `voxel_decay_sec` (mặc định `25.0 s`) và chiếu toàn bộ ô còn hiệu lực
        từ `odom` về khung `base_link` (`z = 0.10 m`) để phát `PointCloud2` lên `/camera_obstacles`.
        """
        t_now = sanitize_finite(now_sec, 0.0)
        decay_limit = max(0.1, float(self.config.voxel_decay_sec))

        expired_keys = [
            key
            for key, (_wx, _wy, seen_sec) in self.temporal_memory.items()
            if (t_now - seen_sec) > self._entry_decay.get(key, decay_limit)
        ]
        for key in expired_keys:
            del self.temporal_memory[key]
            self._entry_decay.pop(key, None)
            self._shadow_keys.discard(key)

        if self.robot_pose_odom is None:
            return []

        rx, ry, _ = self.robot_pose_odom
        keep_r2 = (float(self.config.max_range_m) + 2.0) ** 2
        z_m = float(self.config.obstacle_z_base_m)
        base_pts: List[Tuple[float, float, float]] = []

        for wx, wy, _seen_sec in self.temporal_memory.values():
            dx = wx - rx
            dy = wy - ry
            if dx * dx + dy * dy > keep_r2:
                continue
            xb, yb = map_to_base(wx, wy, self.robot_pose_odom)
            base_pts.append((xb, yb, z_m))

        return base_pts


# ============================================================================
# 4. ROS 2 NODE WRAPPER (CameraPanBridgeNode)
# ============================================================================


class CameraPanBridgeNode(Node):  # type: ignore[misc]
    """Node ROS 2 tích hợp Servo ST3215 (50 Hz) và Cầu nối Tri nhận Camera AI Thực (10 Hz)."""

    def __init__(self) -> None:
        if not RCLPY_AVAILABLE or not USV_INTERFACES_AVAILABLE:
            raise RuntimeError(
                "rclpy hoặc usv_interfaces chưa khả dụng trong môi trường Python hiện tại."
            )
        super().__init__("camera_pan_bridge")

        # --- Tham số phần cứng Servo ST3215 (hỗ trợ cả serial_port / pan_serial_port / port) ---
        self.declare_parameter("serial_port", "/dev/ttyUSB0")
        self.declare_parameter("pan_serial_port", "")
        self.declare_parameter("port", "")
        self.declare_parameter("baudrate", 1000000)
        self.declare_parameter("serial_timeout_sec", 0.005)
        self.declare_parameter("servo_id", 1)
        self.declare_parameter("servo_acc", 50)
        self.declare_parameter("invert_servo_dir", False)
        self.declare_parameter("external_mount_driver", True)
        self.declare_parameter("pan_driver_mode", "sim")
        self.declare_parameter("pca9685_bus", 1)
        self.declare_parameter("pca9685_address", 0x40)
        self.declare_parameter("pca9685_pan_channel", 0)
        self.declare_parameter("pca9685_tilt_channel", 1)
        self.declare_parameter("pca9685_tilt_fixed_deg", 0.0)
        self.declare_parameter("publish_camera_tf", False)
        self.declare_parameter("force_dry_run", False)
        self.declare_parameter("auto_on_start", True)
        self.declare_parameter("max_pan_deg", 85.0)
        self.declare_parameter("max_pan_speed_rad_s", 2.4)
        self.declare_parameter("moving_omega_thresh_rad_s", 0.15)
        self.declare_parameter("mount_rate_hz", 50.0)

        # --- Tham số Bộ điều khiển cổ xoay 3 chế độ ---
        self.declare_parameter("enable_ibvs", False)
        self.declare_parameter("enable_standalone_sweep", True)
        self.declare_parameter("sweep_max_deg", 60.0)
        self.declare_parameter("ibvs_ema_alpha", 0.35)
        self.declare_parameter("ibvs_deadband", 0.04)
        self.declare_parameter("ibvs_kp_rad_s", 1.50)
        self.declare_parameter("ibvs_kd_rad", 0.14)
        self.declare_parameter("ibvs_max_slew_rad_s", 1.80)
        self.declare_parameter("ibvs_target_timeout_sec", 0.50)
        self.declare_parameter("external_cmd_timeout_sec", 2.50)
        self.declare_parameter("sweep_step_deg", 30.0)
        self.declare_parameter("sweep_dwell_sec", 0.50)
        self.declare_parameter("min_trash_confidence", 0.45)

        # --- Tham số Cầu nối Tri nhận AI -> PointCloud2 (15s Temporal Memory) ---
        self.declare_parameter("publish_rate_hz", 10.0)
        self.declare_parameter("camera_x_mount_m", 0.14)
        self.declare_parameter("camera_y_mount_m", 0.0)
        self.declare_parameter("camera_z_mount_m", 0.27)
        self.declare_parameter("max_stale_age_sec", 0.35)
        self.declare_parameter("max_collectible_width_m", 0.18)
        self.declare_parameter("lateral_point_spacing_m", 0.06)
        self.declare_parameter("fallback_obstacle_radius_m", 0.12)
        self.declare_parameter("min_range_m", 0.15)
        self.declare_parameter("max_range_m", 12.0)
        self.declare_parameter("voxel_decay_sec", 25.0)
        self.declare_parameter("grid_cell_m", 0.10)
        self.declare_parameter("obstacle_z_base_m", 0.10)
        self.declare_parameter("contour_point_spacing_m", 0.08)
        self.declare_parameter("shore_decay_sec", 60.0)
        self.declare_parameter("obstacle_shadow_enabled", True)
        self.declare_parameter("obstacle_shadow_depth_m", 0.60)
        self.declare_parameter("camera_hfov_deg", 66.0)
        self.declare_parameter("rear_verify_window_sec", 10.0)
        self.declare_parameter("reverse_request_timeout_sec", 1.0)
        self.declare_parameter("cmd_vel_topic", "/cmd_vel_nav")

        # Đọc tham số cổng serial tương thích ngược (driver thực tế qua stm32_mavlink_bridge)
        _ = (
            str(self.get_parameter("pan_serial_port").value).strip()
            or str(self.get_parameter("port").value).strip()
            or str(self.get_parameter("serial_port").value).strip()
        )

        max_pan_rad = math.radians(float(self.get_parameter("max_pan_deg").value))
        max_collect_w = float(self.get_parameter("max_collectible_width_m").value)

        self.external_mount_driver = bool(self.get_parameter("external_mount_driver").value)
        self.publish_camera_tf = bool(self.get_parameter("publish_camera_tf").value)
        self._cam_x_mount_m = float(self.get_parameter("camera_x_mount_m").value)
        self._cam_y_mount_m = float(self.get_parameter("camera_y_mount_m").value)
        self._cam_z_mount_m = float(self.get_parameter("camera_z_mount_m").value)
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_camera_tf else None
        self._ext_pan_rad: float = 0.0
        self._ext_pan_moving: bool = False
        pan_driver_mode = str(self.get_parameter("pan_driver_mode").value).strip().lower()
        force_dry = bool(self.get_parameter("force_dry_run").value)
        if not self.external_mount_driver and pan_driver_mode == "pca9685":
            self.driver = Pca9685PanTiltDriver(
                i2c_bus=int(self.get_parameter("pca9685_bus").value),
                address=int(self.get_parameter("pca9685_address").value),
                pan_channel=int(self.get_parameter("pca9685_pan_channel").value),
                tilt_channel=int(self.get_parameter("pca9685_tilt_channel").value),
                max_pan_rad=max_pan_rad,
                max_speed_rad_s=float(self.get_parameter("max_pan_speed_rad_s").value),
                moving_omega_thresh_rad_s=float(
                    self.get_parameter("moving_omega_thresh_rad_s").value
                ),
                tilt_fixed_deg=float(self.get_parameter("pca9685_tilt_fixed_deg").value),
                invert_pan=bool(self.get_parameter("invert_servo_dir").value),
                force_dry_run=force_dry,
            )
        else:
            self.driver = SimPanServo(
                max_pan_rad=max_pan_rad,
                max_speed_rad_s=float(self.get_parameter("max_pan_speed_rad_s").value),
            )

        ctrl_cfg = PanControllerConfig(
            max_pan_rad=max_pan_rad,
            enable_ibvs=bool(self.get_parameter("enable_ibvs").value),
            ibvs_ema_alpha=float(self.get_parameter("ibvs_ema_alpha").value),
            ibvs_deadband=float(self.get_parameter("ibvs_deadband").value),
            ibvs_kp_rad_s=float(self.get_parameter("ibvs_kp_rad_s").value),
            ibvs_kd_rad=float(self.get_parameter("ibvs_kd_rad").value),
            ibvs_max_slew_rad_s=float(self.get_parameter("ibvs_max_slew_rad_s").value),
            ibvs_target_timeout_sec=float(self.get_parameter("ibvs_target_timeout_sec").value),
            min_trash_confidence=float(self.get_parameter("min_trash_confidence").value),
            max_collectible_width_m=max_collect_w,
            external_cmd_timeout_sec=float(
                self.get_parameter("external_cmd_timeout_sec").value
            ),
            enable_standalone_sweep=bool(self.get_parameter("enable_standalone_sweep").value),
            sweep_max_rad=math.radians(float(self.get_parameter("sweep_max_deg").value)),
            sweep_step_rad=math.radians(float(self.get_parameter("sweep_step_deg").value)),
            sweep_dwell_sec=float(self.get_parameter("sweep_dwell_sec").value),
        )
        self.pan_controller = PanControllerCore(config=ctrl_cfg)

        perc_cfg = PerceptionBridgeConfig(
            cam_x_mount_m=float(self.get_parameter("camera_x_mount_m").value),
            cam_y_mount_m=float(self.get_parameter("camera_y_mount_m").value),
            cam_z_mount_m=float(self.get_parameter("camera_z_mount_m").value),
            max_stale_age_sec=float(self.get_parameter("max_stale_age_sec").value),
            max_collectible_width_m=max_collect_w,
            lateral_point_spacing_m=float(self.get_parameter("lateral_point_spacing_m").value),
            fallback_obstacle_radius_m=float(
                self.get_parameter("fallback_obstacle_radius_m").value
            ),
            min_range_m=float(self.get_parameter("min_range_m").value),
            max_range_m=float(self.get_parameter("max_range_m").value),
            voxel_decay_sec=float(self.get_parameter("voxel_decay_sec").value),
            grid_cell_m=float(self.get_parameter("grid_cell_m").value),
            obstacle_z_base_m=float(self.get_parameter("obstacle_z_base_m").value),
            contour_point_spacing_m=float(self.get_parameter("contour_point_spacing_m").value),
            shore_decay_sec=float(self.get_parameter("shore_decay_sec").value),
            obstacle_shadow_enabled=bool(self.get_parameter("obstacle_shadow_enabled").value),
            obstacle_shadow_depth_m=float(self.get_parameter("obstacle_shadow_depth_m").value),
            camera_hfov_rad=math.radians(float(self.get_parameter("camera_hfov_deg").value)),
            rear_verify_window_sec=float(self.get_parameter("rear_verify_window_sec").value),
        )
        self.max_pan_rad = max_pan_rad
        self._reverse_req_timeout = float(self.get_parameter("reverse_request_timeout_sec").value)
        self._reverse_req_sec: Optional[float] = None
        self.perception = PerceptionBridgeCore(config=perc_cfg)

        mount_hz = max(10.0, float(self.get_parameter("mount_rate_hz").value))
        publish_hz = max(1.0, float(self.get_parameter("publish_rate_hz").value))
        self._mount_dt = 1.0 / mount_hz
        self._last_mount_tick_sec: Optional[float] = None
        cmd_vel_topic = str(self.get_parameter("cmd_vel_topic").value)

        # --- Publishers ---
        self.mount_pub = (
            None
            if self.external_mount_driver
            else self.create_publisher(MountPoseState, "/usv/camera_mount_state", 20)
        )
        self.pan_cmd_deg_pub = self.create_publisher(Float32, "/camera/pan_cmd_deg", 20)
        self.person_alert_pub = self.create_publisher(Bool, "/usv/person_alert", 10)
        self.pc_pub = self.create_publisher(PointCloud2, "/camera_obstacles", 10)
        self.cmd_vel_pub = self.create_publisher(Twist, cmd_vel_topic, 10)
        self.rear_clear_pub = self.create_publisher(Bool, "/usv/rear_clear", 10)

        # --- Subscribers ---
        if self.external_mount_driver:
            self.mount_sub = self.create_subscription(
                MountPoseState, "/usv/camera_mount_state", self._ext_mount_cb, 20
            )
        self.reverse_req_sub = self.create_subscription(
            Bool, "/usv/reverse_request", self._reverse_request_cb, 10
        )
        self.imu_sub = self.create_subscription(Imu, "/usv/imu/data", self._imu_cb, 20)
        self.odom_sub = self.create_subscription(Odometry, "/odom", self._odom_cb, 10)
        self.pan_cmd_sub = self.create_subscription(
            Float32, "/usv/mission_pan_cmd", self._pan_cmd_cb, 10
        )
        self.mission_state_sub = self.create_subscription(
            String, "/usv/mission_state", self._mission_state_cb, 10
        )
        self.env_sub = self.create_subscription(
            EnvironmentState, "/usv/env_state", self._env_cb, 10
        )
        self._auto_mode: bool = bool(self.get_parameter("auto_on_start").value)
        self._parked_released: bool = False
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

        auto_mode_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.auto_mode_sub = self.create_subscription(
            Bool, "/usv/auto_mode", self._auto_mode_cb, auto_mode_qos
        )

        # --- Timers ---
        self.mount_timer = self.create_timer(self._mount_dt, self._mount_tick)
        self.pc_timer = self.create_timer(1.0 / publish_hz, self._obstacles_tick)

        mode_desc = (
            "EXTERNAL MOUNT (stm32_mavlink_bridge -> /camera/pan_cmd_deg)"
            if self.external_mount_driver
            else (
                f"WAVESHARE PCA9685 HAT (I2C{self.driver.i2c_bus} 0x{self.driver.address:02x}, "
                f"MG90S Pan CH{self.driver.pan_channel} / SG90 Tilt CH{self.driver.tilt_channel} locked {self.driver.tilt_fixed_deg:+.0f}°, "
                f"dry_run={self.driver.dry_run})"
                if isinstance(self.driver, Pca9685PanTiltDriver)
                else "SIM PAN SERVO (Gazebo dry-run)"
            )
        )
        self.get_logger().info(
            f"CameraPanBridge sẵn sàng [{mode_desc}]: pan=±{math.degrees(max_pan_rad):.0f}°, "
            f"mount={mount_hz:.0f}Hz, /camera_obstacles={publish_hz:.0f}Hz "
            f"(decay={perc_cfg.voxel_decay_sec:.1f}s, max_trash_w={max_collect_w:.2f}m)"
        )

    def _now_sec(self) -> float:
        return float(self.get_clock().now().nanoseconds) * 1.0e-9

    def _imu_cb(self, msg: Imu) -> None:
        q = msg.orientation
        self.pan_controller.update_imu_quaternion(q.x, q.y, q.z, q.w)

    def _odom_cb(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        _, _, yaw = quat_to_rpy(q.x, q.y, q.z, q.w)
        stamp_sec = extract_msg_stamp_sec(msg)
        ts = stamp_sec if stamp_sec > 0.0 else self._now_sec()
        self.perception.update_odom_pose(p.x, p.y, yaw, timestamp_sec=ts)

    def _pan_cmd_cb(self, msg: Float32) -> None:
        self.pan_controller.update_external_cmd(float(msg.data), self._now_sec())

    def _mission_state_cb(self, msg: String) -> None:
        self.pan_controller.update_mission_state(msg.data)

    def _publish_emergency_zero_twist(self) -> None:
        self.cmd_vel_pub.publish(Twist())

    def _ext_mount_cb(self, msg: MountPoseState) -> None:
        self._ext_pan_rad = float(msg.pan_angle_rad)
        self._ext_pan_moving = bool(msg.is_pan_moving)
        stamp_sec = extract_msg_stamp_sec(msg)
        if stamp_sec <= 0.0:
            stamp_sec = self._now_sec()
        self.perception.record_mount_sample(
            timestamp_sec=stamp_sec,
            pan_angle_rad=self._ext_pan_rad,
            is_pan_moving=self._ext_pan_moving,
        )

    def _reverse_request_cb(self, msg: Bool) -> None:
        self._reverse_req_sec = self._now_sec() if bool(msg.data) else None

    def _auto_mode_cb(self, msg: Bool) -> None:
        want = bool(msg.data)
        if want != self._auto_mode:
            self._auto_mode = want
            if want:
                self._parked_released = False
                self.get_logger().info("CameraPanBridge: AUTO ON -> kích hoạt xoay quét & IBVS.")
            else:
                self.get_logger().info(
                    "CameraPanBridge: AUTO OFF (stop/rc) -> trả cổ camera về 0° và nhả xung PWM."
                )

    def _env_cb(self, msg: EnvironmentState) -> None:
        now_sec = self._now_sec()
        alert_now = bool(getattr(msg, "person_alert", False))
        alert_prev = bool(getattr(self, "_last_person_alert", False))
        if alert_now or alert_prev:
            self.person_alert_pub.publish(Bool(data=alert_now))
        self._last_person_alert = alert_now
        res = self.perception.ingest_env_state(msg, now_sec)
        if res.emergency_stop:
            self._publish_emergency_zero_twist()
            return
        if res.stale_rejected or not self._auto_mode:
            return
        cur_pan = self._ext_pan_rad if self.external_mount_driver else self.driver.present_pan_rad
        self.pan_controller.ingest_env_objects_for_ibvs(
            msg.objects,
            now_sec=now_sec,
            current_pan_rad=cur_pan,
        )

    def _mount_tick(self) -> None:
        now_clock = self.get_clock().now()
        now_sec = float(now_clock.nanoseconds) * 1.0e-9
        if self._last_mount_tick_sec is None:
            dt = self._mount_dt
        else:
            raw_dt = now_sec - self._last_mount_tick_sec
            dt = raw_dt if 0.0 < raw_dt <= 0.25 else self._mount_dt
        self._last_mount_tick_sec = now_sec

        cur_pan = self._ext_pan_rad if self.external_mount_driver else self.driver.present_pan_rad
        cur_moving = (
            self._ext_pan_moving if self.external_mount_driver else self.driver.is_pan_moving
        )

        if not self._auto_mode:
            desired_pan = 0.0
            self.pan_cmd_deg_pub.publish(Float32(data=0.0))
            if self.external_mount_driver or self.mount_pub is None:
                return
            if not self._parked_released and abs(self.driver.present_pan_rad) > 0.02:
                self.driver.set_goal_angle_rad(0.0)
                servo_state = self.driver.step(dt)
            else:
                self._parked_released = True
                if hasattr(self.driver, "release_pwm"):
                    servo_state = self.driver.release_pwm()
                else:
                    self.driver.set_goal_angle_rad(0.0)
                    servo_state = self.driver.step(dt)
        else:
            desired_pan, _mode = self.pan_controller.step(
                now_sec=now_sec,
                current_pan_rad=cur_pan,
                is_pan_moving=cur_moving,
            )
            # Khi guidance xin lùi mà phía sau chưa được nhìn: xoay camera sang bên chưa thấy
            # (trừ lúc mission_manager đang quét 360° có quyền tuyệt đối).
            if (
                self._reverse_req_sec is not None
                and (now_sec - self._reverse_req_sec) <= self._reverse_req_timeout
                and self.pan_controller.mission_state != STATE_SCAN_360
            ):
                side = self.perception.rear_unseen_side(now_sec)
                if side != 0:
                    desired_pan = float(side) * self.max_pan_rad

            self.pan_cmd_deg_pub.publish(Float32(data=float(math.degrees(desired_pan))))
            if self.external_mount_driver or self.mount_pub is None:
                return

            self.driver.set_goal_angle_rad(desired_pan)
            servo_state = self.driver.step(dt)
        self.perception.record_mount_sample(
            timestamp_sec=now_sec,
            pan_angle_rad=servo_state.pan_angle_rad,
            is_pan_moving=servo_state.is_pan_moving,
        )

        mount_msg = MountPoseState()
        mount_msg.header.stamp = now_clock.to_msg()
        mount_msg.header.frame_id = "camera_link"
        mount_msg.roll_rad = float(self.pan_controller.roll_rad)
        mount_msg.pitch_rad = float(self.pan_controller.pitch_rad)
        mount_msg.pan_angle_rad = float(servo_state.pan_angle_rad)
        mount_msg.is_pan_moving = bool(servo_state.is_pan_moving)
        self.mount_pub.publish(mount_msg)

        if self.tf_broadcaster is not None:
            tf_msg = TransformStamped()
            tf_msg.header.stamp = now_clock.to_msg()
            tf_msg.header.frame_id = "base_link"
            tf_msg.child_frame_id = "camera_link"
            tf_msg.transform.translation.x = self._cam_x_mount_m
            tf_msg.transform.translation.y = self._cam_y_mount_m
            tf_msg.transform.translation.z = self._cam_z_mount_m
            half_pan = 0.5 * float(servo_state.pan_angle_rad)
            tf_msg.transform.rotation.x = 0.0
            tf_msg.transform.rotation.y = 0.0
            tf_msg.transform.rotation.z = math.sin(half_pan)
            tf_msg.transform.rotation.w = math.cos(half_pan)
            self.tf_broadcaster.sendTransform(tf_msg)

    def _pack_pointcloud2(self, pts: Sequence[Tuple[float, float, float]]) -> PointCloud2:
        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = "base_link"

        fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        point_step = 12
        msg = PointCloud2()
        msg.header = header
        msg.height = 1
        msg.width = len(pts)
        msg.fields = fields
        msg.is_bigendian = False
        msg.point_step = point_step
        msg.row_step = point_step * len(pts)
        msg.is_dense = True
        msg.data = pack_pointcloud2_bytes(pts)
        return msg

    def _obstacles_tick(self) -> None:
        if self.perception.robot_pose_odom is None:
            return
        now_sec = self._now_sec()
        active_pts = self.perception.prune_and_project_to_base(now_sec)
        self.pc_pub.publish(self._pack_pointcloud2(active_pts))
        self.rear_clear_pub.publish(Bool(data=bool(self.perception.rear_clear(now_sec))))

    def destroy_node(self) -> bool:
        if hasattr(self.driver, "close"):
            self.driver.close()
        return super().destroy_node()


def main(args: Optional[Sequence[str]] = None) -> None:
    if not RCLPY_AVAILABLE:
        raise RuntimeError("Không thể khởi chạy CameraPanBridgeNode vì thiếu rclpy.")
    rclpy.init(args=args)
    node = CameraPanBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
