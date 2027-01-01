#!/usr/bin/env python3
"""
Cổng an toàn đi lùi dựa trên độ tươi Costmap (`Costmap-Freshness Reverse Gate`, T_fresh = 18 s).

Chặn 100% lệnh lùi (`vx < -0.01`) từ `/cmd_vel_nav` (MPPI hoặc guidance_node) nếu:
  1. Bất kỳ điểm nào của hộp thân tàu `0.55 x 0.32 m` tại `0.0, -0.20, -0.40 m` sau đuôi
     có `occ >= 99` (hoặc `occ < 0` chưa biết) trên `/local_costmap/costmap` (`int8`).
  2. Ô đó chưa từng được quét hoặc đã quá hạn `T_fresh = 18.0 s` trong `freshness_grid`.
  3. Phát hiện kẹt đuôi trượt (`< 0.05 m` trong `0.80 s` sau `0.90 s` grace) -> chốt
     `stall_latched = True` cho tới khi nhận lệnh ngừng lùi/tiến (`vx_in >= 0.0`).
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Dict, Optional, Sequence, Tuple

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import OccupancyGrid, Odometry
    from std_msgs.msg import Bool
    from usv_interfaces.msg import MountPoseState

    RCLPY_AVAILABLE = True
except ImportError:  # pragma: no cover
    rclpy = None  # type: ignore[assignment]
    Node = object  # type: ignore[assignment,misc]
    Twist = None  # type: ignore[assignment]
    OccupancyGrid = None  # type: ignore[assignment]
    Odometry = None  # type: ignore[assignment]
    Bool = None  # type: ignore[assignment]
    MountPoseState = None  # type: ignore[assignment]
    RCLPY_AVAILABLE = False

GridKey = Tuple[int, int]


def _yaw_from_quat(qx: float, qy: float, qz: float, qw: float) -> float:
    siny = 2.0 * (qw * qz + qx * qy)
    cosy = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny, cosy)


def _rpy_from_quat(qx: float, qy: float, qz: float, qw: float) -> Tuple[float, float, float]:
    sinr = 2.0 * (qw * qx + qy * qz)
    cosr = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr, cosr)

    sinp = 2.0 * (qw * qy - qz * qx)
    pitch = math.copysign(0.5 * math.pi, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)
    yaw = _yaw_from_quat(qx, qy, qz, qw)
    return (roll, pitch, yaw)


@dataclass
class ReverseGateConfig:
    freshness_sec: float = 18.0
    grid_res_m: float = 0.05
    hull_length_m: float = 0.55
    hull_width_m: float = 0.32
    occ_lethal_thresh: int = 99
    v_rev_max: float = 0.20
    reverse_shifts_m: Tuple[float, ...] = (0.0, -0.20, -0.40)
    hfov_rad: float = math.radians(66.0)
    cone_min_m: float = 0.50
    cone_max_m: float = 4.00
    ray_step_deg: float = 2.0
    max_pitch_deg: float = 3.5
    max_roll_deg: float = 6.0
    rearm_clear_dist_m: float = 0.30
    stall_grace_sec: float = 0.90
    stall_window_sec: float = 0.80
    stall_min_disp_m: float = 0.05


@dataclass(frozen=True)
class ReverseGateDecision:
    vx_out: float
    wz_out: float
    reverse_blocked: bool
    reason: str


class ReverseGateCore:
    """Lõi cổng lùi `Costmap-Freshness` bằng Python thuần."""

    def __init__(self, config: Optional[ReverseGateConfig] = None) -> None:
        self.config: ReverseGateConfig = config if config is not None else ReverseGateConfig()
        self.freshness_grid: Dict[GridKey, float] = {}
        self.robot_pose: Optional[Tuple[float, float, float]] = None

        self._costmap_origin: Tuple[float, float] = (0.0, 0.0)
        self._costmap_res: float = 0.05
        self._costmap_w: int = 0
        self._costmap_h: int = 0
        self._costmap_data: Sequence[int] = ()

        self.armed: bool = True
        self.person_alert: bool = False
        self.shore_emergency: bool = False
        self._disarm_pose_xy: Optional[Tuple[float, float]] = None

        self.stall_latched: bool = False
        self._rev_start_sec: Optional[float] = None
        self._window_start_sec: Optional[float] = None
        self._window_anchor_xy: Optional[Tuple[float, float]] = None

    def _to_key(self, wx: float, wy: float) -> GridKey:
        res = max(0.01, float(self.config.grid_res_m))
        return (math.floor(wx / res), math.floor(wy / res))

    def _reset_stall(self) -> None:
        self._rev_start_sec = None
        self._window_start_sec = None
        self._window_anchor_xy = None

    def set_armed_state(self, armed: bool) -> None:
        want = bool(armed)
        if not want:
            self.armed = False
            self._reset_stall()
            self.stall_latched = False
            if self.robot_pose is not None:
                self._disarm_pose_xy = (self.robot_pose[0], self.robot_pose[1])
            return

        if not self.armed and want:
            if self._disarm_pose_xy is not None and self.robot_pose is not None:
                dist = math.hypot(
                    self.robot_pose[0] - self._disarm_pose_xy[0],
                    self.robot_pose[1] - self._disarm_pose_xy[1],
                )
                if dist > float(self.config.rearm_clear_dist_m):
                    self.freshness_grid.clear()
            self._disarm_pose_xy = None
        self.armed = True

    def set_person_alert(self, active: bool) -> None:
        self.person_alert = bool(active)
        if self.person_alert:
            self._reset_stall()
            self.stall_latched = False

    def set_shore_emergency(self, active: bool) -> None:
        self.shore_emergency = bool(active)

    def update_costmap(
        self,
        origin_x: float,
        origin_y: float,
        resolution: float,
        width: int,
        height: int,
        data: Sequence[int],
    ) -> None:
        self._costmap_origin = (float(origin_x), float(origin_y))
        self._costmap_res = max(0.005, float(resolution))
        self._costmap_w = int(width)
        self._costmap_h = int(height)
        self._costmap_data = data

    def query_costmap_occ(self, wx: float, wy: float) -> Optional[int]:
        if self._costmap_w <= 0 or self._costmap_h <= 0 or not self._costmap_data:
            return None
        ix = math.floor((wx - self._costmap_origin[0]) / self._costmap_res)
        iy = math.floor((wy - self._costmap_origin[1]) / self._costmap_res)
        if ix < 0 or ix >= self._costmap_w or iy < 0 or iy >= self._costmap_h:
            return None
        return int(self._costmap_data[iy * self._costmap_w + ix])

    def _stamp_hull_footprint(self, x: float, y: float, yaw: float, now_sec: float) -> None:
        hl = 0.5 * float(self.config.hull_length_m)
        hw = 0.5 * float(self.config.hull_width_m)
        res = max(0.02, float(self.config.grid_res_m))
        c, s = math.cos(yaw), math.sin(yaw)

        xs: list[float] = []
        lx = -hl
        while lx < hl - 1.0e-6:
            xs.append(lx)
            lx += res
        xs.append(hl)

        ys: list[float] = []
        ly = -hw
        while ly < hw - 1.0e-6:
            ys.append(ly)
            ly += res
        ys.append(hw)

        for px in xs:
            for py in ys:
                wx = x + px * c - py * s
                wy = y + px * s + py * c
                self.freshness_grid[self._to_key(wx, wy)] = now_sec

    def prune_expired(self, now_sec: float) -> None:
        limit = max(0.1, float(self.config.freshness_sec))
        expired = [k for k, ts in self.freshness_grid.items() if (now_sec - ts) > limit]
        for k in expired:
            del self.freshness_grid[k]

    def update_odom(self, x: float, y: float, yaw: float, now_sec: float) -> None:
        self.robot_pose = (float(x), float(y), float(yaw))
        self._stamp_hull_footprint(self.robot_pose[0], self.robot_pose[1], self.robot_pose[2], now_sec)

    def update_mount_and_stamp_cone(
        self,
        pan_rad: float,
        is_settled: bool,
        roll_rad: float,
        pitch_rad: float,
        now_sec: float,
    ) -> int:
        """Quét nón camera (chỉ khi `is_settled` & qua Tilt Gating); dừng tia ngay khi gặp `occ >= 99`."""
        if self.robot_pose is None or not is_settled:
            return 0
        if (
            abs(math.degrees(pitch_rad)) > float(self.config.max_pitch_deg)
            or abs(math.degrees(roll_rad)) > float(self.config.max_roll_deg)
        ):
            return 0

        rx, ry, ryaw = self.robot_pose
        cam_yaw = ryaw + float(pan_rad)
        half_hfov = 0.5 * float(self.config.hfov_rad)
        step_rad = math.radians(max(0.5, float(self.config.ray_step_deg)))
        r_step = max(0.02, float(self.config.grid_res_m))
        r_min = float(self.config.cone_min_m)
        r_max = float(self.config.cone_max_m)
        occ_thresh = int(self.config.occ_lethal_thresh)

        stamped = 0
        ang = -half_hfov
        while ang <= half_hfov + 1.0e-6:
            ray_yaw = cam_yaw + ang
            ca, sa = math.cos(ray_yaw), math.sin(ray_yaw)
            r = r_min
            while r <= r_max + 1.0e-6:
                wx = rx + r * ca
                wy = ry + r * sa
                occ = self.query_costmap_occ(wx, wy)
                if occ is None or occ < 0 or occ >= occ_thresh:
                    # Dừng tia tại vật cản / UNKNOWN / ngoài biên -> không tô tươi vùng khuất
                    break
                self.freshness_grid[self._to_key(wx, wy)] = now_sec
                stamped += 1
                r += r_step
            ang += step_rad
        return stamped

    def _check_reverse_boxes_safe(self, now_sec: float) -> bool:
        if self.robot_pose is None:
            return False
        rx, ry, ryaw = self.robot_pose
        c, s = math.cos(ryaw), math.sin(ryaw)
        hl = 0.5 * float(self.config.hull_length_m)
        hw = 0.5 * float(self.config.hull_width_m)
        t_fresh = float(self.config.freshness_sec)
        occ_thresh = int(self.config.occ_lethal_thresh)

        # Lấy mẫu chu vi + tâm hộp thân tàu tại từng bước lùi (0, -0.2, -0.4 m)
        sample_local = [
            (0.0, 0.0),
            (-hl, 0.0), (-hl, hw), (-hl, -hw),
            (0.0, hw), (0.0, -hw),
            (hl, hw), (hl, -hw),
        ]
        for shift_x in self.config.reverse_shifts_m:
            for lx, ly in sample_local:
                px_local = shift_x + lx
                wx = rx + px_local * c - ly * s
                wy = ry + px_local * s + ly * c
                occ = self.query_costmap_occ(wx, wy)
                if occ is None or occ < 0 or occ >= occ_thresh:
                    return False
                ts = self.freshness_grid.get(self._to_key(wx, wy))
                if ts is None or (now_sec - ts) > t_fresh:
                    return False
        return True

    def filter_cmd_vel(self, vx_in: float, wz_in: float, now_sec: float) -> ReverseGateDecision:
        if not self.armed or self.person_alert:
            self._reset_stall()
            return ReverseGateDecision(0.0, 0.0, False, "DISARMED_OR_ALERT")

        if vx_in >= -0.01:
            if vx_in >= 0.0:
                self.stall_latched = False
            self._reset_stall()
            vx_out = 0.0 if (self.shore_emergency and vx_in > 0.0) else float(vx_in)
            return ReverseGateDecision(
                vx_out,
                float(wz_in),
                False,
                "SHORE_EMERGENCY_CLAMP" if (self.shore_emergency and vx_in > 0.0) else "FORWARD_OR_STOP",
            )

        if self.stall_latched:
            return ReverseGateDecision(0.0, float(wz_in), True, "STALL_LATCHED")

        if not self._check_reverse_boxes_safe(now_sec):
            self._reset_stall()
            return ReverseGateDecision(0.0, float(wz_in), True, "COSTMAP_OR_STALE_BLOCKED")

        # Theo dõi kẹt đuôi trượt (grace 0.90s -> sau grace mới bắt đầu cửa sổ 0.80s đo >= 0.05m)
        if self._rev_start_sec is None:
            self._rev_start_sec = now_sec
            self._window_start_sec = None
            self._window_anchor_xy = None
        elif (now_sec - self._rev_start_sec) >= float(self.config.stall_grace_sec):
            if self._window_start_sec is None or self._window_anchor_xy is None:
                self._window_start_sec = now_sec
                self._window_anchor_xy = (
                    (self.robot_pose[0], self.robot_pose[1]) if self.robot_pose is not None else None
                )
            elif (now_sec - self._window_start_sec) >= float(self.config.stall_window_sec):
                if self.robot_pose is not None:
                    disp = math.hypot(
                        self.robot_pose[0] - self._window_anchor_xy[0],
                        self.robot_pose[1] - self._window_anchor_xy[1],
                    )
                    if disp < float(self.config.stall_min_disp_m):
                        self.stall_latched = True
                        self._reset_stall()
                        return ReverseGateDecision(0.0, float(wz_in), True, "STALL_LATCHED")
                self._window_start_sec = now_sec
                self._window_anchor_xy = (
                    (self.robot_pose[0], self.robot_pose[1]) if self.robot_pose is not None else None
                )

        vx_clamped = max(-abs(float(self.config.v_rev_max)), float(vx_in))
        return ReverseGateDecision(vx_clamped, float(wz_in), False, "REVERSE_ALLOWED")


class ReverseGateNode(Node):  # type: ignore[misc]
    """Node cổng lùi duy nhất: `/cmd_vel_nav` -> kiểm tra `T_fresh=18s` & `occ<99` -> `/cmd_vel`."""

    def __init__(self) -> None:
        if not RCLPY_AVAILABLE:
            raise RuntimeError("rclpy is required to run ReverseGateNode")
        super().__init__("reverse_gate")
        self.declare_parameter("freshness_sec", 18.0)
        self.declare_parameter("v_rev_max", 0.20)
        self.declare_parameter("auto_on_start", True)

        cfg = ReverseGateConfig(
            freshness_sec=float(self.get_parameter("freshness_sec").value),
            v_rev_max=float(self.get_parameter("v_rev_max").value),
        )
        self.core = ReverseGateCore(cfg)
        self.core.set_armed_state(bool(self.get_parameter("auto_on_start").value))
        self._last_roll_rad: float = 0.0
        self._last_pitch_rad: float = 0.0

        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.blocked_pub = self.create_publisher(Bool, "/usv/reverse_blocked", 10)

        costmap_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        auto_mode_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(Twist, "/cmd_vel_nav", self._cmd_cb, 10)
        self.create_subscription(Odometry, "/odom", self._odom_cb, 10)
        self.create_subscription(
            OccupancyGrid, "/local_costmap/costmap", self._costmap_cb, costmap_qos
        )
        self.create_subscription(MountPoseState, "/usv/camera_mount_state", self._mount_cb, 20)
        self.create_subscription(Bool, "/usv/auto_mode", self._auto_cb, auto_mode_qos)
        self.create_subscription(Bool, "/usv/person_alert", self._alert_cb, 10)
        self.create_subscription(Bool, "/usv/shore_emergency", self._shore_emerg_cb, 10)

    def _now_sec(self) -> float:
        return float(self.get_clock().now().nanoseconds) * 1.0e-9

    def _auto_cb(self, msg: Bool) -> None:
        self.core.set_armed_state(bool(msg.data))

    def _alert_cb(self, msg: Bool) -> None:
        self.core.set_person_alert(bool(msg.data))

    def _shore_emerg_cb(self, msg: Bool) -> None:
        self.core.set_shore_emergency(bool(msg.data))

    def _odom_cb(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        roll, pitch, yaw = _rpy_from_quat(q.x, q.y, q.z, q.w)
        self._last_roll_rad = roll
        self._last_pitch_rad = pitch
        now_sec = self._now_sec()
        self.core.update_odom(p.x, p.y, yaw, now_sec)
        self.core.prune_expired(now_sec)

    def _costmap_cb(self, msg: OccupancyGrid) -> None:
        self.core.update_costmap(
            origin_x=msg.info.origin.position.x,
            origin_y=msg.info.origin.position.y,
            resolution=msg.info.resolution,
            width=msg.info.width,
            height=msg.info.height,
            data=msg.data,
        )

    def _mount_cb(self, msg: MountPoseState) -> None:
        self.core.update_mount_and_stamp_cone(
            pan_rad=float(msg.pan_angle_rad),
            is_settled=not bool(msg.is_pan_moving),
            roll_rad=float(msg.roll_rad) if abs(float(msg.roll_rad)) > 1e-6 else self._last_roll_rad,
            pitch_rad=float(msg.pitch_rad) if abs(float(msg.pitch_rad)) > 1e-6 else self._last_pitch_rad,
            now_sec=self._now_sec(),
        )

    def _cmd_cb(self, msg: Twist) -> None:
        now_sec = self._now_sec()
        dec = self.core.filter_cmd_vel(msg.linear.x, msg.angular.z, now_sec)
        if (
            dec.reason == "DISARMED_OR_ALERT"
            and (abs(float(msg.linear.x)) > 1e-3 or abs(float(msg.angular.z)) > 1e-3)
        ):
            last_w = getattr(self, "_last_disarm_warn_sec", -1e9)
            if (now_sec - last_w) >= 3.0:
                self._last_disarm_warn_sec = now_sec
                self.get_logger().warn(
                    f"ReverseGate cắt cmd_vel_nav=({msg.linear.x:.2f}, {msg.angular.z:.2f}) -> (0, 0) "
                    f"vì armed={self.core.armed}, person_alert={self.core.person_alert} "
                    "(chạy lại 'usv start' để đồng bộ /usv/auto_mode)."
                )
        out = Twist()
        out.linear.x = dec.vx_out
        out.angular.z = dec.wz_out
        self.cmd_pub.publish(out)
        self.blocked_pub.publish(Bool(data=dec.reverse_blocked))


def main(args: Optional[Sequence[str]] = None) -> None:
    if not RCLPY_AVAILABLE:
        raise RuntimeError("rclpy is required to run ReverseGateNode")
    rclpy.init(args=args)
    node = ReverseGateNode()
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
