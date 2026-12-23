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
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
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

from usv_navigation.guidance_core import *  # noqa: F401, F403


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
        self.declare_parameter("auto_on_start", True)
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

        self.declare_parameter("v_cruise", 0.65)
        self.declare_parameter("v_rev_max", 0.20)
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
        self._auto_mode_active: bool = bool(self.get_parameter("auto_on_start").value)
        self._topic_person_alert: bool = False
        self._env_person_alert: bool = False
        self._env_system_status: int = STATUS_RUNNING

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
        self.shore_emerg_pub = self.create_publisher(Bool, "/usv/shore_emergency", 10)
        self.rear_clear_sub = self.create_subscription(
            Bool, "/usv/rear_clear", self._rear_clear_cb, 10
        )
        auto_mode_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.auto_mode_sub = self.create_subscription(
            Bool, "/usv/auto_mode", self._auto_mode_cb, auto_mode_qos
        )
        self.person_alert_sub = self.create_subscription(
            Bool, "/usv/person_alert", self._person_alert_cb, 10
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

    def _apply_safety_state(self, source: str) -> bool:
        was_emergency = self.core.emergency_stop
        combined_alert = self._topic_person_alert or self._env_person_alert
        is_emergency = self.core.update_safety_state(
            person_alert=combined_alert,
            system_status=self._env_system_status,
        )
        if is_emergency:
            if not was_emergency:
                self.get_logger().warn(
                    f"EMERGENCY_STOP kích hoạt ({source})! "
                    f"topic_person={self._topic_person_alert}, "
                    f"env_person={self._env_person_alert}, "
                    f"system_status={self._env_system_status}"
                )
            if bool(self.get_parameter("enabled").value):
                self._publish_twist(0.0, 0.0)
        return is_emergency

    def _person_alert_cb(self, msg: Bool) -> None:
        self._topic_person_alert = bool(msg.data)
        self._apply_safety_state("/usv/person_alert")

    def _env_cb(self, msg: EnvironmentState) -> None:
        now_sec = self._now_sec()
        self._env_person_alert = bool(msg.person_alert)
        self._env_system_status = int(msg.system_status)
        if self._apply_safety_state("/usv/env_state"):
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
        self.core.ingest_shorelines(
            shorelines=getattr(msg, "shorelines", ()),
            frame_id=str(msg.frame_id),
            now_sec=now_sec,
        )

    def _auto_mode_cb(self, msg: Bool) -> None:
        self._auto_mode_active = bool(msg.data)
        if not self._auto_mode_active:
            self._publish_twist(0.0, 0.0)

    def _rear_clear_cb(self, msg: Bool) -> None:
        self.core.rear_clear = bool(msg.data)

    def _control_tick(self) -> None:
        self.core.config.enabled = bool(self.get_parameter("enabled").value) and self._auto_mode_active
        res = self.core.step(robot_pose=self.robot_pose, now_sec=self._now_sec())
        self.mode_pub.publish(String(data=res.mode))
        self.reverse_req_pub.publish(Bool(data=bool(self.core.reverse_requested)))
        self.shore_emerg_pub.publish(Bool(data=bool(res.shore_emergency)))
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
