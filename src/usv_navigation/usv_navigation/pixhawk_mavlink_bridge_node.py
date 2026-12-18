#!/usr/bin/env python3
"""
Node Cầu nối MAVLink / MAVROS cho Pixhawk 6C (`pixhawk_mavlink_bridge_node`).

Tuân thủ nghiêm ngặt Kiến trúc Bộ não kép (.agents/rules/usv-ros2.md):
  - Tầng 1 (Pixhawk 6C NavEKF3): Nhận `/mavros/local_position/odom` & `/mavros/imu/data`
    (SensorDataQoS) và chuyển tiếp sang `/odom` & `/usv/imu/data` (Reliable QoS) để
    `mission_manager` và Nav2 hoạt động liền mạch không cần `robot_localization` EKF.
  - Giao tiếp vận tốc REP-103 FLU (`enable_stamped_cmd_vel: false`): Nhận `Twist`
    từ `/cmd_vel`, kẹp biên vận tốc cho thân tàu `0.55 x 0.32 x 0.20 m` (`2.65 kg`),
    giới hạn gia tốc (slew-rate limiting), giám sát watchdog `0.5 s`, ngắt khẩn cấp
    khi mất kết nối hoặc thoát `GUIDED`, và phát đều đặn ở `20 Hz` tới
    `/mavros/setpoint_velocity/cmd_vel_unstamped` (kèm fallback `TwistStamped` tùy chọn).
  - Không trộn PWM động cơ trên ROS 2 (Pixhawk 6C ArduRover tự trộn Skid-Steer Tầng 5).
  - Lõi tính toán viết bằng Python thuần (không phụ thuộc NumPy, tách biệt khỏi
    `rclpy` và tự động fallback an toàn nếu chưa cài `mavros_msgs`).
"""

from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
import threading
from typing import Any, Dict, Optional, Tuple

try:
    import rclpy
    from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import Twist, TwistStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu
    from std_msgs.msg import String
    from std_srvs.srv import Trigger

    RCLPY_AVAILABLE = True
except ImportError:  # pragma: no cover - cho phép chạy pytest Python thuần không cần source ROS 2
    rclpy = None  # type: ignore[assignment]
    Node = object  # type: ignore[assignment,misc]
    RCLPY_AVAILABLE = False

try:
    from mavros_msgs.msg import State as MavrosState
    from mavros_msgs.srv import CommandBool, SetMavFrame, SetMode

    MAVROS_MSGS_AVAILABLE = True
except ImportError:
    MavrosState = None  # type: ignore[assignment]
    CommandBool = None  # type: ignore[assignment]
    SetMavFrame = None  # type: ignore[assignment]
    SetMode = None  # type: ignore[assignment]
    MAVROS_MSGS_AVAILABLE = False

# MAVLink MAV_FRAME_BODY_NED = 8 (body-fixed frame: X-Forward, Y-Right, Z-Down;
# MAVROS setpoint_velocity tự động biến đổi REP-103 FLU sang BODY_NED).
MAV_FRAME_BODY_NED = 8

REASON_OK = "OK"
REASON_HOLD_STOP = "HOLD_STOP"
REASON_FCU_DISCONNECTED = "FCU_DISCONNECTED"
REASON_NOT_GUIDED = "NOT_GUIDED"
REASON_IDLE_NO_CMD = "IDLE_NO_CMD"
REASON_CMD_TIMEOUT = "CMD_TIMEOUT"


def sanitize_finite(value: float, fallback: float = 0.0) -> float:
    """Trả về số thực hữu hạn; thay thế NaN / Inf bằng giá trị an toàn."""
    val = float(value)
    return val if math.isfinite(val) else float(fallback)


def clamp(value: float, low: float, high: float) -> float:
    """Kẹp giá trị số thực trong đoạn [low, high]."""
    lo = min(float(low), float(high))
    hi = max(float(low), float(high))
    val = sanitize_finite(value, 0.0)
    if val < lo:
        return lo
    if val > hi:
        return hi
    return val


def slew_limit(current: float, target: float, max_rate: float, dt: float) -> float:
    """Giới hạn độ biến thiên vận tốc theo gia tốc cực đại `max_rate * dt`."""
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


@dataclass
class BridgeConfig:
    """Cấu hình động học và an toàn cho cầu nối vận tốc USV -> Pixhawk 6C."""

    vx_min: float = -0.35
    vx_max: float = 0.80
    wz_max: float = 1.00
    ax_max: float = 0.80
    az_max: float = 1.50
    cmd_timeout_sec: float = 0.50
    stream_rate_hz: float = 20.0
    require_fcu_connected: bool = True
    require_guided_mode: bool = True


@dataclass
class FcuStateSnapshot:
    """Ảnh chụp trạng thái Pixhawk 6C từ `/mavros/state`."""

    connected: bool = False
    armed: bool = False
    guided: bool = False
    manual_input: bool = False
    mode: str = "UNKNOWN"
    system_status: int = 0

    @property
    def is_guided_mode(self) -> bool:
        """Kiểm tra ArduRover thực sự đang ở chế độ `GUIDED`."""
        return self.mode.strip().upper() == "GUIDED"


@dataclass
class VelocityStepResult:
    """Kết quả một chu kỳ tính toán setpoint vận tốc 20 Hz."""

    vx: float
    wz: float
    reason: str
    timed_out: bool = False
    emergency_zeroed: bool = False


@dataclass
class PixhawkBridgeCore:
    """
    Lõi điều khiển vận tốc & an toàn Python thuần (không phụ thuộc ROS 2 / NumPy).

    Đảm bảo:
      1. Kẹp biên REP-103 FLU: `linear.x` thuộc `[vx_min, vx_max]`, `angular.z` thuộc `[-wz_max, +wz_max]`.
      2. Giới hạn gia tốc (slew-rate) mượt theo `ax_max`, `az_max` tránh giật thân tàu 2.65 kg.
      3. Watchdog tự về `(0.0, 0.0)` ngay khi quá `cmd_timeout_sec` (0.5 s) không có lệnh `/cmd_vel`.
      4. Ngắt khẩn cấp về `(0.0, 0.0)` ngay lập tức khi FCU mất kết nối, không ở `GUIDED`,
         hoặc nhận lệnh `hold_stop` (vẫn phát đều gói 0.0 ở 20 Hz để giữ luồng setpoint).
    """

    config: BridgeConfig = field(default_factory=BridgeConfig)
    fcu_state: FcuStateSnapshot = field(default_factory=FcuStateSnapshot)
    raw_vx: float = 0.0
    raw_wz: float = 0.0
    target_vx: float = 0.0
    target_wz: float = 0.0
    current_vx: float = 0.0
    current_wz: float = 0.0
    last_cmd_time_sec: Optional[float] = None
    last_step_time_sec: Optional[float] = None
    hold_stop_latched: bool = False
    last_reason: str = REASON_IDLE_NO_CMD

    def clamp_velocity(self, vx: float, wz: float) -> Tuple[float, float]:
        """Kẹp biên vận tốc tịnh tiến (+X mũi tàu) và vận tốc góc (+Yaw ngược chiều kim đồng hồ)."""
        wz_lim = abs(float(self.config.wz_max))
        clamped_vx = clamp(vx, self.config.vx_min, self.config.vx_max)
        clamped_wz = clamp(wz, -wz_lim, wz_lim)
        return (clamped_vx, clamped_wz)

    def update_cmd_vel(self, vx: float, wz: float, now_sec: float) -> Tuple[float, float]:
        """Cập nhật lệnh `/cmd_vel` mới nhất từ Nav2 hoặc `mission_manager`."""
        self.raw_vx = sanitize_finite(vx, 0.0)
        self.raw_wz = sanitize_finite(wz, 0.0)
        self.target_vx, self.target_wz = self.clamp_velocity(self.raw_vx, self.raw_wz)
        self.last_cmd_time_sec = sanitize_finite(now_sec, 0.0)
        return (self.target_vx, self.target_wz)

    def update_fcu_state(
        self,
        connected: bool,
        armed: bool,
        mode: str,
        guided: bool = False,
        manual_input: bool = False,
        system_status: int = 0,
    ) -> None:
        """Cập nhật trạng thái Pixhawk 6C và xóa ngay vận tốc tích lũy nếu mất quyền GUIDED."""
        self.fcu_state = FcuStateSnapshot(
            connected=bool(connected),
            armed=bool(armed),
            guided=bool(guided),
            manual_input=bool(manual_input),
            mode=str(mode or "UNKNOWN"),
            system_status=int(system_status),
        )
        if self.config.require_fcu_connected and not self.fcu_state.connected:
            self.current_vx = 0.0
            self.current_wz = 0.0
            self.last_reason = REASON_FCU_DISCONNECTED
        elif self.config.require_guided_mode and not self.fcu_state.is_guided_mode:
            self.current_vx = 0.0
            self.current_wz = 0.0
            self.last_reason = REASON_NOT_GUIDED

    def trigger_hold_stop(self) -> VelocityStepResult:
        """Chốt dừng khẩn cấp HOLD và đưa toàn bộ vận tốc mục tiêu/tức thời về 0."""
        self.hold_stop_latched = True
        self.target_vx = 0.0
        self.target_wz = 0.0
        self.current_vx = 0.0
        self.current_wz = 0.0
        self.last_reason = REASON_HOLD_STOP
        return VelocityStepResult(
            vx=0.0,
            wz=0.0,
            reason=REASON_HOLD_STOP,
            timed_out=False,
            emergency_zeroed=True,
        )

    def clear_hold_stop(self) -> None:
        """Mở chốt HOLD (khi gọi `set_guided`) và khởi động lại mềm từ vận tốc 0."""
        self.hold_stop_latched = False
        self.current_vx = 0.0
        self.current_wz = 0.0

    def emergency_zero(self, reason: str = REASON_HOLD_STOP) -> VelocityStepResult:
        """Đưa vận tốc xuất ra về 0 ngay lập tức không qua trễ giảm tốc."""
        self.current_vx = 0.0
        self.current_wz = 0.0
        self.last_reason = reason
        return VelocityStepResult(
            vx=0.0,
            wz=0.0,
            reason=reason,
            timed_out=False,
            emergency_zeroed=True,
        )

    def step(
        self,
        now_sec: float,
        dt_override: Optional[float] = None,
    ) -> VelocityStepResult:
        """Thực thi một bước chu kỳ phát setpoint vận tốc (mặc định 20 Hz -> dt = 0.05 s)."""
        now_val = sanitize_finite(now_sec, 0.0)
        if dt_override is not None:
            dt = max(0.0, sanitize_finite(dt_override, 0.0))
        elif self.last_step_time_sec is None:
            dt = 1.0 / max(1.0, sanitize_finite(self.config.stream_rate_hz, 20.0))
        else:
            dt = max(0.0, now_val - self.last_step_time_sec)
        self.last_step_time_sec = now_val

        # 1. Kiểm tra chốt dừng khẩn cấp HOLD
        if self.hold_stop_latched:
            return self.emergency_zero(REASON_HOLD_STOP)

        # 2. Kiểm tra kết nối MAVLink tới Pixhawk 6C
        if self.config.require_fcu_connected and not self.fcu_state.connected:
            return self.emergency_zero(REASON_FCU_DISCONNECTED)

        # 3. Kiểm tra chế độ GUIDED của ArduRover
        if self.config.require_guided_mode and not self.fcu_state.is_guided_mode:
            return self.emergency_zero(REASON_NOT_GUIDED)

        # 4. Chưa từng nhận lệnh /cmd_vel
        if self.last_cmd_time_sec is None:
            self.current_vx = 0.0
            self.current_wz = 0.0
            self.last_reason = REASON_IDLE_NO_CMD
            return VelocityStepResult(
                vx=0.0,
                wz=0.0,
                reason=REASON_IDLE_NO_CMD,
                timed_out=False,
                emergency_zeroed=False,
            )

        # 5. Kiểm tra watchdog quá hạn cmd_timeout_sec (0.5 s) hoặc lùi đồng hồ
        cmd_age = now_val - self.last_cmd_time_sec
        if cmd_age > float(self.config.cmd_timeout_sec) or cmd_age < -1.0e-3:
            self.current_vx = 0.0
            self.current_wz = 0.0
            self.last_reason = REASON_CMD_TIMEOUT
            return VelocityStepResult(
                vx=0.0,
                wz=0.0,
                reason=REASON_CMD_TIMEOUT,
                timed_out=True,
                emergency_zeroed=False,
            )

        # 6. Lệnh hợp lệ: kẹp biên + giới hạn gia tốc slew-rate
        clamped_vx, clamped_wz = self.clamp_velocity(self.target_vx, self.target_wz)
        self.current_vx = slew_limit(self.current_vx, clamped_vx, self.config.ax_max, dt)
        self.current_wz = slew_limit(self.current_wz, clamped_wz, self.config.az_max, dt)
        self.last_reason = REASON_OK
        return VelocityStepResult(
            vx=self.current_vx,
            wz=self.current_wz,
            reason=REASON_OK,
            timed_out=False,
            emergency_zeroed=False,
        )

    def build_status_dict(
        self,
        mavros_msgs_available: bool = MAVROS_MSGS_AVAILABLE,
        odom_rx_count: int = 0,
        imu_rx_count: int = 0,
    ) -> Dict[str, Any]:
        """Đóng gói từ điển trạng thái chẩn đoán cho `/usv/pixhawk/bridge_status`."""
        return {
            "connected": self.fcu_state.connected,
            "armed": self.fcu_state.armed,
            "guided": self.fcu_state.is_guided_mode,
            "mode": self.fcu_state.mode,
            "mavros_msgs_available": bool(mavros_msgs_available),
            "hold_stop": self.hold_stop_latched,
            "active_reason": self.last_reason,
            "cmd_vx": round(self.current_vx, 4),
            "cmd_wz": round(self.current_wz, 4),
            "raw_vx": round(self.raw_vx, 4),
            "raw_wz": round(self.raw_wz, 4),
            "odom_rx_count": int(odom_rx_count),
            "imu_rx_count": int(imu_rx_count),
        }

    def build_status_json(
        self,
        mavros_msgs_available: bool = MAVROS_MSGS_AVAILABLE,
        odom_rx_count: int = 0,
        imu_rx_count: int = 0,
    ) -> str:
        """Chuỗi JSON gọn nhẹ xuất lên `/usv/pixhawk/bridge_status`."""
        return json.dumps(
            self.build_status_dict(
                mavros_msgs_available=mavros_msgs_available,
                odom_rx_count=odom_rx_count,
                imu_rx_count=imu_rx_count,
            ),
            separators=(",", ":"),
        )


class PixhawkMavlinkBridgeNode(Node):  # type: ignore[misc]
    """Node ROS 2 kết nối Nav2 / MissionManager với Pixhawk 6C qua MAVROS."""

    def __init__(self) -> None:
        if not RCLPY_AVAILABLE:
            raise RuntimeError("rclpy không khả dụng trong môi trường Python hiện tại.")
        super().__init__("pixhawk_mavlink_bridge")

        # --- Khai báo tham số ---
        self.declare_parameter("vx_min", -0.35)
        self.declare_parameter("vx_max", 0.80)
        self.declare_parameter("wz_max", 1.00)
        self.declare_parameter("ax_max", 0.80)
        self.declare_parameter("az_max", 1.50)
        self.declare_parameter("cmd_timeout_sec", 0.50)
        self.declare_parameter("stream_rate_hz", 20.0)
        self.declare_parameter("status_rate_hz", 2.0)
        self.declare_parameter("publish_stamped_fallback", False)
        self.declare_parameter("relay_odom", True)
        self.declare_parameter("relay_imu", True)
        self.declare_parameter("override_frame_ids", True)
        self.declare_parameter("odom_frame_id", "odom")
        self.declare_parameter("base_frame_id", "base_link")
        self.declare_parameter("require_fcu_connected", True)
        self.declare_parameter("require_guided_mode", True)
        self.declare_parameter("ensure_body_ned_frame", True)
        self.declare_parameter("auto_guided", False)
        self.declare_parameter("auto_arm", False)
        self.declare_parameter("service_call_timeout_sec", 1.5)

        cfg = BridgeConfig(
            vx_min=float(self.get_parameter("vx_min").value),
            vx_max=float(self.get_parameter("vx_max").value),
            wz_max=float(self.get_parameter("wz_max").value),
            ax_max=float(self.get_parameter("ax_max").value),
            az_max=float(self.get_parameter("az_max").value),
            cmd_timeout_sec=float(self.get_parameter("cmd_timeout_sec").value),
            stream_rate_hz=max(5.0, float(self.get_parameter("stream_rate_hz").value)),
            require_fcu_connected=bool(self.get_parameter("require_fcu_connected").value),
            require_guided_mode=bool(self.get_parameter("require_guided_mode").value),
        )
        self.core = PixhawkBridgeCore(config=cfg)

        self.publish_stamped_fallback = bool(
            self.get_parameter("publish_stamped_fallback").value
        )
        self.relay_odom = bool(self.get_parameter("relay_odom").value)
        self.relay_imu = bool(self.get_parameter("relay_imu").value)
        self.override_frame_ids = bool(self.get_parameter("override_frame_ids").value)
        self.odom_frame_id = str(self.get_parameter("odom_frame_id").value)
        self.base_frame_id = str(self.get_parameter("base_frame_id").value)
        self.ensure_body_ned_frame = bool(self.get_parameter("ensure_body_ned_frame").value)
        self.auto_guided = bool(self.get_parameter("auto_guided").value)
        self.auto_arm = bool(self.get_parameter("auto_arm").value)
        self.service_timeout_sec = max(
            0.2, float(self.get_parameter("service_call_timeout_sec").value)
        )

        self._odom_rx_count: int = 0
        self._imu_rx_count: int = 0
        self._prestream_count: int = 0
        self._body_ned_configured: bool = False
        self._auto_guided_done: bool = False
        self._auto_arm_done: bool = False
        self._last_auto_action_sec: float = 0.0

        self._srv_cb_group = ReentrantCallbackGroup()
        self._client_cb_group = MutuallyExclusiveCallbackGroup()

        # --- Publishers vận tốc sang MAVROS ---
        self.unstamped_pub = self.create_publisher(
            Twist, "/mavros/setpoint_velocity/cmd_vel_unstamped", 10
        )
        self.stamped_pub = self.create_publisher(
            TwistStamped, "/mavros/setpoint_velocity/cmd_vel", 10
        )
        self.status_pub = self.create_publisher(
            String, "/usv/pixhawk/bridge_status", 10
        )

        # --- Subscriber lệnh vận tốc từ Nav2 / MissionManager ---
        self.cmd_vel_sub = self.create_subscription(
            Twist, "/cmd_vel", self._cmd_vel_cb, 10
        )

        # --- Chuyển tiếp Odom & IMU từ MAVROS (SensorDataQoS -> Reliable QoS) ---
        self.odom_pub = None
        self.mavros_odom_sub = None
        if self.relay_odom:
            self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
            self.mavros_odom_sub = self.create_subscription(
                Odometry,
                "/mavros/local_position/odom",
                self._mavros_odom_cb,
                qos_profile_sensor_data,
            )

        self.imu_pub = None
        self.mavros_imu_sub = None
        if self.relay_imu:
            self.imu_pub = self.create_publisher(Imu, "/usv/imu/data", 20)
            self.mavros_imu_sub = self.create_subscription(
                Imu,
                "/mavros/imu/data",
                self._mavros_imu_cb,
                qos_profile_sensor_data,
            )

        # --- MAVROS State & Service Clients (fallback mềm nếu chưa cài mavros_msgs) ---
        self.state_sub = None
        self._set_mode_client = None
        self._arming_client = None
        self._mav_frame_client = None
        if MAVROS_MSGS_AVAILABLE:
            self.state_sub = self.create_subscription(
                MavrosState, "/mavros/state", self._mavros_state_cb, 10
            )
            self._set_mode_client = self.create_client(
                SetMode, "/mavros/set_mode", callback_group=self._client_cb_group
            )
            self._arming_client = self.create_client(
                CommandBool, "/mavros/cmd/arming", callback_group=self._client_cb_group
            )
            self._mav_frame_client = self.create_client(
                SetMavFrame,
                "/mavros/setpoint_velocity/mav_frame",
                callback_group=self._client_cb_group,
            )
        else:
            self.get_logger().warn(
                "Chưa tìm thấy gói mavros_msgs — cầu nối vẫn chạy ở chế độ an toàn. "
                "Hãy chạy scripts/setup_mavlink_pixhawk.sh --install để kết nối Pixhawk 6C."
            )

        # --- Các dịch vụ điều khiển an toàn (std_srvs/srv/Trigger) ---
        self.set_guided_srv = self.create_service(
            Trigger,
            "/usv/pixhawk/set_guided",
            self._handle_set_guided,
            callback_group=self._srv_cb_group,
        )
        self.arm_srv = self.create_service(
            Trigger,
            "/usv/pixhawk/arm",
            self._handle_arm,
            callback_group=self._srv_cb_group,
        )
        self.disarm_srv = self.create_service(
            Trigger,
            "/usv/pixhawk/disarm",
            self._handle_disarm,
            callback_group=self._srv_cb_group,
        )
        self.hold_stop_srv = self.create_service(
            Trigger,
            "/usv/pixhawk/hold_stop",
            self._handle_hold_stop,
            callback_group=self._srv_cb_group,
        )

        # --- Timers ---
        stream_period = 1.0 / cfg.stream_rate_hz
        status_hz = max(0.5, float(self.get_parameter("status_rate_hz").value))
        self.stream_timer = self.create_timer(stream_period, self._stream_tick)
        self.status_timer = self.create_timer(1.0 / status_hz, self._publish_status)

        self.get_logger().info(
            f"PixhawkMavlinkBridge sẵn sàng: vx=[{cfg.vx_min:.2f}, {cfg.vx_max:.2f}] m/s, "
            f"wz=±{cfg.wz_max:.2f} rad/s, timeout={cfg.cmd_timeout_sec:.2f}s, "
            f"rate={cfg.stream_rate_hz:.0f}Hz, relay_odom={self.relay_odom}, "
            f"relay_imu={self.relay_imu}, auto_guided={self.auto_guided}, auto_arm={self.auto_arm}"
        )

    def _now_sec(self) -> float:
        return float(self.get_clock().now().nanoseconds) * 1.0e-9

    def _cmd_vel_cb(self, msg: Twist) -> None:
        self.core.update_cmd_vel(msg.linear.x, msg.angular.z, self._now_sec())

    def _mavros_state_cb(self, msg: Any) -> None:
        was_connected = self.core.fcu_state.connected
        self.core.update_fcu_state(
            connected=bool(msg.connected),
            armed=bool(msg.armed),
            mode=str(msg.mode),
            guided=bool(msg.guided),
            manual_input=bool(getattr(msg, "manual_input", False)),
            system_status=int(getattr(msg, "system_status", 0)),
        )
        if not msg.connected:
            # Khi mất kết nối FCU, cho phép cấu hình lại BODY_NED khi kết nối lại
            self._body_ned_configured = False
            self._prestream_count = 0
        elif not was_connected and msg.connected:
            self.get_logger().info(
                f"Đã kết nối Pixhawk 6C (mode={msg.mode}, armed={msg.armed})."
            )
        if self.core.fcu_state.is_guided_mode:
            self._auto_guided_done = True
        if self.core.fcu_state.armed:
            self._auto_arm_done = True

    def _mavros_odom_cb(self, msg: Odometry) -> None:
        self._odom_rx_count += 1
        if self.odom_pub is None:
            return
        if self.override_frame_ids:
            msg.header.frame_id = self.odom_frame_id
            msg.child_frame_id = self.base_frame_id
        self.odom_pub.publish(msg)

    def _mavros_imu_cb(self, msg: Imu) -> None:
        self._imu_rx_count += 1
        if self.imu_pub is None:
            return
        if self.override_frame_ids:
            msg.header.frame_id = self.base_frame_id
        self.imu_pub.publish(msg)

    def _publish_twist_setpoint(self, vx: float, wz: float) -> None:
        twist = Twist()
        twist.linear.x = float(vx)
        twist.linear.y = 0.0
        twist.linear.z = 0.0
        twist.angular.x = 0.0
        twist.angular.y = 0.0
        twist.angular.z = float(wz)
        self.unstamped_pub.publish(twist)

        if self.publish_stamped_fallback:
            stamped = TwistStamped()
            stamped.header.stamp = self.get_clock().now().to_msg()
            stamped.header.frame_id = self.base_frame_id
            stamped.twist = twist
            self.stamped_pub.publish(stamped)

    def _stream_tick(self) -> None:
        now_sec = self._now_sec()
        step_res = self.core.step(now_sec)
        self._publish_twist_setpoint(step_res.vx, step_res.wz)

        if not MAVROS_MSGS_AVAILABLE or not self.core.fcu_state.connected:
            return

        self._prestream_count += 1

        # Đảm bảo MAVROS setpoint_velocity sử dụng hệ quy chiếu thân tàu BODY_NED
        if (
            self.ensure_body_ned_frame
            and not self._body_ned_configured
            and self._mav_frame_client is not None
            and self._mav_frame_client.service_is_ready()
        ):
            req = SetMavFrame.Request()
            req.mav_frame = MAV_FRAME_BODY_NED
            self._mav_frame_client.call_async(req)
            self._body_ned_configured = True

        # Tùy chọn tự chuyển GUIDED / ARM đúng 1 lần sau khi đã pre-stream >= 1 giây (20 gói)
        # Không bao giờ tự ghi đè lại nếu người lái chủ động gạt tay cầm RC thoát GUIDED!
        min_prestream = int(max(10.0, self.core.config.stream_rate_hz))
        if self._prestream_count < min_prestream or self.core.hold_stop_latched:
            return

        if (
            self.auto_guided
            and not self._auto_guided_done
            and not self.core.fcu_state.is_guided_mode
            and (now_sec - self._last_auto_action_sec) >= 3.0
        ):
            self._last_auto_action_sec = now_sec
            if self._set_mode_client is not None and self._set_mode_client.service_is_ready():
                req = SetMode.Request()
                req.base_mode = 0
                req.custom_mode = "GUIDED"
                self._set_mode_client.call_async(req)
                self.get_logger().info("auto_guided: Đang yêu cầu chuyển Pixhawk sang GUIDED...")

        elif (
            self.auto_arm
            and not self._auto_arm_done
            and self.core.fcu_state.is_guided_mode
            and not self.core.fcu_state.armed
            and (now_sec - self._last_auto_action_sec) >= 3.0
        ):
            self._last_auto_action_sec = now_sec
            if self._arming_client is not None and self._arming_client.service_is_ready():
                req = CommandBool.Request()
                req.value = True
                self._arming_client.call_async(req)
                self.get_logger().info("auto_arm: Đang yêu cầu ARM Pixhawk 6C...")

    def _publish_status(self) -> None:
        msg = String()
        msg.data = self.core.build_status_json(
            mavros_msgs_available=MAVROS_MSGS_AVAILABLE,
            odom_rx_count=self._odom_rx_count,
            imu_rx_count=self._imu_rx_count,
        )
        self.status_pub.publish(msg)

    def _call_mavros_service(
        self,
        client: Any,
        request: Any,
        service_name: str,
    ) -> Tuple[bool, Any, str]:
        if not MAVROS_MSGS_AVAILABLE or client is None:
            return (
                False,
                None,
                f"mavros_msgs chưa được cài đặt; không thể gọi {service_name}.",
            )
        if not client.wait_for_service(timeout_sec=min(0.8, self.service_timeout_sec)):
            return (False, None, f"Dịch vụ {service_name} chưa sẵn sàng.")

        done_event = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _fut: done_event.set())
        if not done_event.wait(timeout=self.service_timeout_sec):
            return (
                False,
                None,
                f"Quá thời gian chờ phản hồi từ {service_name} ({self.service_timeout_sec:.1f}s).",
            )
        exc = future.exception()
        if exc is not None:
            return (False, None, f"Lỗi khi gọi {service_name}: {exc}")
        return (True, future.result(), "")

    def _handle_set_guided(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        self.core.clear_hold_stop()
        self._publish_twist_setpoint(0.0, 0.0)
        if not MAVROS_MSGS_AVAILABLE:
            response.success = False
            response.message = "mavros_msgs chưa được cài đặt."
            return response

        req = SetMode.Request()
        req.base_mode = 0
        req.custom_mode = "GUIDED"
        ok, res, err = self._call_mavros_service(
            self._set_mode_client, req, "/mavros/set_mode"
        )
        if not ok:
            response.success = False
            response.message = err
            return response
        sent = bool(getattr(res, "mode_sent", False))
        response.success = sent
        response.message = (
            "Đã gửi lệnh chuyển ArduRover sang GUIDED."
            if sent
            else "Pixhawk từ chối lệnh chuyển GUIDED."
        )
        return response

    def _handle_arm(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        if self.core.hold_stop_latched:
            response.success = False
            response.message = (
                "Đang chốt HOLD_STOP; hãy gọi /usv/pixhawk/set_guided trước khi ARM."
            )
            return response
        if not MAVROS_MSGS_AVAILABLE:
            response.success = False
            response.message = "mavros_msgs chưa được cài đặt."
            return response

        req = CommandBool.Request()
        req.value = True
        ok, res, err = self._call_mavros_service(
            self._arming_client, req, "/mavros/cmd/arming"
        )
        if not ok:
            response.success = False
            response.message = err
            return response
        armed_ok = bool(getattr(res, "success", False))
        result_code = int(getattr(res, "result", 0))
        response.success = armed_ok
        response.message = (
            "Đã ARM Pixhawk 6C thành công."
            if armed_ok
            else f"ARM thất bại (MAV_RESULT={result_code}) — kiểm tra PreArm trên QGC."
        )
        return response

    def _handle_disarm(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        self.core.emergency_zero(REASON_HOLD_STOP)
        self._publish_twist_setpoint(0.0, 0.0)
        if not MAVROS_MSGS_AVAILABLE:
            response.success = False
            response.message = "Đã đưa vận tốc về 0, nhưng mavros_msgs chưa được cài đặt."
            return response

        req = CommandBool.Request()
        req.value = False
        ok, res, err = self._call_mavros_service(
            self._arming_client, req, "/mavros/cmd/arming"
        )
        if not ok:
            response.success = False
            response.message = f"Đã đưa vận tốc về 0; {err}"
            return response
        disarmed_ok = bool(getattr(res, "success", False))
        response.success = disarmed_ok
        response.message = (
            "Đã DISARM Pixhawk 6C và khóa vận tốc về 0."
            if disarmed_ok
            else "Đã khóa vận tốc về 0 nhưng Pixhawk từ chối DISARM."
        )
        return response

    def _handle_hold_stop(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        self.core.trigger_hold_stop()
        self._publish_twist_setpoint(0.0, 0.0)
        if not MAVROS_MSGS_AVAILABLE:
            response.success = True
            response.message = (
                "Đã chốt HOLD_STOP nội bộ và đưa vận tốc về 0 (chưa cài mavros_msgs)."
            )
            return response

        req = SetMode.Request()
        req.base_mode = 0
        req.custom_mode = "HOLD"
        ok, res, err = self._call_mavros_service(
            self._set_mode_client, req, "/mavros/set_mode"
        )
        if not ok:
            response.success = False
            response.message = f"Đã chốt vận tốc = 0; {err}"
            return response
        sent = bool(getattr(res, "mode_sent", False))
        response.success = sent
        response.message = (
            "Đã chuyển Pixhawk 6C sang HOLD và khóa vận tốc về 0."
            if sent
            else "Đã khóa vận tốc về 0 nhưng chưa gửi được mode HOLD tới Pixhawk."
        )
        return response


def main(args: Optional[list[str]] = None) -> None:
    """Điểm vào thực thi ROS 2 cho `pixhawk_mavlink_bridge`."""
    if not RCLPY_AVAILABLE:
        raise RuntimeError("Cần môi trường ROS 2 Jazzy (rclpy) để chạy node này.")
    rclpy.init(args=args)
    node = PixhawkMavlinkBridgeNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node._publish_twist_setpoint(0.0, 0.0)
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
