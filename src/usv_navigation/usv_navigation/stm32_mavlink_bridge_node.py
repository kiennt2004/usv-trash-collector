#!/usr/bin/env python3
"""
Cầu nối MAVLink 2 nhẹ giữa Raspberry Pi 5 (ROS 2 Jazzy) và STM32F407G-DISC1 (Rev C4).

Đồng bộ 100% với firmware `usv_core.c` + `gy85.c` (chuẩn MAVLink FRD/NED @ 921600 bps):
  - Ép `MAVLINK20=1` trước khi nạp `pymavlink`.
  - Nhận `/cmd_vel` (`Twist` unstamped, chuẩn FLU: `+X` tiến, `+Yaw` rẽ trái) ->
    chuyển sang FRD (`mc.r = -norm_w * 1000`), gửi `MANUAL_CONTROL` ở `20 Hz`
    (kèm `auto_on_start = False`, `/usv/auto_mode` + `/usv/set_arm` bật/tắt `ARM`,
    `/usv/person_alert` & `/usv/env_state.person_alert` ép `buttons=0, x=0, r=0` và chốt khóa).
  - Nhận `/camera/pan_cmd_deg` (`Float32` độ) từ `camera_pan_bridge_node` ->
    kẹp `[-85°..+85°]` (Arducam B0283 / GH-S37D), nội suy `90°/s`,
    map theo `(pan_sign * pan_deg / 90.0) * 1000` ra `[-944..+944]`,
    và là nguồn duy nhất phát `/usv/camera_mount_state` + TF động `base_link -> camera_link`.
  - Nhận `ATTITUDE` (`20 Hz`, `USV_TLM_ATTITUDE_MS=50`, hệ FRD/NED) từ STM32 -> chuyển chuẩn REP-103 ENU/FLU:
    `roll_enu = roll`, `pitch_enu = -pitch`, `yaw_enu = wrap_pi(pi/2 - yaw)`,
    `wy = -pitchspeed`, `wz = -yawspeed`, `linear_acceleration_covariance[0] = -1.0`.
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
import os
import time
from typing import Any, Dict, Optional, Sequence, Tuple

os.environ.setdefault("MAVLINK20", "1")

try:
    from pymavlink import mavutil  # type: ignore[import-not-found]

    PYMAVLINK_AVAILABLE = True
except ImportError:  # pragma: no cover
    mavutil = None  # type: ignore[assignment]
    PYMAVLINK_AVAILABLE = False

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from geometry_msgs.msg import TransformStamped, Twist, TwistWithCovarianceStamped
    from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus
    from std_msgs.msg import Bool, Float32, String, UInt8
    from std_srvs.srv import SetBool
    from tf2_ros import TransformBroadcaster
    from usv_interfaces.msg import EnvironmentState, MountPoseState

    RCLPY_AVAILABLE = True
except ImportError:  # pragma: no cover
    rclpy = None  # type: ignore[assignment]
    Node = object  # type: ignore[assignment,misc]
    TransformStamped = None  # type: ignore[assignment]
    Twist = None  # type: ignore[assignment]
    TwistWithCovarianceStamped = None  # type: ignore[assignment]
    Imu = None  # type: ignore[assignment]
    NavSatFix = None  # type: ignore[assignment]
    NavSatStatus = None  # type: ignore[assignment]
    Bool = None  # type: ignore[assignment]
    Float32 = None  # type: ignore[assignment]
    String = None  # type: ignore[assignment]
    UInt8 = None  # type: ignore[assignment]
    TransformBroadcaster = None  # type: ignore[assignment]
    SetBool = None  # type: ignore[assignment]
    EnvironmentState = None  # type: ignore[assignment]
    MountPoseState = None  # type: ignore[assignment]
    RCLPY_AVAILABLE = False


def sanitize_finite(value: float, fallback: float = 0.0) -> float:
    val = float(value)
    return val if math.isfinite(val) else float(fallback)


def clamp(value: float, lo: float, hi: float) -> float:
    val = sanitize_finite(value, 0.0)
    if val < lo:
        return lo
    if val > hi:
        return hi
    return val


def wrap_pi(angle: float) -> float:
    a = sanitize_finite(angle, 0.0)
    return math.atan2(math.sin(a), math.cos(a))


def rpy_to_quaternion(roll: float, pitch: float, yaw: float) -> Tuple[float, float, float, float]:
    """Chuyển góc Euler (roll, pitch, yaw) chuẩn FLU (rad) sang quaternion `(qx, qy, qz, qw)`."""
    r = sanitize_finite(roll, 0.0)
    p = sanitize_finite(pitch, 0.0)
    y = sanitize_finite(yaw, 0.0)
    cr, sr = math.cos(0.5 * r), math.sin(0.5 * r)
    cp, sp = math.cos(0.5 * p), math.sin(0.5 * p)
    cy, sy = math.cos(0.5 * y), math.sin(0.5 * y)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


@dataclass
class Stm32BridgeConfig:
    """Tham số cầu nối STM32F407G-DISC1 Rev C4 cho thuyền `0.55 x 0.32 m`."""

    port: str = "/dev/ttyAMA0"
    baud: int = 921600
    vx_min: float = -0.25
    vx_max: float = 1.50
    wz_max: float = 1.00
    max_pan_deg: float = 85.0
    servo_full_scale_deg: float = 90.0
    servo_slew_deg_per_s: float = 90.0
    pan_sign: float = 1.0
    cam_x_mount_m: float = 0.14
    cam_z_mount_m: float = 0.27
    cmd_timeout_sec: float = 0.25
    tx_rate_hz: float = 20.0
    rx_rate_hz: float = 100.0
    imu_is_ned: bool = True
    auto_on_start: bool = False
    publish_vel_est: bool = True
    force_dry_run: bool = False


@dataclass(frozen=True)
class ManualControlPacket:
    """Gói lệnh `MANUAL_CONTROL` chuẩn hóa gửi xuống STM32 (hệ FRD)."""

    x: int        # [-1000 .. +1000] tiến/lùi (+X)
    y: int        # [-944 .. +944] góc cổ servo pan (±85° trên thang ±90° Arducam B0283)
    z: int        # 500 trung tính
    r: int        # [-1000 .. +1000] quay PHẢI (+Yaw CW trong FRD)
    buttons: int  # bit 0 = 1: arm BTS_EN (PE7)
    timed_out: bool
    emergency_stop: bool
    vx_clamped: float
    wz_clamped: float
    pan_rad_est: float
    is_pan_moving: bool


@dataclass(frozen=True)
class ImuSample:
    """Mẫu IMU chuẩn REP-103 ENU/FLU giải mã từ gói `ATTITUDE` của STM32."""

    qx: float
    qy: float
    qz: float
    qw: float
    roll_rad: float
    pitch_rad: float
    yaw_rad: float
    wx: float
    wy: float
    wz: float


class Stm32BridgeCore:
    """Lõi chuyển đổi lệnh vận tốc, nội suy servo, lọc an toàn và giải mã IMU Python thuần."""

    def __init__(self, config: Optional[Stm32BridgeConfig] = None) -> None:
        self.config: Stm32BridgeConfig = config if config is not None else Stm32BridgeConfig()
        self.vx_cmd: float = 0.0
        self.wz_cmd: float = 0.0
        self.pan_deg_target: float = 0.0
        self.pan_deg_est: float = 0.0
        self._last_pan_step_sec: Optional[float] = None
        self.last_cmd_sec: Optional[float] = None
        self.emergency_stop: bool = False
        self.person_alert: bool = False
        self.armed_req: bool = bool(self.config.auto_on_start)
        self.last_roll_rad: float = 0.0
        self.last_pitch_rad: float = 0.0
        self.last_attitude_sec: Optional[float] = None
        self.rx_attitude_count: int = 0
        self.tx_manual_count: int = 0

    def update_cmd_vel(self, vx: float, wz: float, now_sec: float) -> Tuple[float, float]:
        if not (math.isfinite(float(vx)) and math.isfinite(float(wz))):
            self.vx_cmd = 0.0
            self.wz_cmd = 0.0
            return (0.0, 0.0)
        self.vx_cmd = clamp(vx, self.config.vx_min, self.config.vx_max)
        self.wz_cmd = clamp(wz, -self.config.wz_max, self.config.wz_max)
        self.last_cmd_sec = sanitize_finite(now_sec, 0.0)
        return (self.vx_cmd, self.wz_cmd)

    def update_pan_cmd(self, pan_angle_rad: float) -> float:
        lim_deg = abs(float(self.config.max_pan_deg))
        deg = clamp(math.degrees(sanitize_finite(pan_angle_rad, 0.0)), -lim_deg, lim_deg)
        self.pan_deg_target = deg
        return math.radians(deg)

    def update_pan_cmd_deg(self, pan_angle_deg: float) -> float:
        lim_deg = abs(float(self.config.max_pan_deg))
        deg = clamp(sanitize_finite(pan_angle_deg, 0.0), -lim_deg, lim_deg)
        self.pan_deg_target = deg
        return math.radians(deg)

    def set_arm(self, active: bool) -> bool:
        """Bật/tắt ARM; từ chối mở khóa nếu đang kích E-Stop hoặc person_alert."""
        want = bool(active)
        if want and (self.emergency_stop or self.person_alert):
            self.armed_req = False
            return False
        self.armed_req = want
        if not want:
            self.vx_cmd = 0.0
            self.wz_cmd = 0.0
        return self.armed_req

    def set_emergency_stop(self, active: bool) -> None:
        self.emergency_stop = bool(active)
        if self.emergency_stop:
            self.armed_req = False
            self.vx_cmd = 0.0
            self.wz_cmd = 0.0

    def set_person_alert(self, active: bool) -> None:
        self.person_alert = bool(active)
        if self.person_alert:
            # Chốt khóa (latched): nhả person_alert vẫn giữ DISARM cho tới khi bật ARM lại
            self.armed_req = False
            self.vx_cmd = 0.0
            self.wz_cmd = 0.0

    def _step_pan_est(self, t_now: float) -> float:
        if self._last_pan_step_sec is None:
            dt = 1.0 / max(1.0, float(self.config.tx_rate_hz))
        else:
            dt = clamp(t_now - self._last_pan_step_sec, 0.0, 0.25)
        self._last_pan_step_sec = t_now
        max_step = abs(float(self.config.servo_slew_deg_per_s)) * dt
        diff = self.pan_deg_target - self.pan_deg_est
        if diff > max_step:
            self.pan_deg_est += max_step
        elif diff < -max_step:
            self.pan_deg_est -= max_step
        else:
            self.pan_deg_est = self.pan_deg_target
        return self.pan_deg_est

    def build_manual_control(self, now_sec: float) -> ManualControlPacket:
        t_now = sanitize_finite(now_sec, 0.0)
        timed_out = (
            self.last_cmd_sec is None
            or (t_now - self.last_cmd_sec) > float(self.config.cmd_timeout_sec)
        )
        estop = self.emergency_stop or self.person_alert
        if estop or timed_out:
            vx_eff = 0.0
            wz_eff = 0.0
        else:
            vx_eff = self.vx_cmd
            wz_eff = self.wz_cmd

        # Dùng chung 1 mẫu số đối xứng cho tiến và lùi để tránh nhảy ga ~3x khi lùi chậm
        v_scale = max(0.05, abs(float(self.config.vx_max)), abs(float(self.config.vx_min)))
        norm_x = clamp(vx_eff / v_scale, -1.0, 1.0)

        w_scale = max(0.05, abs(float(self.config.wz_max)))
        # ROS 2 FLU (+angular.z = quay trái CCW) -> MAVLink FRD (mc.r < 0)
        norm_r = -clamp(wz_eff / w_scale, -1.0, 1.0)

        pan_est_deg = self._step_pan_est(t_now)
        lim_deg = abs(float(self.config.max_pan_deg))
        full_deg = max(1.0, abs(float(self.config.servo_full_scale_deg)))
        sign = 1.0 if float(self.config.pan_sign) >= 0.0 else -1.0
        # Gửi đích pan_deg_target (STM32 giới hạn slew 20 us / 20 ms = 90 deg/s bảo vệ cáp FFC)
        y_val = int(round(sign * (clamp(self.pan_deg_target, -lim_deg, lim_deg) / full_deg) * 1000.0))

        buttons = 1 if (self.armed_req and not estop) else 0
        is_pan_moving = abs(self.pan_deg_target - pan_est_deg) > 0.5
        self.tx_manual_count += 1
        return ManualControlPacket(
            x=int(round(norm_x * 1000.0)),
            y=y_val,
            z=500,
            r=int(round(norm_r * 1000.0)),
            buttons=buttons,
            timed_out=timed_out,
            emergency_stop=estop,
            vx_clamped=vx_eff,
            wz_clamped=wz_eff,
            pan_rad_est=math.radians(pan_est_deg),
            is_pan_moving=is_pan_moving,
        )

    def decode_attitude(
        self,
        roll: float,
        pitch: float,
        yaw: float,
        rollspeed: float,
        pitchspeed: float,
        yawspeed: float,
        now_sec: float,
    ) -> ImuSample:
        """Giải mã `ATTITUDE` từ STM32; đổi `NED -> ENU` chuẩn REP-103 khi `imu_is_ned=True`."""
        r = sanitize_finite(roll, 0.0)
        p = sanitize_finite(pitch, 0.0)
        y = sanitize_finite(yaw, 0.0)
        wx = sanitize_finite(rollspeed, 0.0)
        wy = sanitize_finite(pitchspeed, 0.0)
        wz = sanitize_finite(yawspeed, 0.0)

        if self.config.imu_is_ned:
            p = -p
            y = wrap_pi(0.5 * math.pi - y)
            wy = -wy
            wz = -wz

        qx, qy, qz, qw = rpy_to_quaternion(r, p, y)
        self.last_roll_rad = r
        self.last_pitch_rad = p
        self.last_attitude_sec = sanitize_finite(now_sec, 0.0)
        self.rx_attitude_count += 1
        return ImuSample(
            qx=qx, qy=qy, qz=qz, qw=qw,
            roll_rad=r, pitch_rad=p, yaw_rad=y,
            wx=wx, wy=wy, wz=wz,
        )

    def build_status_dict(self, now_sec: float, dry_run: bool) -> Dict[str, Any]:
        t_now = sanitize_finite(now_sec, 0.0)
        imu_age = None if self.last_attitude_sec is None else round(t_now - self.last_attitude_sec, 3)
        return {
            "dry_run": bool(dry_run),
            "port": self.config.port,
            "baud": int(self.config.baud),
            "emergency_stop": self.emergency_stop or self.person_alert,
            "armed_req": self.armed_req,
            "tx_manual_count": self.tx_manual_count,
            "rx_attitude_count": self.rx_attitude_count,
            "imu_age_sec": imu_age,
        }


class Stm32MavlinkBridgeNode(Node):  # type: ignore[misc]
    """Node ROS 2 giao tiếp trực tiếp với STM32F407G-DISC1 (Rev C4) qua MAVLink 2."""

    def __init__(self) -> None:
        if not RCLPY_AVAILABLE:
            raise RuntimeError("rclpy is required to run Stm32MavlinkBridgeNode")
        super().__init__("stm32_mavlink_bridge")

        self.declare_parameter("port", "/dev/ttyAMA0")
        self.declare_parameter("baud", 921600)
        self.declare_parameter("vx_min", -0.25)
        self.declare_parameter("vx_max", 1.50)
        self.declare_parameter("wz_max", 1.00)
        self.declare_parameter("max_pan_deg", 85.0)
        self.declare_parameter("servo_full_scale_deg", 90.0)
        self.declare_parameter("servo_slew_deg_per_s", 90.0)
        self.declare_parameter("pan_sign", 1.0)
        self.declare_parameter("cam_x_mount_m", 0.14)
        self.declare_parameter("cam_z_mount_m", 0.27)
        self.declare_parameter("cmd_timeout_sec", 0.25)
        self.declare_parameter("tx_rate_hz", 20.0)
        self.declare_parameter("rx_rate_hz", 100.0)
        self.declare_parameter("imu_is_ned", True)
        self.declare_parameter("auto_on_start", False)
        self.declare_parameter("publish_vel_est", True)
        self.declare_parameter("force_dry_run", False)

        cfg = Stm32BridgeConfig(
            port=str(self.get_parameter("port").value),
            baud=int(self.get_parameter("baud").value),
            vx_min=float(self.get_parameter("vx_min").value),
            vx_max=float(self.get_parameter("vx_max").value),
            wz_max=float(self.get_parameter("wz_max").value),
            max_pan_deg=float(self.get_parameter("max_pan_deg").value),
            servo_full_scale_deg=float(self.get_parameter("servo_full_scale_deg").value),
            servo_slew_deg_per_s=float(self.get_parameter("servo_slew_deg_per_s").value),
            pan_sign=float(self.get_parameter("pan_sign").value),
            cam_x_mount_m=float(self.get_parameter("cam_x_mount_m").value),
            cam_z_mount_m=float(self.get_parameter("cam_z_mount_m").value),
            cmd_timeout_sec=float(self.get_parameter("cmd_timeout_sec").value),
            tx_rate_hz=float(self.get_parameter("tx_rate_hz").value),
            rx_rate_hz=float(self.get_parameter("rx_rate_hz").value),
            imu_is_ned=bool(self.get_parameter("imu_is_ned").value),
            auto_on_start=bool(self.get_parameter("auto_on_start").value),
            publish_vel_est=bool(self.get_parameter("publish_vel_est").value),
            force_dry_run=bool(self.get_parameter("force_dry_run").value),
        )
        self.core = Stm32BridgeCore(cfg)
        self.master: Any = None
        self.dry_run: bool = True

        if not cfg.force_dry_run and PYMAVLINK_AVAILABLE and os.path.exists(cfg.port):
            try:
                self.master = mavutil.mavlink_connection(
                    cfg.port,
                    baud=cfg.baud,
                    source_system=1,
                    source_component=191,
                    dialect="common",
                )
                self.dry_run = False
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warn(f"Không mở được {cfg.port}: {exc} -> chạy DRY-RUN.")
                self.master = None
                self.dry_run = True

        self.declare_parameter("publish_mount_state", True)
        self.publish_mount_state = bool(self.get_parameter("publish_mount_state").value)
        self.imu_pub = self.create_publisher(Imu, "/usv/imu/data", 20)
        self.gps_fix_pub = self.create_publisher(NavSatFix, "/gps/fix", 10)
        self.gps_status_pub = self.create_publisher(String, "/gps/status", 10)
        self.mount_pub = (
            self.create_publisher(MountPoseState, "/usv/camera_mount_state", 20)
            if self.publish_mount_state
            else None
        )
        self.vel_est_pub = self.create_publisher(
            TwistWithCovarianceStamped, "/usv/stm32/vel_est", 20
        )
        self.status_pub = self.create_publisher(String, "/usv/stm32/bridge_status", 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        auto_mode_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(Twist, "/cmd_vel", self._cmd_vel_cb, 10)
        self.create_subscription(Float32, "/camera/pan_cmd_deg", self._pan_cmd_deg_cb, 10)
        self.create_subscription(Bool, "/usv/auto_mode", self._auto_mode_cb, auto_mode_qos)
        self.create_subscription(Bool, "/usv/emergency_stop", self._estop_cb, 10)
        self.create_subscription(Bool, "/usv/person_alert", self._person_alert_cb, 10)
        self.create_subscription(EnvironmentState, "/usv/env_state", self._env_state_cb, 10)
        self.create_subscription(Bool, "/usv/relay_k1_enable", self._relay_k1_enable_cb, auto_mode_qos)
        self.create_subscription(UInt8, "/usv/relay_k1_mask", self._relay_k1_mask_cb, auto_mode_qos)
        self.create_service(SetBool, "/usv/set_arm", self._set_arm_srv)
        self.create_service(SetBool, "/usv/set_relay_k1", self._set_relay_k1_srv)

        self.create_timer(1.0 / max(1.0, cfg.tx_rate_hz), self._tx_loop)
        self.create_timer(1.0 / max(10.0, cfg.rx_rate_hz), self._rx_loop)
        self.create_timer(1.0, self._heartbeat_loop)

        mode_str = "DRY-RUN" if self.dry_run else f"UART {cfg.port} @ {cfg.baud} bps"
        self.get_logger().info(
            f"Stm32MavlinkBridge Rev C4 [{mode_str}] (MAVLink 2, "
            f"vx=[{cfg.vx_min:.2f}, {cfg.vx_max:.2f}], wz=±{cfg.wz_max:.2f}, "
            f"auto_on_start={cfg.auto_on_start})"
        )

    def _cmd_vel_cb(self, msg: Twist) -> None:
        self.core.update_cmd_vel(msg.linear.x, msg.angular.z, time.monotonic())

    def _pan_cmd_cb(self, msg: Float32) -> None:
        self.core.update_pan_cmd(msg.data)

    def _pan_cmd_deg_cb(self, msg: Float32) -> None:
        self.core.update_pan_cmd_deg(msg.data)

    def _auto_mode_cb(self, msg: Bool) -> None:
        ok = self.core.set_arm(bool(msg.data))
        if not ok and self.master is not None:
            try:
                self.master.mav.manual_control_send(1, 0, 0, 500, 0, 0)
            except Exception:  # noqa: BLE001
                pass

    def _send_relay_cmd(self, channel: int, on: bool) -> bool:
        """Gửi MAV_CMD_DO_SET_RELAY xuống STM32 (channel=0: cả 4 chân IN1..IN4; 1..4: từng chân)."""
        if self.master is None:
            return False
        try:
            self.master.mav.command_long_send(
                1,
                1,
                mavutil.mavlink.MAV_CMD_DO_SET_RELAY,
                0,
                float(channel),
                1.0 if on else 0.0,
                0.0, 0.0, 0.0, 0.0, 0.0,
            )
            return True
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f"Lỗi gửi MAV_CMD_DO_SET_RELAY(ch={channel}, on={on}): {exc}")
            return False

    def _relay_k1_enable_cb(self, msg: Bool) -> None:
        self._send_relay_cmd(0, bool(msg.data))

    def _relay_k1_mask_cb(self, msg: UInt8) -> None:
        mask = int(msg.data) & 0x0F
        for ch in range(1, 5):
            on = bool(mask & (1 << (ch - 1)))
            self._send_relay_cmd(ch, on)

    def _set_relay_k1_srv(self, req: Any, res: Any) -> Any:
        want = bool(req.data)
        sent = self._send_relay_cmd(0, want)
        res.success = bool(sent or self.dry_run)
        res.message = (
            f"K1 IN1..IN4 -> {'ON (NO/BTS)' if want else 'OFF (NC/RC)'}"
            + (" [DRY-RUN]" if self.dry_run else "")
        )
        return res

    def _set_arm_srv(self, req: Any, res: Any) -> Any:
        ok = self.core.set_arm(bool(req.data))
        if not ok and self.master is not None:
            try:
                self.master.mav.manual_control_send(1, 0, 0, 500, 0, 0)
            except Exception:  # noqa: BLE001
                pass
        res.success = bool(req.data == ok)
        res.message = "ARMED" if ok else "DISARMED (or blocked by E-Stop/person_alert)"
        return res

    def _estop_cb(self, msg: Bool) -> None:
        self.core.set_emergency_stop(bool(msg.data))

    def _env_state_cb(self, msg: Any) -> None:
        if bool(getattr(msg, "person_alert", False)):
            self._trigger_person_alert(True)

    def _trigger_person_alert(self, alert: bool) -> None:
        self.core.set_person_alert(alert)
        if alert and self.master is not None:
            try:
                self.master.mav.manual_control_send(1, 0, 0, 500, 0, 0)
            except Exception:  # noqa: BLE001
                pass

    def _person_alert_cb(self, msg: Bool) -> None:
        self._trigger_person_alert(bool(msg.data))

    def _tx_loop(self) -> None:
        pkt = self.core.build_manual_control(time.monotonic())
        if self.master is not None:
            try:
                self.master.mav.manual_control_send(
                    1, pkt.x, pkt.y, pkt.z, pkt.r, pkt.buttons
                )
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warn(f"Lỗi gửi MANUAL_CONTROL: {exc}")

        now_msg = self.get_clock().now().to_msg()
        if self.publish_mount_state and self.mount_pub is not None:
            # Phát nguồn chân lý /usv/camera_mount_state + TF base_link -> camera_link (khi không dùng PCA9685 HAT)
            mount_msg = MountPoseState()
            mount_msg.header.stamp = now_msg
            mount_msg.header.frame_id = "camera_link"
            mount_msg.roll_rad = float(self.core.last_roll_rad)
            mount_msg.pitch_rad = float(self.core.last_pitch_rad)
            mount_msg.pan_angle_rad = float(pkt.pan_rad_est)
            mount_msg.is_pan_moving = bool(pkt.is_pan_moving)
            self.mount_pub.publish(mount_msg)

            tf_msg = TransformStamped()
            tf_msg.header.stamp = now_msg
            tf_msg.header.frame_id = "base_link"
            tf_msg.child_frame_id = "camera_link"
            tf_msg.transform.translation.x = float(self.core.config.cam_x_mount_m)
            tf_msg.transform.translation.y = 0.0
            tf_msg.transform.translation.z = float(self.core.config.cam_z_mount_m)
            qx, qy, qz, qw = rpy_to_quaternion(0.0, 0.0, pkt.pan_rad_est)
            tf_msg.transform.rotation.x = qx
            tf_msg.transform.rotation.y = qy
            tf_msg.transform.rotation.z = qz
            tf_msg.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(tf_msg)

        if self.core.config.publish_vel_est:
            vel_msg = TwistWithCovarianceStamped()
            vel_msg.header.stamp = now_msg
            vel_msg.header.frame_id = "base_link"
            vel_msg.twist.twist.linear.x = float(pkt.vx_clamped)
            vel_msg.twist.twist.angular.z = float(pkt.wz_clamped)
            cov = [0.0] * 36
            cov[0] = 0.08
            cov[7] = 0.05
            cov[35] = 0.06
            vel_msg.twist.covariance = cov
            self.vel_est_pub.publish(vel_msg)

    def _rx_loop(self) -> None:
        if self.master is None:
            return
        now_m = time.monotonic()
        while True:
            try:
                msg = self.master.recv_match(type=["ATTITUDE", "GPS_RAW_INT"], blocking=False)
            except Exception:  # noqa: BLE001
                break
            if msg is None:
                break
            mtype = msg.get_type()
            if mtype == "GPS_RAW_INT":
                self._handle_gps_raw_int(msg)
                continue
            sample = self.core.decode_attitude(
                msg.roll, msg.pitch, msg.yaw,
                msg.rollspeed, msg.pitchspeed, msg.yawspeed,
                now_m,
            )
            imu = Imu()
            imu.header.stamp = self.get_clock().now().to_msg()
            imu.header.frame_id = "base_link"
            imu.orientation.x = sample.qx
            imu.orientation.y = sample.qy
            imu.orientation.z = sample.qz
            imu.orientation.w = sample.qw
            imu.orientation_covariance = [
                0.02, 0.0, 0.0,
                0.0, 0.02, 0.0,
                0.0, 0.0, 0.04,
            ]
            imu.angular_velocity.x = sample.wx
            imu.angular_velocity.y = sample.wy
            imu.angular_velocity.z = sample.wz
            imu.angular_velocity_covariance = [
                0.01, 0.0, 0.0,
                0.0, 0.01, 0.0,
                0.0, 0.0, 0.02,
            ]
            imu.linear_acceleration_covariance[0] = -1.0
            self.imu_pub.publish(imu)

    def _handle_gps_raw_int(self, msg: Any) -> None:
        """Giải mã `GPS_RAW_INT` từ STM32 (USART3) -> xuất `/gps/fix` và `/gps/status`."""
        fix_type = int(getattr(msg, "fix_type", 0))
        lat = float(getattr(msg, "lat", 0)) * 1e-7
        lon = float(getattr(msg, "lon", 0)) * 1e-7
        alt_m = float(getattr(msg, "alt", 0)) * 1e-3
        eph_raw = int(getattr(msg, "eph", 65535))
        vel_raw = int(getattr(msg, "vel", 65535))
        cog_raw = int(getattr(msg, "cog", 65535))
        sats = int(getattr(msg, "satellites_visible", 0))

        hdop = (eph_raw / 100.0) if (0 < eph_raw < 65500) else 99.9
        speed_mps = (vel_raw / 100.0) if (0 <= vel_raw < 65500) else 0.0
        course_deg = (cog_raw / 100.0) if (0 <= cog_raw <= 36000) else 0.0
        fix_ok = (fix_type >= 2) and math.isfinite(lat) and math.isfinite(lon)

        fix_msg = NavSatFix()
        fix_msg.header.stamp = self.get_clock().now().to_msg()
        fix_msg.header.frame_id = "gps_link"
        fix_msg.status.service = NavSatStatus.SERVICE_GPS
        if fix_ok:
            fix_msg.status.status = NavSatStatus.STATUS_FIX
            fix_msg.latitude = lat
            fix_msg.longitude = lon
            fix_msg.altitude = alt_m
            var_xy = max(0.5, (hdop * 2.5) ** 2)
            fix_msg.position_covariance = [
                var_xy, 0.0, 0.0,
                0.0, var_xy, 0.0,
                0.0, 0.0, var_xy * 4.0,
            ]
            fix_msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        else:
            fix_msg.status.status = NavSatStatus.STATUS_NO_FIX
            fix_msg.latitude = 0.0
            fix_msg.longitude = 0.0
            fix_msg.altitude = 0.0
            fix_msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN
        self.gps_fix_pub.publish(fix_msg)

        fix_label = (
            "DGPS_FIX" if fix_type >= 4
            else ("3D_FIX" if fix_type == 3 else ("2D_FIX" if fix_type == 2 else "NO_FIX"))
        )
        status_dict = {
            "fix_ok": fix_ok,
            "fix_type": fix_label,
            "fix_quality": 2 if fix_type >= 4 else (1 if fix_ok else 0),
            "fix_mode": 3 if fix_type >= 3 else (2 if fix_type == 2 else 1),
            "sats": sats,
            "satellites": sats,
            "hdop": round(hdop, 2),
            "lat": round(lat, 7) if fix_ok else None,
            "lon": round(lon, 7) if fix_ok else None,
            "alt_m": round(alt_m, 2) if fix_ok else 0.0,
            "speed_mps": round(speed_mps, 3),
            "course_deg": round(course_deg, 1),
            "source": "stm32_usart3",
        }
        self.gps_status_pub.publish(String(data=json.dumps(status_dict)))

    def _heartbeat_loop(self) -> None:
        if self.master is not None:
            try:
                self.master.mav.heartbeat_send(
                    mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
                    mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                    0, 0, 0,
                )
            except Exception:  # noqa: BLE001
                pass
        status = self.core.build_status_dict(time.monotonic(), self.dry_run)
        self.status_pub.publish(String(data=json.dumps(status)))

    def destroy_node(self) -> bool:
        if self.master is not None:
            try:
                self.master.mav.manual_control_send(1, 0, 0, 500, 0, 0)
                self.master.close()
            except Exception:  # noqa: BLE001
                pass
        return super().destroy_node()


def main(args: Optional[Sequence[str]] = None) -> None:
    if not RCLPY_AVAILABLE:
        raise RuntimeError("rclpy is not available")
    rclpy.init(args=args)
    node = Stm32MavlinkBridgeNode()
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
