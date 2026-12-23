"""Unit tests bằng Python thuần cho cầu nối STM32F407G-DISC1 Rev C4 & cấu hình EKF."""

from __future__ import annotations

import ast
import math
from pathlib import Path

from usv_navigation.stm32_mavlink_bridge_node import (
    Stm32BridgeConfig,
    Stm32BridgeCore,
    rpy_to_quaternion,
)

PKG_ROOT = Path(__file__).resolve().parent.parent


def test_stm32_rev_c4_frd_mapping_servo_scale_and_safety() -> None:
    core = Stm32BridgeCore(
        Stm32BridgeConfig(
            vx_min=-0.25,
            vx_max=0.55,
            wz_max=1.00,
            max_pan_deg=120.0,
            servo_full_scale_deg=135.0,
            cmd_timeout_sec=0.25,
            auto_on_start=False,
        )
    )
    # 1. Khởi động auto_on_start=False -> buttons=0, timed_out=True
    p0 = core.build_manual_control(now_sec=1.0)
    assert p0.timed_out is True and p0.x == 0 and p0.r == 0 and p0.buttons == 0

    # 2. Tiến 0.275 m/s (50% vx_max) và rẽ TRÁI +0.50 rad/s -> FRD mc.r = -500
    #    Pan +120° -> (120 / 135) * 1000 = +889
    core.armed_req = True
    core.update_cmd_vel(0.275, 0.50, now_sec=1.10)
    core.update_pan_cmd(math.radians(120.0))
    p1 = core.build_manual_control(now_sec=1.20)
    assert p1.timed_out is False
    assert p1.x == 500 and p1.r == -500 and p1.y == 889 and p1.buttons == 1

    # 3. Lùi kẹp về -0.25 m/s, chia cùng mẫu số đối xứng vx_max=0.55 -> -455 (tránh giật ga lùi)
    core.update_cmd_vel(-0.50, -2.0, now_sec=1.25)
    p2 = core.build_manual_control(now_sec=1.30)
    assert p2.x == -455 and p2.r == 1000
    assert math.isclose(p2.vx_clamped, -0.25) and math.isclose(p2.wz_clamped, -1.0)

    # 4. Quá hạn 0.25 s -> cắt lệnh về 0
    p3 = core.build_manual_control(now_sec=1.60)
    assert p3.timed_out is True and p3.x == 0 and p3.r == 0

    # 5. person_alert ép dừng tức thời (buttons=0, x=0, r=0)
    core.update_cmd_vel(0.4, 0.3, now_sec=1.75)
    core.set_person_alert(True)
    p4 = core.build_manual_control(now_sec=1.80)
    assert p4.emergency_stop is True and p4.x == 0 and p4.r == 0 and p4.buttons == 0


def test_attitude_decode_ned_to_enu_rep103() -> None:
    core = Stm32BridgeCore(Stm32BridgeConfig(imu_is_ned=True))
    # yaw_ned = 0 (hướng Bắc) -> yaw_enu = +pi/2 (90° trong ENU)
    s = core.decode_attitude(0.0, 0.1, 0.0, 0.0, 0.2, 0.3, now_sec=2.0)
    assert math.isclose(s.pitch_rad, -0.1)
    assert math.isclose(s.yaw_rad, math.pi / 2.0, abs_tol=1e-6)
    assert math.isclose(s.wy, -0.2) and math.isclose(s.wz, -0.3)

    qx, qy, qz, qw = rpy_to_quaternion(0.1, -0.2, 0.3)
    assert math.isclose(qx * qx + qy * qy + qz * qz + qw * qw, 1.0, abs_tol=1e-9)


def test_ekf_yaml_and_zero_numpy_in_stm32_bridge() -> None:
    ekf_text = (PKG_ROOT / "config" / "ekf_usv_stm32.yaml").read_text(encoding="utf-8")
    assert "two_d_mode: true" in ekf_text
    assert "yaw_offset: 0.0" in ekf_text
    assert "/usv/imu/data" in ekf_text

    src_path = PKG_ROOT / "usv_navigation" / "stm32_mavlink_bridge_node.py"
    tree = ast.parse(src_path.read_text(encoding="utf-8"), filename=str(src_path))
    imports = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            imports.update(a.name.split(".")[0] for a in node.names)
        elif isinstance(node, ast.ImportFrom) and node.module:
            imports.add(node.module.split(".")[0])
    assert "numpy" not in imports


def test_rev_c4_b0283_defaults_arm_and_person_alert_latching() -> None:
    core = Stm32BridgeCore()
    assert math.isclose(core.config.vx_max, 1.50)
    assert math.isclose(core.config.max_pan_deg, 85.0)
    assert math.isclose(core.config.servo_full_scale_deg, 90.0)
    assert math.isclose(core.config.servo_slew_deg_per_s, 90.0)
    assert core.armed_req is False

    # 1. ARM runtime & kiểm tra thang tốc độ 1.50 m/s + kẹp cổ xoay ±85° -> ±944
    assert core.set_arm(True) is True
    core.update_cmd_vel(0.75, 0.0, now_sec=10.0)
    core.update_pan_cmd_deg(120.0)
    pkt = core.build_manual_control(now_sec=10.05)
    assert pkt.buttons == 1
    assert pkt.x == 500
    assert pkt.y == 944

    # 1b. Đối xứng ga tiến/lùi tại cùng tốc độ ±0.20 m/s (chia cùng vx_max=1.50 -> ±133)
    core.update_cmd_vel(0.20, 0.0, now_sec=10.06)
    pkt_fwd = core.build_manual_control(now_sec=10.07)
    core.update_cmd_vel(-0.20, 0.0, now_sec=10.08)
    pkt_rev = core.build_manual_control(now_sec=10.09)
    assert pkt_fwd.x == 133 and pkt_rev.x == -133

    # 2. person_alert kích hoạt -> ngắt ARM tức thì và chốt khóa (latch)
    core.set_person_alert(True)
    pkt_alert = core.build_manual_control(now_sec=10.10)
    assert pkt_alert.buttons == 0 and pkt_alert.x == 0 and pkt_alert.r == 0
    assert core.set_arm(True) is False  # Đang person_alert không thể arm lại

    # 3. Nhả person_alert -> vẫn giữ DISARMED cho tới khi gọi set_arm(True) tường minh
    core.set_person_alert(False)
    pkt_after = core.build_manual_control(now_sec=10.15)
    assert pkt_after.buttons == 0
    assert core.set_arm(True) is True
