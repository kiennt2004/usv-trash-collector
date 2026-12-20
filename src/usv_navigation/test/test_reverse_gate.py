"""Unit tests cho `reverse_gate.py` (`T_fresh = 18 s`, `occ >= 99`, ray-stop, `stall_latched`)."""

from __future__ import annotations

import math
from pathlib import Path

from usv_navigation.reverse_gate import ReverseGateConfig, ReverseGateCore

PKG_ROOT = Path(__file__).resolve().parent.parent


def _empty_costmap(
    w: int = 120,
    h: int = 120,
    res: float = 0.05,
    ox: float = -3.0,
    oy: float = -3.0,
    default_occ: int = 0,
) -> list[int]:
    return [default_occ] * (w * h)


def _stamp_straight_run(gate: ReverseGateCore, x_start: float, x_end: float, step: float, t: float) -> None:
    x = x_start
    while x <= x_end + 1.0e-6:
        gate.update_odom(x, 0.0, 0.0, t)
        x += step


def test_reverse_allowed_within_fresh_footprint_and_blocked_when_stale_or_occ99() -> None:
    gate = ReverseGateCore(ReverseGateConfig(freshness_sec=18.0, v_rev_max=0.20))
    data = _empty_costmap()
    gate.update_costmap(-3.0, -3.0, 0.05, 120, 120, data)

    # Tàu đi tiến từ x=0.0 -> x=1.0 tại t=10.0s để đóng dấu tươi toàn bộ dải sau đuôi
    _stamp_straight_run(gate, 0.0, 1.0, 0.05, t=10.0)

    # 1. Tại t=20.0s (age = 10.0s <= 18.0s), costmap trống -> cho phép lùi, kẹp -0.20 m/s
    d_ok = gate.filter_cmd_vel(-0.35, 0.1, now_sec=20.0)
    assert d_ok.reverse_blocked is False
    assert math.isclose(d_ok.vx_out, -0.20, abs_tol=1e-6)

    # 2. Đặt vật cản occ = 99 tại x = 0.70 (nằm trong hộp lùi tại shift = -0.20 m)
    ix = math.floor((0.70 - (-3.0)) / 0.05)
    iy = math.floor((0.00 - (-3.0)) / 0.05)
    data[iy * 120 + ix] = 99
    gate.update_costmap(-3.0, -3.0, 0.05, 120, 120, data)
    d_occ = gate.filter_cmd_vel(-0.15, 0.0, now_sec=20.5)
    assert d_occ.reverse_blocked is True
    assert d_occ.vx_out == 0.0

    # Gỡ vật cản về 0 -> nhưng quá hạn t = 28.5s (age = 18.5s > 18.0s) -> vẫn khóa lùi!
    data[iy * 120 + ix] = 0
    gate.update_costmap(-3.0, -3.0, 0.05, 120, 120, data)
    d_stale = gate.filter_cmd_vel(-0.15, 0.0, now_sec=28.5)
    assert d_stale.reverse_blocked is True
    assert d_stale.vx_out == 0.0


def test_camera_cone_stops_at_wall_and_respects_settled_tilt_gating() -> None:
    gate = ReverseGateCore()
    data = _empty_costmap()
    # Dựng bức tường occ = 99 dọc theo x = 1.50 m
    ix_wall = math.floor((1.50 - (-3.0)) / 0.05)
    for iy in range(120):
        data[iy * 120 + ix_wall] = 99
    gate.update_costmap(-3.0, -3.0, 0.05, 120, 120, data)
    gate.update_odom(0.0, 0.0, 0.0, now_sec=5.0)

    # Nếu servo chưa ổn định (is_settled=False) hoặc nghiêng > 3.5 deg -> không tô tươi
    assert gate.update_mount_and_stamp_cone(0.0, False, 0.0, 0.0, now_sec=5.0) == 0
    assert gate.update_mount_and_stamp_cone(0.0, True, 0.0, math.radians(4.5), now_sec=5.0) == 0

    # Khi ổn định & phẳng -> quét tia: trước tường (x=1.0) được tô tươi, sau tường (x=2.0) KHÔNG!
    stamped = gate.update_mount_and_stamp_cone(0.0, True, 0.0, 0.0, now_sec=5.0)
    assert stamped > 0
    assert gate._to_key(1.0, 0.0) in gate.freshness_grid
    assert gate._to_key(2.0, 0.0) not in gate.freshness_grid


def test_stall_latched_no_chattering_forward_passthrough_and_rearm_clear() -> None:
    gate = ReverseGateCore()
    data = _empty_costmap()
    gate.update_costmap(-3.0, -3.0, 0.05, 120, 120, data)
    _stamp_straight_run(gate, 0.0, 1.0, 0.05, t=1.0)

    # Giữ tàu đứng yên tại x=1.0 trong khi bơm lệnh lùi -> qua grace 0.90s + window 0.80s -> stall_latched
    assert gate.filter_cmd_vel(-0.15, 0.0, now_sec=1.0).reverse_blocked is False
    assert gate.filter_cmd_vel(-0.15, 0.0, now_sec=1.95).reverse_blocked is False
    d_stall = gate.filter_cmd_vel(-0.15, 0.0, now_sec=2.80)
    assert d_stall.reverse_blocked is True
    assert d_stall.vx_out == 0.0
    assert gate.stall_latched is True

    # Tiếp tục bơm lệnh lùi -> giữ stall_latched không nhấp nhả!
    d_still = gate.filter_cmd_vel(-0.18, 0.0, now_sec=3.0)
    assert d_still.reverse_blocked is True and d_still.vx_out == 0.0

    # Lệnh tiến >= 0.0 đi qua thẳng, reverse_blocked = False và mở chốt stall_latched
    d_fwd = gate.filter_cmd_vel(0.40, 0.2, now_sec=3.1)
    assert d_fwd.reverse_blocked is False
    assert math.isclose(d_fwd.vx_out, 0.40)
    assert gate.stall_latched is False

    # DISARMED -> reset bộ đếm kẹt, và nếu bị kéo đi > 0.30 m lúc DISARMED -> xóa freshness_grid
    gate.set_armed_state(False)
    gate.update_odom(1.8, 0.0, 0.0, now_sec=4.0)  # kéo lệch 0.8 m > 0.30 m
    gate.set_armed_state(True)
    # Điểm cũ ở x=0.2 phải bị xóa khỏi freshness_grid
    assert gate._to_key(0.2, 0.0) not in gate.freshness_grid


def test_nav2_params_and_bt_no_backup() -> None:
    nav_yaml = (PKG_ROOT / "config" / "nav2_params.yaml").read_text(encoding="utf-8")
    assert "BackUp" not in nav_yaml
    assert "allow_unknown: false" in nav_yaml
    assert "vx_min: -0.20" in nav_yaml
    assert "footprint_padding: 0.02" in nav_yaml

    for bt_name in ("usv_nav_to_pose_bt.xml", "usv_nav_through_poses_bt.xml"):
        bt_text = (PKG_ROOT / "config" / bt_name).read_text(encoding="utf-8")
        assert "BackUp" not in bt_text


def test_shore_emergency_overrides_mppi_forward_but_allows_safe_reverse() -> None:
    """shore_emergency=True tại reverse_gate phải thắng MPPI chiều tiến nhưng vẫn cho lùi thoát bờ."""
    gate = ReverseGateCore()
    data = _empty_costmap()
    gate.update_costmap(-3.0, -3.0, 0.05, 120, 120, data)
    _stamp_straight_run(gate, 0.0, 1.0, 0.05, t=10.0)

    gate.set_shore_emergency(True)
    # Lệnh tiến từ MPPI -> bị kẹp về 0.0 ngay tại reverse_gate
    d_fwd = gate.filter_cmd_vel(0.55, 0.1, now_sec=12.0)
    assert d_fwd.vx_out == 0.0 and d_fwd.reason == "SHORE_EMERGENCY_CLAMP"

    # Lệnh lùi qua vùng tươi trống -> vẫn được phép lùi thoát bờ!
    d_rev = gate.filter_cmd_vel(-0.15, 0.0, now_sec=12.1)
    assert d_rev.reverse_blocked is False
    assert math.isclose(d_rev.vx_out, -0.15, abs_tol=1e-6)

    # Khi khóa lùi (ô sau đuôi quá hạn) -> cắt vx_out=0.0 nhưng GIỮ NGUYÊN wz_out để tàu xoay mũi!
    d_rot = gate.filter_cmd_vel(-0.20, 0.55, now_sec=35.0)
    assert d_rot.reverse_blocked is True
    assert d_rot.vx_out == 0.0 and math.isclose(d_rot.wz_out, 0.55, abs_tol=1e-6)

    nav_yaml = (PKG_ROOT / "config" / "nav2_params.yaml").read_text(encoding="utf-8")
    assert 'motion_model_for_search: "DUBIN"' in nav_yaml
