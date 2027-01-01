"""Unit tests thuần Python cho Waveshare Pan-Tilt HAT (PCA9685: MG90S Pan + SG90 Tilt locked 0°)."""

from __future__ import annotations

import math

from usv_navigation.pca9685_driver import (
    Pca9685PanTiltDriver,
    deg_to_pulse_us,
    pulse_us_to_ticks,
)


class _FakeSMBus:
    def __init__(self) -> None:
        self.bytes = {}
        self.blocks = {}
        self.closed = False

    def write_byte_data(self, addr: int, reg: int, val: int) -> None:
        self.bytes[(addr, reg)] = val

    def read_byte_data(self, addr: int, reg: int) -> int:
        return self.bytes.get((addr, reg), 0)

    def write_i2c_block_data(self, addr: int, reg: int, data: list[int]) -> None:
        self.blocks[(addr, reg)] = list(data)

    def close(self) -> None:
        self.closed = True


def test_pulse_and_tick_conversions() -> None:
    assert math.isclose(deg_to_pulse_us(0.0), 1500.0, abs_tol=1e-6)
    assert math.isclose(deg_to_pulse_us(85.0), 2444.0, abs_tol=1e-3)
    assert math.isclose(deg_to_pulse_us(-85.0), 556.0, abs_tol=1e-3)
    assert math.isclose(deg_to_pulse_us(120.0), 2444.0, abs_tol=1e-6)
    assert math.isclose(deg_to_pulse_us(-120.0), 556.0, abs_tol=1e-6)
    # 1500 us / 20000 us * 4096 = 307.2 -> 307
    assert pulse_us_to_ticks(1500.0, 50.0) == 307


def test_pan_slew_limit_and_tilt_locked_zero() -> None:
    bus = _FakeSMBus()
    drv = Pca9685PanTiltDriver(
        address=0x40,
        pan_channel=0,
        tilt_channel=1,
        max_pan_rad=math.radians(85.0),
        max_speed_rad_s=math.radians(90.0),
        tilt_fixed_deg=0.0,
        bus_obj=bus,
    )
    assert not drv.dry_run
    # Khóa tilt CH1 tại 1500 us (307 ticks)
    assert bus.blocks[(0x40, 0x06 + 4)] == [0, 0, 307 & 0xFF, (307 >> 8) & 0x0F]

    # Ra lệnh quay vượt biên +120° -> kẹp +85° và giới hạn slew 90°/s (1.8° mỗi 20ms)
    drv.set_goal_angle_rad(math.radians(120.0))
    st = drv.step(0.02)
    assert st.is_pan_moving
    assert math.isclose(math.degrees(st.pan_angle_rad), 1.8, abs_tol=1e-3)
    assert math.isclose(st.tilt_pulse_us, 1500.0, abs_tol=1e-6)

    # Bước tới đủ 1.0s -> chạm đúng biên +85°, tilt vẫn khóa 0°
    for _ in range(55):
        st = drv.step(0.02)
    assert math.isclose(math.degrees(st.pan_angle_rad), 85.0, abs_tol=1e-2)
    assert not st.is_pan_moving
    assert math.isclose(st.tilt_pulse_us, 1500.0, abs_tol=1e-6)
    drv.close()
    assert bus.closed


def test_dry_run_mode_without_hardware() -> None:
    drv = Pca9685PanTiltDriver(force_dry_run=True)
    assert drv.dry_run
    drv.set_goal_angle_rad(math.radians(-45.0))
    st = drv.step(0.1)
    assert math.isclose(math.degrees(st.pan_angle_rad), -9.0, abs_tol=1e-3)
    assert st.is_pan_moving
    assert math.isclose(st.tilt_pulse_us, 1500.0, abs_tol=1e-6)


def test_release_pwm_sets_full_off_and_step_reengages() -> None:
    bus = _FakeSMBus()
    drv = Pca9685PanTiltDriver(address=0x40, pan_channel=0, tilt_channel=1, bus_obj=bus)
    st_off = drv.release_pwm()
    assert drv.pwm_released
    assert not st_off.is_pan_moving
    assert st_off.pan_pulse_us == 0.0 and st_off.tilt_pulse_us == 0.0
    assert bus.blocks[(0x40, 0x06)] == [0, 0, 0, 0x10]
    assert bus.blocks[(0x40, 0x0A)] == [0, 0, 0, 0x10]

    # Khi bật auto lại, step() cấp xung bình thường
    st_on = drv.step(0.02)
    assert not drv.pwm_released
    assert st_on.pan_pulse_us > 0.0 and st_on.tilt_pulse_us > 0.0
