#!/usr/bin/env python3
"""
Driver thuần Python (ZERO numpy) cho Waveshare Pan-Tilt HAT (PCA9685 @ I2C1 0x40).

Cấu hình phần cứng thực tế USV:
  - Kênh CH0 (Pan / xoay ngang):  Servo MG90S (bánh răng kim loại), giới hạn ±85°,
                                  slew rate tối đa 90°/s để bảo vệ cáp CSI FPC 500mm.
  - Kênh CH1 (Tilt / xoay dọc):   Servo SG90 (bánh răng nhựa), KHÓA CỨNG ở 0° (1500 µs).
  - Khi không có `smbus2` hoặc `/dev/i2c-1` (vd. chạy trên WSL2 / pytest):
    tự động chuyển sang chế độ `dry_run` không crash.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import time
from typing import Any, Optional

try:
    import smbus2  # type: ignore[import-not-found]

    SMBUS2_AVAILABLE = True
except ImportError:  # pragma: no cover
    smbus2 = None  # type: ignore[assignment]
    SMBUS2_AVAILABLE = False

# Thanh ghi PCA9685
_REG_MODE1 = 0x00
_REG_MODE2 = 0x01
_REG_PRESCALE = 0xFE
_REG_LED0_ON_L = 0x06

_MODE1_RESTART = 0x80
_MODE1_SLEEP = 0x10
_MODE1_ALLCALL = 0x01
_MODE1_AI = 0x20
_MODE2_OUTDRV = 0x04

_PCA9685_OSC_HZ = 25_000_000.0
_PCA9685_STEPS = 4096


def clamp(value: float, lo: float, hi: float) -> float:
    if not math.isfinite(value):
        return 0.0
    if value < lo:
        return lo
    if value > hi:
        return hi
    return value


def deg_to_pulse_us(
    angle_deg: float,
    min_us: float = 556.0,
    center_us: float = 1500.0,
    max_us: float = 2444.0,
    invert: bool = False,
) -> float:
    """Ánh xạ góc (độ, + quay TRÁI theo chuẩn FLU) sang độ rộng xung servo (µs)."""
    a = -float(angle_deg) if invert else float(angle_deg)
    us = center_us + a * (1000.0 / 90.0)
    return clamp(us, min_us, max_us)


def pulse_us_to_ticks(pulse_us: float, freq_hz: float = 50.0) -> int:
    """Đổi độ rộng xung (µs) sang giá trị 12-bit PCA9685 (0..4095)."""
    period_us = 1_000_000.0 / max(1.0, float(freq_hz))
    ticks = int(round((float(pulse_us) / period_us) * _PCA9685_STEPS))
    return max(0, min(_PCA9685_STEPS - 1, ticks))


@dataclass
class Pca9685ServoState:
    pan_angle_rad: float
    tilt_angle_rad: float
    omega_pan_rad_s: float
    is_pan_moving: bool
    pan_pulse_us: float
    tilt_pulse_us: float


class Pca9685PanTiltDriver:
    """Điều khiển Waveshare Pan-Tilt HAT (PCA9685) ở 50 Hz: MG90S Pan + SG90 Tilt khóa 0°."""

    def __init__(
        self,
        i2c_bus: int = 1,
        address: int = 0x40,
        pan_channel: int = 0,
        tilt_channel: int = 1,
        pwm_freq_hz: float = 50.0,
        max_pan_rad: float = math.radians(85.0),
        max_speed_rad_s: float = math.radians(90.0),
        moving_omega_thresh_rad_s: float = 0.15,
        tilt_fixed_deg: float = 0.0,
        invert_pan: bool = False,
        min_us: float = 556.0,
        center_us: float = 1500.0,
        max_us: float = 2444.0,
        force_dry_run: bool = False,
        bus_obj: Any = None,
    ) -> None:
        self.i2c_bus = int(i2c_bus)
        self.address = int(address)
        self.pan_channel = int(pan_channel)
        self.tilt_channel = int(tilt_channel)
        self.pwm_freq_hz = float(pwm_freq_hz)
        self.max_pan_rad = abs(float(max_pan_rad))
        self.max_speed_rad_s = max(0.05, float(max_speed_rad_s))
        self.moving_omega_thresh_rad_s = max(0.0, float(moving_omega_thresh_rad_s))
        self.tilt_fixed_deg = float(tilt_fixed_deg)
        self.invert_pan = bool(invert_pan)
        self.min_us = float(min_us)
        self.center_us = float(center_us)
        self.max_us = float(max_us)

        self.goal_pan_rad: float = 0.0
        self.present_pan_rad: float = 0.0
        self.omega_pan_rad_s: float = 0.0
        self.is_pan_moving: bool = False
        self.pwm_released: bool = False

        self._bus: Any = bus_obj
        self.dry_run: bool = True

        if self._bus is not None:
            self.dry_run = False
            self._init_pca9685()
        elif not force_dry_run and SMBUS2_AVAILABLE:
            try:
                self._bus = smbus2.SMBus(self.i2c_bus)
                self._init_pca9685()
                self.dry_run = False
            except Exception:  # noqa: BLE001
                self._bus = None
                self.dry_run = True

        # Khóa SG90 (tilt) ngay lập tức tại 0° và đưa MG90S (pan) về giữa
        self._write_channel_us(self.pan_channel, self.center_us)
        self._write_channel_us(
            self.tilt_channel,
            deg_to_pulse_us(self.tilt_fixed_deg, self.min_us, self.center_us, self.max_us),
        )

    def _init_pca9685(self) -> None:
        if self._bus is None:
            return
        prescale = int(round(_PCA9685_OSC_HZ / (_PCA9685_STEPS * self.pwm_freq_hz) - 1.0))
        prescale = max(3, min(255, prescale))
        self._bus.write_byte_data(self.address, _REG_MODE2, _MODE2_OUTDRV)
        self._bus.write_byte_data(self.address, _REG_MODE1, _MODE1_ALLCALL)
        time.sleep(0.005)
        old_mode = self._bus.read_byte_data(self.address, _REG_MODE1)
        new_mode = (old_mode & 0x7F) | _MODE1_SLEEP
        self._bus.write_byte_data(self.address, _REG_MODE1, new_mode)
        self._bus.write_byte_data(self.address, _REG_PRESCALE, prescale)
        self._bus.write_byte_data(self.address, _REG_MODE1, old_mode)
        time.sleep(0.005)
        self._bus.write_byte_data(self.address, _REG_MODE1, old_mode | _MODE1_RESTART | _MODE1_AI)

    def _write_channel_us(self, channel: int, pulse_us: float) -> None:
        if self._bus is None:
            return
        ticks = pulse_us_to_ticks(pulse_us, self.pwm_freq_hz)
        reg = _REG_LED0_ON_L + 4 * int(channel)
        data = [0, 0, ticks & 0xFF, (ticks >> 8) & 0x0F]
        try:
            self._bus.write_i2c_block_data(self.address, reg, data)
        except Exception:  # noqa: BLE001
            pass

    def _write_channel_off(self, channel: int) -> None:
        """Ghi bit FULL_OFF (0x10) lên thanh ghi OFF_H để nhả hoàn toàn xung PWM servo."""
        if self._bus is None:
            return
        reg = _REG_LED0_ON_L + 4 * int(channel)
        try:
            self._bus.write_i2c_block_data(self.address, reg, [0, 0, 0, 0x10])
        except Exception:  # noqa: BLE001
            pass

    def release_pwm(self) -> Pca9685ServoState:
        """Nhả xung PWM cả 2 kênh Pan & Tilt (chống nóng, chống rè servo khi dừng/DISARM)."""
        self.omega_pan_rad_s = 0.0
        self.is_pan_moving = False
        if not self.pwm_released:
            self._write_channel_off(self.pan_channel)
            self._write_channel_off(self.tilt_channel)
            self.pwm_released = True
        return Pca9685ServoState(
            pan_angle_rad=self.present_pan_rad,
            tilt_angle_rad=math.radians(self.tilt_fixed_deg),
            omega_pan_rad_s=0.0,
            is_pan_moving=False,
            pan_pulse_us=0.0,
            tilt_pulse_us=0.0,
        )

    def set_goal_angle_rad(self, angle_rad: float) -> None:
        self.goal_pan_rad = clamp(float(angle_rad), -self.max_pan_rad, self.max_pan_rad)

    def step(self, dt_s: float) -> Pca9685ServoState:
        self.pwm_released = False
        dt = max(1e-4, float(dt_s))
        err = self.goal_pan_rad - self.present_pan_rad
        max_step = self.max_speed_rad_s * dt
        delta = clamp(err, -max_step, max_step)
        self.present_pan_rad = clamp(
            self.present_pan_rad + delta, -self.max_pan_rad, self.max_pan_rad
        )
        self.omega_pan_rad_s = delta / dt
        self.is_pan_moving = abs(self.omega_pan_rad_s) > self.moving_omega_thresh_rad_s

        pan_us = deg_to_pulse_us(
            math.degrees(self.present_pan_rad),
            self.min_us,
            self.center_us,
            self.max_us,
            invert=self.invert_pan,
        )
        tilt_us = deg_to_pulse_us(
            self.tilt_fixed_deg,
            self.min_us,
            self.center_us,
            self.max_us,
        )
        self._write_channel_us(self.pan_channel, pan_us)
        # Giữ SG90 (CH1) luôn khóa cứng tại góc cố định (0°)
        self._write_channel_us(self.tilt_channel, tilt_us)

        return Pca9685ServoState(
            pan_angle_rad=self.present_pan_rad,
            tilt_angle_rad=math.radians(self.tilt_fixed_deg),
            omega_pan_rad_s=self.omega_pan_rad_s,
            is_pan_moving=self.is_pan_moving,
            pan_pulse_us=pan_us,
            tilt_pulse_us=tilt_us,
        )

    def close(self) -> None:
        if self._bus is not None:
            self.release_pwm()
        if self._bus is not None and hasattr(self._bus, "close"):
            try:
                self._bus.close()
            except Exception:  # noqa: BLE001
                pass
        self._bus = None
