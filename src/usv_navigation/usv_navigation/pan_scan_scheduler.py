"""Bộ điều phối góc cổ xoay camera 3 chế độ (External / IBVS / Ping-pong Sweep) thuần Python."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any, List, Optional, Sequence, Tuple

CLASS_TRASH: int = 0
PAN_MODE_EXTERNAL: str = "EXTERNAL_CMD"
PAN_MODE_IBVS: str = "IBVS_TRASH"
PAN_MODE_SWEEP: str = "STANDALONE_SWEEP"
STATE_SCAN_360: str = "POST_CAPTURE_360_SCAN"


def sanitize_finite(value: float, fallback: float = 0.0) -> float:
    val = float(value)
    return val if math.isfinite(val) else float(fallback)


def clamp(value: float, low: float, high: float) -> float:
    lo = min(float(low), float(high))
    hi = max(float(low), float(high))
    val = sanitize_finite(value, 0.0)
    if val < lo:
        return lo
    if val > hi:
        return hi
    return val


def quat_to_rpy(qx: float, qy: float, qz: float, qw: float) -> Tuple[float, float, float]:
    """Chuyển đổi quaternion (x, y, z, w) sang góc Euler (roll, pitch, yaw) chuẩn REP-103."""
    x = sanitize_finite(qx, 0.0)
    y = sanitize_finite(qy, 0.0)
    z = sanitize_finite(qz, 0.0)
    w = sanitize_finite(qw, 1.0)

    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return (roll, pitch, yaw)


@dataclass(frozen=True)
class SimServoState:
    pan_angle_rad: float
    is_pan_moving: bool


class SimPanServo:
    """Bộ mô phỏng động học cổ xoay dùng khi chạy Gazebo (khi không có STM32 thật)."""

    def __init__(self, max_pan_rad: float, max_speed_rad_s: float = math.radians(90.0)) -> None:
        self.max_pan_rad = abs(float(max_pan_rad))
        self.max_speed_rad_s = max(0.1, abs(float(max_speed_rad_s)))
        self.goal_pan_rad: float = 0.0
        self.present_pan_rad: float = 0.0
        self.is_pan_moving: bool = False

    def set_goal_angle_rad(self, angle_rad: float) -> None:
        self.goal_pan_rad = clamp(angle_rad, -self.max_pan_rad, self.max_pan_rad)

    def step(self, dt_sec: float) -> SimServoState:
        dt = clamp(dt_sec, 0.0, 0.25)
        max_step = self.max_speed_rad_s * dt
        diff = self.goal_pan_rad - self.present_pan_rad
        if abs(diff) <= max_step:
            self.present_pan_rad = self.goal_pan_rad
            self.is_pan_moving = False
        else:
            self.present_pan_rad += math.copysign(max_step, diff)
            self.is_pan_moving = True
        return SimServoState(self.present_pan_rad, self.is_pan_moving)


@dataclass
class PanControllerConfig:
    """Tham số điều khiển cổ xoay (External Scan, IBVS P+D, Ping-pong Sweep)."""

    max_pan_rad: float = math.radians(85.0)
    enable_ibvs: bool = True
    ibvs_ema_alpha: float = 0.35
    ibvs_deadband: float = 0.04
    ibvs_kp_rad_s: float = 1.50
    ibvs_kd_rad: float = 0.14
    ibvs_max_slew_rad_s: float = 1.80
    ibvs_default_dt_sec: float = 0.10
    ibvs_target_timeout_sec: float = 0.50
    min_trash_confidence: float = 0.45
    max_collectible_width_m: float = 0.18
    external_cmd_timeout_sec: float = 2.50
    enable_standalone_sweep: bool = True
    sweep_max_rad: Optional[float] = None
    sweep_step_rad: float = math.radians(30.0)
    sweep_dwell_sec: float = 0.50
    sweep_settle_tol_rad: float = 0.06


class PanControllerCore:
    """Bộ điều phối góc quay cổ camera bằng Python thuần."""

    def __init__(self, config: Optional[PanControllerConfig] = None) -> None:
        self.config: PanControllerConfig = (
            config if config is not None else PanControllerConfig()
        )
        self.roll_rad: float = 0.0
        self.pitch_rad: float = 0.0
        self.mission_state: str = ""
        self.active_mode: str = PAN_MODE_SWEEP

        self.external_pan_cmd_rad: float = 0.0
        self.last_external_cmd_sec: Optional[float] = None

        self.locked_track_id: int = -1
        self.ibvs_ema_error: Optional[float] = None
        self.ibvs_target_pan_rad: Optional[float] = None
        self.last_ibvs_update_sec: Optional[float] = None
        self.last_ibvs_omega_cmd: float = 0.0

        self.sweep_angles: List[float] = self._build_sweep_angles()
        self._sweep_idx: int = len(self.sweep_angles) // 2
        self._sweep_dir: int = 1
        self._sweep_dwell_start_sec: Optional[float] = None

    def _build_sweep_angles(self) -> List[float]:
        max_lim = min(math.pi, abs(sanitize_finite(self.config.max_pan_rad, math.radians(85.0))))
        if self.config.sweep_max_rad is not None:
            lim = min(max_lim, abs(sanitize_finite(self.config.sweep_max_rad, max_lim)))
        else:
            lim = max_lim
        step = max(math.radians(15.0), abs(sanitize_finite(self.config.sweep_step_rad, math.radians(30.0))))
        angles: List[float] = []
        a = -lim
        while a <= lim + 1.0e-6:
            angles.append(round(clamp(a, -lim, lim), 6))
            a += step
        return angles if angles else [0.0]

    def clamp_pan(self, angle_rad: float) -> float:
        lim = min(math.pi, abs(sanitize_finite(self.config.max_pan_rad, math.radians(85.0))))
        return clamp(angle_rad, -lim, lim)

    def update_imu_quaternion(self, qx: float, qy: float, qz: float, qw: float) -> Tuple[float, float]:
        r, p, _ = quat_to_rpy(qx, qy, qz, qw)
        self.roll_rad = r
        self.pitch_rad = p
        return (self.roll_rad, self.pitch_rad)

    def update_imu_rpy(self, roll_rad: float, pitch_rad: float) -> None:
        self.roll_rad = sanitize_finite(roll_rad, 0.0)
        self.pitch_rad = sanitize_finite(pitch_rad, 0.0)

    def update_mission_state(self, state_str: str) -> None:
        self.mission_state = str(state_str or "").strip()

    def update_external_cmd(self, pan_cmd_rad: float, now_sec: float) -> float:
        self.external_pan_cmd_rad = self.clamp_pan(pan_cmd_rad)
        self.last_external_cmd_sec = sanitize_finite(now_sec, 0.0)
        return self.external_pan_cmd_rad

    def reset_ibvs(self) -> None:
        self.locked_track_id = -1
        self.ibvs_ema_error = None
        self.ibvs_target_pan_rad = None
        self.last_ibvs_update_sec = None
        self.last_ibvs_omega_cmd = 0.0

    def update_ibvs_error(
        self,
        norm_x_error: float,
        now_sec: float,
        current_pan_rad: Optional[float] = None,
        track_id: int = -1,
        dt_override: Optional[float] = None,
    ) -> float:
        t_now = sanitize_finite(now_sec, 0.0)
        e_raw = clamp(norm_x_error, -1.0, 1.0)
        tid = int(track_id)

        if tid >= 0 and self.locked_track_id >= 0 and tid != self.locked_track_id:
            self.ibvs_ema_error = None
        if tid >= 0:
            self.locked_track_id = tid

        if dt_override is not None:
            dt = max(1.0e-4, min(0.5, sanitize_finite(dt_override, self.config.ibvs_default_dt_sec)))
        elif self.last_ibvs_update_sec is None:
            dt = max(1.0e-4, sanitize_finite(self.config.ibvs_default_dt_sec, 0.10))
        else:
            raw_dt = t_now - self.last_ibvs_update_sec
            dt = (
                max(1.0e-4, sanitize_finite(self.config.ibvs_default_dt_sec, 0.10))
                if raw_dt <= 1.0e-4
                else min(0.5, raw_dt)
            )

        alpha = clamp(self.config.ibvs_ema_alpha, 0.01, 1.0)
        if self.ibvs_ema_error is None:
            e_filt = e_raw
            de_dt = 0.0
        else:
            prev_e = self.ibvs_ema_error
            e_filt = alpha * e_raw + (1.0 - alpha) * prev_e
            de_dt = (e_filt - prev_e) / dt

        self.ibvs_ema_error = e_filt
        self.last_ibvs_update_sec = t_now

        if self.ibvs_target_pan_rad is None:
            base_pan = current_pan_rad if current_pan_rad is not None else 0.0
            self.ibvs_target_pan_rad = self.clamp_pan(base_pan)

        if abs(e_filt) <= abs(float(self.config.ibvs_deadband)):
            self.last_ibvs_omega_cmd = 0.0
            return self.ibvs_target_pan_rad

        omega_raw = (
            float(self.config.ibvs_kp_rad_s) * e_filt
            + float(self.config.ibvs_kd_rad) * de_dt
        )
        max_slew = max(0.05, abs(float(self.config.ibvs_max_slew_rad_s)))
        omega_cmd = clamp(omega_raw, -max_slew, max_slew)
        self.last_ibvs_omega_cmd = omega_cmd

        self.ibvs_target_pan_rad = self.clamp_pan(self.ibvs_target_pan_rad + omega_cmd * dt)
        return self.ibvs_target_pan_rad

    def ingest_env_objects_for_ibvs(
        self,
        objects: Sequence[Any],
        now_sec: float,
        current_pan_rad: float,
    ) -> bool:
        if not self.config.enable_ibvs or self.mission_state == STATE_SCAN_360:
            return False

        candidates: List[Any] = []
        for obj in objects:
            if int(getattr(obj, "class_id", -1)) != CLASS_TRASH:
                continue
            conf = sanitize_finite(getattr(obj, "confidence", 0.0), 0.0)
            if conf < float(self.config.min_trash_confidence):
                continue
            size_valid = bool(getattr(obj, "size_valid", False))
            width_m = sanitize_finite(getattr(obj, "width_plane_m", 0.0), 0.0)
            if size_valid and width_m > float(self.config.max_collectible_width_m):
                continue
            inv_reason = str(getattr(obj, "invalid_reason", "") or "").strip().upper()
            if inv_reason in ("OUT_OF_WATER", "ABOVE_HORIZON"):
                continue
            norm_err = getattr(obj, "norm_x_error", float("nan"))
            if not math.isfinite(float(norm_err)):
                continue
            candidates.append(obj)

        if not candidates:
            return False

        chosen = None
        if self.locked_track_id >= 0:
            for obj in candidates:
                if int(getattr(obj, "track_id", -1)) == self.locked_track_id:
                    chosen = obj
                    break

        if chosen is None:
            def _score_key(o: Any) -> Tuple[int, float, float]:
                r_valid = bool(getattr(o, "range_valid", False))
                xm = sanitize_finite(getattr(o, "x_m", 99.0), 99.0)
                ym = sanitize_finite(getattr(o, "y_m", 99.0), 99.0)
                dist = math.hypot(xm, ym) if (r_valid and xm > 0.0) else 99.0
                return (0 if r_valid else 1, dist, abs(float(getattr(o, "norm_x_error", 0.0))))

            candidates.sort(key=_score_key)
            chosen = candidates[0]

        self.update_ibvs_error(
            norm_x_error=float(getattr(chosen, "norm_x_error", 0.0)),
            now_sec=now_sec,
            current_pan_rad=current_pan_rad,
            track_id=int(getattr(chosen, "track_id", -1)),
        )
        return True

    def _step_standalone_sweep(
        self,
        now_sec: float,
        current_pan_rad: float,
        is_pan_moving: bool,
    ) -> float:
        if not self.config.enable_standalone_sweep or not self.sweep_angles:
            return 0.0
        target = self.sweep_angles[self._sweep_idx]
        settled = (not is_pan_moving) and (
            abs(current_pan_rad - target) <= float(self.config.sweep_settle_tol_rad)
        )
        if not settled:
            self._sweep_dwell_start_sec = None
            return target

        if self._sweep_dwell_start_sec is None:
            self._sweep_dwell_start_sec = now_sec
            return target

        if (now_sec - self._sweep_dwell_start_sec) >= float(self.config.sweep_dwell_sec):
            self._sweep_dwell_start_sec = None
            if len(self.sweep_angles) > 1:
                next_idx = self._sweep_idx + self._sweep_dir
                if next_idx >= len(self.sweep_angles):
                    self._sweep_dir = -1
                    next_idx = len(self.sweep_angles) - 2
                elif next_idx < 0:
                    self._sweep_dir = 1
                    next_idx = 1
                self._sweep_idx = max(0, min(len(self.sweep_angles) - 1, next_idx))
            target = self.sweep_angles[self._sweep_idx]
        return target

    def step(
        self,
        now_sec: float,
        current_pan_rad: float,
        is_pan_moving: bool,
    ) -> Tuple[float, str]:
        t_now = sanitize_finite(now_sec, 0.0)
        ext_active = (
            self.last_external_cmd_sec is not None
            and (t_now - self.last_external_cmd_sec) <= float(self.config.external_cmd_timeout_sec)
            and (t_now - self.last_external_cmd_sec) >= -1.0e-3
        )
        ibvs_active = (
            self.config.enable_ibvs
            and self.ibvs_target_pan_rad is not None
            and self.last_ibvs_update_sec is not None
            and (t_now - self.last_ibvs_update_sec) <= float(self.config.ibvs_target_timeout_sec)
            and (t_now - self.last_ibvs_update_sec) >= -1.0e-3
        )

        if self.mission_state in ("CAPTURE_VS", "BLIND_SCOOP", "IACO_STAGE2_COLLECT"):
            self.reset_ibvs()
            self._sweep_dwell_start_sec = None
            self.active_mode = PAN_MODE_EXTERNAL
            return (0.0, PAN_MODE_EXTERNAL)

        if self.mission_state == STATE_SCAN_360 and ext_active:
            self.reset_ibvs()
            self.active_mode = PAN_MODE_EXTERNAL
            return (self.external_pan_cmd_rad, PAN_MODE_EXTERNAL)

        if ibvs_active and self.ibvs_target_pan_rad is not None:
            self._sweep_dwell_start_sec = None
            self.active_mode = PAN_MODE_IBVS
            return (self.ibvs_target_pan_rad, PAN_MODE_IBVS)

        if self.ibvs_target_pan_rad is not None:
            self.reset_ibvs()

        if ext_active:
            self._sweep_dwell_start_sec = None
            self.active_mode = PAN_MODE_EXTERNAL
            return (self.external_pan_cmd_rad, PAN_MODE_EXTERNAL)

        sweep_target = self._step_standalone_sweep(t_now, current_pan_rad, is_pan_moving)
        self.active_mode = PAN_MODE_SWEEP
        return (sweep_target, PAN_MODE_SWEEP)
