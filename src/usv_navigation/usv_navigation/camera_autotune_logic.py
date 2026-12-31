#!/usr/bin/env python3
"""
Lõi phân tích & tự động tinh chỉnh thông số Camera AI + Cảm biến USV theo chu trình:
  MEASURE -> IDENTIFY -> FIX -> VERIFY -> GUARD.

Chỉ sửa các khóa thực sự tồn tại trong config.yaml của robot_trash_2 trong biên an toàn,
có sao lưu tự động trước khi chỉnh và hoàn tác nếu vòng kiểm chứng kế tiếp kém hơn.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
import math
from pathlib import Path
import shutil
from typing import Any, Dict, List, Optional, Sequence, Tuple


@dataclass
class SoakMetrics:
    round_idx: int
    duration_sec: float
    env_count: int = 0
    env_hz: float = 0.0
    env_dt_p50_ms: float = 0.0
    env_dt_p95_ms: float = 0.0
    env_max_gap_s: float = 0.0
    status_counts: Dict[int, int] = field(default_factory=dict)
    objects_total: int = 0
    objects_range_valid: int = 0
    invalid_reasons: Dict[str, int] = field(default_factory=dict)
    shorelines_total: int = 0
    shorelines_mask_valid: int = 0
    mount_hz: float = 0.0
    imu_hz: float = 0.0
    obstacles_hz: float = 0.0
    gps_fix_ok: bool = False
    motor_armed_samples: int = 0
    motor_bridge_samples: int = 0
    cpu_temp_avg_c: float = 0.0
    cpu_temp_max_c: float = 0.0
    throttled_mask: int = 0

    @property
    def running_ratio(self) -> float:
        total = sum(self.status_counts.values())
        return (self.status_counts.get(1, 0) / total) if total > 0 else 0.0

    @property
    def fault_ratio(self) -> float:
        total = sum(self.status_counts.values())
        return (self.status_counts.get(3, 0) / total) if total > 0 else 0.0

    @property
    def range_valid_ratio(self) -> float:
        return (self.objects_range_valid / self.objects_total) if self.objects_total > 0 else 1.0

    @property
    def mask_valid_ratio(self) -> float:
        return (self.shorelines_mask_valid / self.shorelines_total) if self.shorelines_total > 0 else 1.0

    def to_dict(self) -> Dict[str, Any]:
        d = asdict(self)
        d["running_ratio"] = round(self.running_ratio, 4)
        d["fault_ratio"] = round(self.fault_ratio, 4)
        d["range_valid_ratio"] = round(self.range_valid_ratio, 4)
        d["mask_valid_ratio"] = round(self.mask_valid_ratio, 4)
        return d


@dataclass
class TuningDecision:
    passed: bool
    score: float
    bottlenecks: List[str] = field(default_factory=list)
    config_patches: Dict[str, Any] = field(default_factory=dict)
    bridge_recommendations: List[str] = field(default_factory=list)
    summary_vi: str = ""

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


def compute_percentiles_ms(intervals_sec: Sequence[float]) -> Tuple[float, float, float]:
    """Trả về (p50_ms, p95_ms, max_gap_s) từ danh sách khoảng thời gian giữa các bản tin."""
    valid = sorted(x for x in intervals_sec if math.isfinite(x) and x > 0.0)
    if not valid:
        return 0.0, 0.0, 0.0
    n = len(valid)
    p50 = valid[min(n - 1, int(round(0.50 * (n - 1))))] * 1000.0
    p95 = valid[min(n - 1, int(round(0.95 * (n - 1))))] * 1000.0
    return round(p50, 1), round(p95, 1), round(valid[-1], 3)


def _get_nested(cfg: Dict[str, Any], dot_key: str, default: Any = None) -> Any:
    cur: Any = cfg
    for part in dot_key.split("."):
        if not isinstance(cur, dict) or part not in cur:
            return default
        cur = cur[part]
    return cur


def set_nested(cfg: Dict[str, Any], dot_key: str, value: Any) -> None:
    cur = cfg
    parts = dot_key.split(".")
    for part in parts[:-1]:
        if part not in cur or not isinstance(cur[part], dict):
            cur[part] = {}
        cur = cur[part]
    cur[parts[-1]] = value


def compute_health_score(m: SoakMetrics) -> float:
    """Chấm điểm tổng hợp [0..100] để so sánh giữa các vòng tinh chỉnh."""
    score = 0.0
    # 1. Tốc độ & độ mượt /usv/env_state (40 điểm)
    score += min(25.0, (m.env_hz / 6.0) * 25.0)
    if m.env_dt_p95_ms > 0:
        p95_score = max(0.0, min(15.0, 15.0 * (1.0 - max(0.0, m.env_dt_p95_ms - 150.0) / 450.0)))
        score += p95_score
    # 2. Tỷ lệ RUNNING & không FAULT (20 điểm)
    score += 15.0 * m.running_ratio
    score += 5.0 * max(0.0, 1.0 - m.fault_ratio * 5.0)
    # 3. Cảm biến phụ trợ: Mount, IMU, Obstacles (20 điểm)
    score += 7.0 * min(1.0, m.mount_hz / 45.0)
    score += 7.0 * min(1.0, m.imu_hz / 45.0)
    score += 6.0 * min(1.0, m.obstacles_hz / 9.0)
    # 4. Nhiệt độ & ổn định phần cứng (10 điểm) — chỉ kiểm tra bit throttle đang kích hoạt (lower 4 bits)
    active_throttle = (m.throttled_mask & 0xF) != 0
    if not active_throttle and m.cpu_temp_max_c < 78.0:
        score += 10.0
    elif not active_throttle and m.cpu_temp_max_c < 81.0:
        score += 5.0
    # 5. Chất lượng đo đạc vật thể & mặt nước (10 điểm)
    score += 5.0 * m.range_valid_ratio
    score += 5.0 * m.mask_valid_ratio
    # Phạt nặng nếu vi phạm khóa động cơ
    if m.motor_armed_samples > 0:
        score = 0.0
    return round(min(100.0, max(0.0, score)), 1)


def evaluate_and_tune(
    metrics: SoakMetrics,
    current_cfg: Dict[str, Any],
    *,
    has_ncnn_416: bool = False,
    target_min_hz: float = 4.5,
    max_p95_ms: float = 340.0,
) -> TuningDecision:
    """Chẩn đoán nút thắt từ dữ liệu đo thật và đề xuất bản vá config.yaml an toàn."""
    bottlenecks: List[str] = []
    patches: Dict[str, Any] = {}
    bridge_recs: List[str] = []

    if metrics.motor_armed_samples > 0:
        bottlenecks.append(
            f"AN TOÀN: Phát hiện {metrics.motor_armed_samples} mẫu ARM trong chế độ khóa động cơ!"
        )

    if metrics.env_count == 0:
        bottlenecks.append("KHÔNG nhận được bản tin /usv/env_state nào (kiểm tra usv_ai_node / Pi Camera CSI).")
        return TuningDecision(
            passed=False,
            score=0.0,
            bottlenecks=bottlenecks,
            config_patches={},
            bridge_recommendations=["Kiểm tra log usv_ai_node và kết nối cáp CSI Pi Camera."],
            summary_vi="Chưa nhận được dữ liệu từ Camera AI (/usv/env_state = 0 Hz).",
        )

    # Kiểm tra các cảm biến khác
    if metrics.mount_hz < 35.0:
        bottlenecks.append(f"/usv/camera_mount_state thấp ({metrics.mount_hz:.1f} Hz < 35 Hz).")
    if metrics.imu_hz < 35.0:
        bottlenecks.append(f"/usv/imu/data thấp ({metrics.imu_hz:.1f} Hz < 35 Hz — kiểm tra UART STM32).")
    if metrics.obstacles_hz < 7.0:
        bottlenecks.append(f"/camera_obstacles thấp ({metrics.obstacles_hz:.1f} Hz < 7 Hz).")

    # 1. Bảo vệ nhiệt độ Pi 5 (ưu tiên cao nhất để chạy bền 20 phút; chỉ xét bit throttle hiện hành & 0xF)
    active_throttle = (metrics.throttled_mask & 0xF) != 0
    hot = (metrics.cpu_temp_max_c >= 78.0) or active_throttle
    if hot:
        bottlenecks.append(
            f"Nhiệt độ Pi 5 cao (đỉnh {metrics.cpu_temp_max_c:.1f}°C, throttled=0x{metrics.throttled_mask:x})."
        )
        if int(_get_nested(current_cfg, "model.num_threads", 2)) > 2:
            patches["model.num_threads"] = 2
        if int(_get_nested(current_cfg, "water_seg.num_threads", 2)) > 1:
            patches["water_seg.num_threads"] = 1
        if bool(_get_nested(current_cfg, "model.water_roi_zoom", False)):
            patches["model.water_roi_zoom"] = False
        if bool(_get_nested(current_cfg, "model.always_water_zoom", False)):
            patches["model.always_water_zoom"] = False
        if bool(_get_nested(current_cfg, "model.clahe_boost", False)):
            patches["model.clahe_boost"] = False

    # 2. Nút thắt tốc độ / độ trễ /usv/env_state
    slow_hz = metrics.env_hz < target_min_hz
    slow_p95 = metrics.env_dt_p95_ms > max_p95_ms
    if slow_hz or slow_p95:
        bottlenecks.append(
            f"Nhịp Camera AI chậm: {metrics.env_hz:.2f} Hz (P95={metrics.env_dt_p95_ms:.0f} ms, max_gap={metrics.env_max_gap_s:.2f}s)."
        )
        if bool(_get_nested(current_cfg, "model.water_roi_zoom", False)):
            patches["model.water_roi_zoom"] = False
        if bool(_get_nested(current_cfg, "model.always_water_zoom", False)):
            patches["model.always_water_zoom"] = False
        if bool(_get_nested(current_cfg, "model.clahe_boost", False)):
            patches["model.clahe_boost"] = False

        cur_imgsz = int(_get_nested(current_cfg, "model.imgsz", 640))
        if has_ncnn_416 and cur_imgsz > 416:
            patches["model.default_path"] = str(
                _get_nested(current_cfg, "model.ncnn_416_path", "models/yolo26n_416_ncnn_model")
            )
            patches["model.imgsz"] = 416
        elif not hot:
            cur_threads = int(_get_nested(current_cfg, "model.num_threads", 2))
            if cur_threads < 3:
                patches["model.num_threads"] = 3

        cur_max_age = float(_get_nested(current_cfg, "ros2.max_capture_age_sec", 0.35))
        if metrics.env_dt_p95_ms > cur_max_age * 1000.0 and cur_max_age < 0.50:
            new_age = min(0.50, round((metrics.env_dt_p95_ms / 1000.0) + 0.08, 2))
            if new_age > cur_max_age:
                patches["ros2.max_capture_age_sec"] = new_age
                bridge_recs.append(
                    f"Đồng bộ camera_pan_bridge max_stale_age_sec={new_age:.2f}s cho khớp độ trễ thực tế."
                )

    # 3. Cờ DEGRADED do ngưỡng degraded_fps_threshold đặt quá cao (10 Hz) so với tốc độ thật trên Pi 5
    if metrics.fault_ratio > 0.0:
        bottlenecks.append(f"Có {metrics.fault_ratio*100:.1f}% bản tin STATUS_FAULT.")
    if metrics.running_ratio < 0.80 and metrics.env_hz >= 2.2:
        cur_deg_fps = float(_get_nested(current_cfg, "ros2.degraded_fps_threshold", 10.0))
        target_deg_fps = max(2.0, round(metrics.env_hz * 0.75, 1))
        if cur_deg_fps > target_deg_fps + 0.3:
            bottlenecks.append(
                f"Tỷ lệ RUNNING thấp ({metrics.running_ratio*100:.1f}%) do degraded_fps_threshold={cur_deg_fps:.1f} > FPS thực ({metrics.env_hz:.2f})."
            )
            patches["ros2.degraded_fps_threshold"] = target_deg_fps

    # 4. Lệch đồng bộ cổ xoay / IMU (MOUNT_STALE)
    mount_stale_cnt = metrics.invalid_reasons.get("MOUNT_STALE", 0)
    if metrics.objects_total >= 5 and (mount_stale_cnt / metrics.objects_total) > 0.10:
        bottlenecks.append(
            f"Nhiều vật thể bị MOUNT_STALE ({mount_stale_cnt}/{metrics.objects_total})."
        )
        cur_mt = float(_get_nested(current_cfg, "ros2.mount_timeout_sec", 0.30))
        if cur_mt < 0.45:
            patches["ros2.mount_timeout_sec"] = 0.45

    # 5. Độ ổn định mặt nạ nước
    if metrics.shorelines_total >= 10 and metrics.mask_valid_ratio < 0.50:
        bottlenecks.append(
            f"Mặt nạ nước chưa ổn định (mask_valid={metrics.mask_valid_ratio*100:.1f}%)."
        )
        cur_min_water = float(_get_nested(current_cfg, "water_seg.min_water_area_ratio", 0.05))
        if cur_min_water > 0.03:
            patches["water_seg.min_water_area_ratio"] = 0.03

    # 6. Cảnh báo chưa hiệu chuẩn pitch
    if not bool(_get_nested(current_cfg, "camera.pitch_calibrated", False)):
        bridge_recs.append(
            "camera.pitch_calibrated=false: sau khi cố định góc servo dọc S1 hãy chạy calibrate_camera.py --mode pitch."
        )

    score = compute_health_score(metrics)
    passed = (
        metrics.motor_armed_samples == 0
        and metrics.env_hz >= target_min_hz
        and metrics.env_dt_p95_ms <= max_p95_ms
        and metrics.env_max_gap_s < 1.2
        and metrics.running_ratio >= 0.80
        and metrics.fault_ratio == 0.0
        and metrics.mount_hz >= 35.0
        and metrics.imu_hz >= 35.0
        and metrics.obstacles_hz >= 7.0
        and not hot
    )

    if passed:
        summary = (
            f"ĐẠT CHUẨN MƯỢT MÀ (điểm {score}/100): AI={metrics.env_hz:.2f} Hz "
            f"(P95={metrics.env_dt_p95_ms:.0f} ms), RUNNING={metrics.running_ratio*100:.1f}%, "
            f"Mount={metrics.mount_hz:.1f} Hz, IMU={metrics.imu_hz:.1f} Hz, CPU max={metrics.cpu_temp_max_c:.1f}°C."
        )
    else:
        summary = (
            f"CHƯA ĐẠT (điểm {score}/100): AI={metrics.env_hz:.2f} Hz "
            f"(P95={metrics.env_dt_p95_ms:.0f} ms), RUNNING={metrics.running_ratio*100:.1f}%, "
            f"đề xuất chỉnh {len(patches)} thông số."
        )

    return TuningDecision(
        passed=passed,
        score=score,
        bottlenecks=bottlenecks,
        config_patches=patches,
        bridge_recommendations=bridge_recs,
        summary_vi=summary,
    )


def apply_yaml_patches(
    cfg_path: Path,
    patches: Dict[str, Any],
    backup_dir: Path,
    round_idx: int,
) -> Optional[Path]:
    """Sao lưu config.yaml và ghi bản vá an toàn. Trả về đường dẫn file backup của vòng này."""
    import yaml  # type: ignore[import-not-found]

    if not patches:
        return None
    backup_dir.mkdir(parents=True, exist_ok=True)
    orig_bak = backup_dir / "config.yaml.orig"
    if not orig_bak.exists():
        shutil.copy2(cfg_path, orig_bak)
    round_bak = backup_dir / f"config.yaml.before_round_{round_idx}"
    shutil.copy2(cfg_path, round_bak)

    data = yaml.safe_load(cfg_path.read_text(encoding="utf-8")) or {}
    for k, v in patches.items():
        set_nested(data, k, v)
    cfg_path.write_text(yaml.safe_dump(data, sort_keys=False, allow_unicode=True), encoding="utf-8")
    return round_bak
