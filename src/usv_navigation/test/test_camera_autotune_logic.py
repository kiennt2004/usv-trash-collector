"""Unit tests cho lõi kiểm thử bền bỉ & tự động tinh chỉnh Camera AI (camera_autotune_logic.py)."""

from __future__ import annotations

from pathlib import Path
import yaml

from usv_navigation.camera_autotune_logic import (
    SoakMetrics,
    apply_yaml_patches,
    compute_percentiles_ms,
    evaluate_and_tune,
)


def _base_cfg() -> dict:
    return {
        "model": {
            "default_path": "auto",
            "ncnn_640_path": "models/yolo26n_640_ncnn_model",
            "ncnn_416_path": "models/yolo26n_416_ncnn_model",
            "imgsz": 640,
            "num_threads": 2,
            "water_roi_zoom": True,
            "always_water_zoom": False,
            "clahe_boost": True,
        },
        "camera": {"pitch_calibrated": False},
        "water_seg": {"num_threads": 2, "min_water_area_ratio": 0.05},
        "ros2": {
            "max_capture_age_sec": 0.35,
            "mount_timeout_sec": 0.30,
            "degraded_fps_threshold": 10.0,
        },
    }


def test_percentiles_and_smooth_pass() -> None:
    p50, p95, mx = compute_percentiles_ms([0.12, 0.14, 0.15, 0.16, 0.18, 0.22])
    assert 140.0 <= p50 <= 160.0
    assert p95 >= 180.0
    assert mx == 0.22

    m = SoakMetrics(
        round_idx=1,
        duration_sec=180.0,
        env_count=1080,
        env_hz=6.0,
        env_dt_p50_ms=165.0,
        env_dt_p95_ms=210.0,
        env_max_gap_s=0.35,
        status_counts={1: 1050, 2: 30},
        objects_total=50,
        objects_range_valid=48,
        shorelines_total=100,
        shorelines_mask_valid=95,
        mount_hz=50.0,
        imu_hz=50.0,
        obstacles_hz=10.0,
        motor_armed_samples=0,
        motor_bridge_samples=180,
        cpu_temp_avg_c=68.0,
        cpu_temp_max_c=72.0,
        throttled_mask=0,
    )
    dec = evaluate_and_tune(m, _base_cfg(), has_ncnn_416=False)
    assert dec.passed is True
    assert dec.score >= 85.0
    assert dec.config_patches == {}


def test_slow_ai_triggers_speed_and_degraded_patches() -> None:
    m = SoakMetrics(
        round_idx=1,
        duration_sec=180.0,
        env_count=510,
        env_hz=2.83,
        env_dt_p50_ms=340.0,
        env_dt_p95_ms=420.0,
        env_max_gap_s=0.90,
        status_counts={1: 100, 2: 410},
        objects_total=20,
        objects_range_valid=10,
        invalid_reasons={"MOUNT_STALE": 8},
        mount_hz=49.5,
        imu_hz=49.8,
        obstacles_hz=9.8,
        cpu_temp_avg_c=70.0,
        cpu_temp_max_c=73.0,
        throttled_mask=0,
    )
    dec = evaluate_and_tune(m, _base_cfg(), has_ncnn_416=True)
    assert dec.passed is False
    assert dec.config_patches["model.water_roi_zoom"] is False
    assert dec.config_patches["model.imgsz"] == 416
    assert dec.config_patches["ros2.mount_timeout_sec"] == 0.45
    assert dec.config_patches["ros2.max_capture_age_sec"] == 0.50
    assert dec.config_patches["ros2.degraded_fps_threshold"] < 10.0


def test_thermal_guard_and_motor_safety_violation() -> None:
    m = SoakMetrics(
        round_idx=2,
        duration_sec=180.0,
        env_count=900,
        env_hz=5.0,
        env_dt_p50_ms=200.0,
        env_dt_p95_ms=250.0,
        env_max_gap_s=0.4,
        status_counts={1: 900},
        mount_hz=50.0,
        imu_hz=50.0,
        obstacles_hz=10.0,
        motor_armed_samples=1,
        cpu_temp_avg_c=78.5,
        cpu_temp_max_c=81.2,
        throttled_mask=0x50000,
    )
    cfg = _base_cfg()
    cfg["model"]["num_threads"] = 4
    dec = evaluate_and_tune(m, cfg)
    assert dec.passed is False
    assert dec.score == 0.0
    assert dec.config_patches["model.num_threads"] == 2
    assert dec.config_patches["water_seg.num_threads"] == 1


def test_apply_yaml_patches_creates_backups(tmp_path: Path) -> None:
    cfg_file = tmp_path / "config.yaml"
    cfg_file.write_text(yaml.safe_dump(_base_cfg(), sort_keys=False), encoding="utf-8")
    bak_dir = tmp_path / "bak"

    bak = apply_yaml_patches(cfg_file, {"model.num_threads": 3, "ros2.mount_timeout_sec": 0.45}, bak_dir, round_idx=1)
    assert bak is not None and bak.is_file()
    assert (bak_dir / "config.yaml.orig").is_file()

    updated = yaml.safe_load(cfg_file.read_text(encoding="utf-8"))
    assert updated["model"]["num_threads"] == 3
    assert updated["ros2"]["mount_timeout_sec"] == 0.45
