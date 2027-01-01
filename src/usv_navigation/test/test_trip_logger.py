"""Unit tests thuần Python cho `trip_logger_node` (ZERO numpy)."""

from __future__ import annotations

import ast
import csv
import json
import math
from pathlib import Path
from types import SimpleNamespace

from usv_navigation.gps_nmea_node import GpsNmeaNode
from usv_navigation.trip_logger_node import TripLoggerCore, TripLoggerNode, haversine_m


def test_zero_numpy_in_trip_logger() -> None:
    src = (
        Path(__file__).resolve().parent.parent / "usv_navigation" / "trip_logger_node.py"
    ).read_text(encoding="utf-8")
    tree = ast.parse(src)
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            assert all(a.name.split(".")[0] != "numpy" for a in node.names)
        elif isinstance(node, ast.ImportFrom) and node.module:
            assert node.module.split(".")[0] != "numpy"


def test_sim_odom_only_logging_and_summary(tmp_path: Path) -> None:
    logger = TripLoggerCore(
        log_dir=tmp_path,
        mode="sim",
        min_dist_m=0.5,
        min_interval_s=2.0,
        session_tag="test01",
    )
    assert logger.record(now_ts=100.0, odom_x_m=0.0, odom_y_m=0.0, yaw_deg=0.0, speed_mps=0.5, mission_state="CSTAR")
    # Dưới cả ngưỡng thời gian và quãng đường -> bỏ qua
    assert not logger.record(now_ts=100.5, odom_x_m=0.1, odom_y_m=0.0, speed_mps=0.5)
    # Vượt ngưỡng quãng đường (>= 0.5 m) -> ghi
    assert logger.record(now_ts=101.0, odom_x_m=1.0, odom_y_m=0.0, yaw_deg=0.0, speed_mps=0.7, mission_state="CSTAR")
    assert logger.record(now_ts=103.5, odom_x_m=1.0, odom_y_m=2.0, yaw_deg=90.0, speed_mps=0.6, mission_state="STAGE2")
    logger.close()

    with open(logger.csv_path, encoding="utf-8") as fp:
        rows = list(csv.DictReader(fp))
    assert len(rows) == 3
    assert rows[0]["mode"] == "sim"
    assert rows[2]["mission_state"] == "STAGE2"

    summary = json.loads(logger.summary_path.read_text(encoding="utf-8"))
    assert summary["points"] == 3
    assert summary["gps_points"] == 0
    assert math.isclose(summary["distance_m"], 3.0, abs_tol=0.02)
    assert math.isclose(summary["duration_s"], 3.5, abs_tol=0.1)
    assert math.isclose(summary["max_speed_mps"], 0.7, abs_tol=0.01)
    assert summary["geojson_path"] == ""


def test_real_gps_logging_and_geojson_export(tmp_path: Path) -> None:
    logger = TripLoggerCore(
        log_dir=tmp_path,
        mode="real",
        min_dist_m=0.2,
        min_interval_s=1.0,
        session_tag="test02",
    )
    assert logger.record(
        now_ts=200.0, gps_fix=True, lat=21.0285000, lon=105.8542000, sats=8, hdop=1.1, speed_mps=0.6
    )
    assert logger.record(
        now_ts=202.0, gps_fix=True, lat=21.0285900, lon=105.8542000, sats=9, hdop=1.0, speed_mps=0.8
    )
    logger.close()

    expected_m = haversine_m(21.0285000, 105.8542000, 21.0285900, 105.8542000)
    summary = json.loads(logger.summary_path.read_text(encoding="utf-8"))
    assert summary["gps_points"] == 2
    assert math.isclose(summary["distance_m"], expected_m, abs_tol=0.2)
    assert logger.geojson_path.exists()
    gj = json.loads(logger.geojson_path.read_text(encoding="utf-8"))
    assert gj["type"] == "FeatureCollection"
    assert len(gj["features"][0]["geometry"]["coordinates"]) == 2


def test_trip_logger_accepts_sats_and_disconnected_usb_gps_stays_silent() -> None:
    dummy_trip = SimpleNamespace(_sats=0, _hdop=99.9)
    TripLoggerNode._on_gps_status(
        dummy_trip, SimpleNamespace(data=json.dumps({"sats": 12, "hdop": 0.69}))
    )
    assert dummy_trip._sats == 12
    assert math.isclose(dummy_trip._hdop, 0.69, abs_tol=1e-6)

    published: list[object] = []
    dummy_gps = SimpleNamespace(
        dry_run=False,
        ser=None,
        publish_when_disconnected=False,
        fix_pub=SimpleNamespace(publish=lambda m: published.append(m)),
        status_pub=SimpleNamespace(publish=lambda m: published.append(m)),
    )
    GpsNmeaNode._publish_step(dummy_gps)
    assert published == []

    # Verify usv_stm32_real.launch.py separates enable_usb_gps and aligns 0.75s AI timeouts
    launch_src = (
        Path(__file__).resolve().parent.parent / "launch" / "usv_stm32_real.launch.py"
    ).read_text(encoding="utf-8")
    assert "DeclareLaunchArgument('enable_usb_gps', default_value='false')" in launch_src
    assert "'max_stale_age_sec': 0.75" in launch_src
    assert "'trash_obs_timeout_sec': 0.75" in launch_src
    assert "'stale_env_timeout_sec': 0.75" in launch_src
