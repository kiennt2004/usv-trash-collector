"""Unit tests thuần Python cho `gps_nmea_node` và `gps_web_map_node` (ZERO numpy)."""

from __future__ import annotations

import ast
import json
import math
from pathlib import Path

from usv_navigation.gps_nmea_node import (
    NmeaParserCore,
    dry_run_gps_point,
    parse_nmea_latlon,
    verify_nmea_checksum,
)
from usv_navigation.gps_web_map_node import TrackerState, haversine_m

PKG_SRC = Path(__file__).resolve().parent.parent / "usv_navigation"


def _with_checksum(body: str) -> str:
    cs = 0
    for ch in body:
        cs ^= ord(ch)
    return f"${body}*{cs:02X}"


def test_zero_numpy_in_gps_modules() -> None:
    for fname in ("gps_nmea_node.py", "gps_web_map_node.py"):
        tree = ast.parse((PKG_SRC / fname).read_text(encoding="utf-8"))
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                assert all(a.name.split(".")[0] != "numpy" for a in node.names)
            elif isinstance(node, ast.ImportFrom) and node.module:
                assert node.module.split(".")[0] != "numpy"


def test_nmea_checksum_and_latlon_conversion() -> None:
    good = _with_checksum("GNGGA,123519,2100.2580,N,10550.6040,E,1,10,0.9,12.5,M,0.0,M,,")
    assert verify_nmea_checksum(good) is True
    assert verify_nmea_checksum(good[:-1] + ("0" if good[-1] != "0" else "1")) is False
    assert verify_nmea_checksum("not_nmea") is False

    lat_n = parse_nmea_latlon("2100.2580", "N")
    lon_e = parse_nmea_latlon("10550.6040", "E")
    lat_s = parse_nmea_latlon("2100.2580", "S")
    assert lat_n is not None and math.isclose(lat_n, 21.0 + 0.2580 / 60.0, abs_tol=1e-7)
    assert lon_e is not None and math.isclose(lon_e, 105.0 + 50.6040 / 60.0, abs_tol=1e-7)
    assert lat_s is not None and math.isclose(lat_s, -lat_n, abs_tol=1e-9)
    assert parse_nmea_latlon("2199.0000", "N") is None  # phút >= 60 phải bị từ chối


def test_nmea_parser_gga_rmc_gsa_and_corrupt_lines() -> None:
    p = NmeaParserCore()
    gga = _with_checksum("GNGGA,080000.00,2100.2580,N,10550.6040,E,1,12,0.8,14.2,M,0.0,M,,")
    rmc = _with_checksum("GNRMC,080000.00,A,2100.2580,N,10550.6040,E,2.0,90.5,251226,,,A")
    gsa = _with_checksum("GNGSA,A,3,01,02,03,04,,,,,,,,,1.5,0.8,1.2")

    assert p.feed_line(gga, now_sec=10.0) == "GGA"
    assert p.feed_line(rmc, now_sec=10.1) == "RMC"
    assert p.feed_line(gsa, now_sec=10.2) == "GSA"
    assert p.feed_line("$BAD*00", now_sec=10.3) is None

    st = p.state
    assert st.has_fix is True
    assert st.fix_type_label == "3D_FIX"
    assert st.satellites == 12
    assert math.isclose(st.hdop, 0.8, abs_tol=1e-6)
    assert math.isclose(st.speed_mps, 2.0 * 0.514444, abs_tol=1e-4)
    assert math.isclose(st.course_deg, 90.5, abs_tol=1e-4)
    assert st.horizontal_variance_m2(2.5) < 5.0
    assert p.valid_sentences == 3 and p.invalid_sentences == 1


def test_dry_run_loop_and_web_tracker_export() -> None:
    lat1, lon1, s1, c1 = dry_run_gps_point(0.0)
    lat2, lon2, s2, c2 = dry_run_gps_point(5.0)
    assert math.isfinite(lat1) and math.isfinite(lon1) and s1 > 0.0 and 0.0 <= c1 < 360.0
    assert haversine_m(lat1, lon1, lat2, lon2) > 2.0 and s2 > 0.0 and 0.0 <= c2 < 360.0

    tr = TrackerState()
    tr.append_fix(lat1, lon1, 100.0)
    tr.append_fix(lat1, lon1, 100.5)  # trùng vị trí (<0.20m) phải bỏ qua
    tr.append_fix(lat2, lon2, 105.0)
    snap = tr.snapshot()
    assert len(snap["track"]) == 2
    assert snap["distance_m"] > 2.0

    csv_txt = tr.to_csv()
    assert csv_txt.startswith("timestamp_s,lat,lon\n")
    gj = json.loads(tr.to_geojson())
    assert gj["features"][0]["geometry"]["type"] == "LineString"
    assert len(gj["features"][0]["geometry"]["coordinates"]) == 2

    tr.clear()
    assert tr.snapshot()["track"] == [] and tr.snapshot()["distance_m"] == 0.0
