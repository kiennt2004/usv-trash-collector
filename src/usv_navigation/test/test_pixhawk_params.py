"""Unit tests cho lõi đối chiếu tham số ArduRover (không cần phần cứng)."""

from __future__ import annotations

from pathlib import Path

import pytest

from usv_navigation.pixhawk_params import (
    STATUS_MISMATCH,
    STATUS_MISSING,
    STATUS_OK,
    compare_params,
    format_report,
    parse_parm_file,
    parse_parm_text,
)

PARM = Path(__file__).resolve().parent.parent / "config" / "ardurover_usv.parm"


def test_parse_handles_comments_commas_and_spaces() -> None:
    p = parse_parm_text("# c\nfoo,1\nBar 2.5  # tail\n\n")
    assert p == {"FOO": 1.0, "BAR": 2.5}


@pytest.mark.parametrize("bad", ["ONLY_NAME", "A,B", "A,1,2", "X,nan"])
def test_parse_rejects_malformed(bad: str) -> None:
    with pytest.raises(ValueError):
        parse_parm_text(bad)


def test_shipped_parm_file_matches_guide_invariants() -> None:
    p = parse_parm_file(PARM)
    assert p["SERIAL2_PROTOCOL"] == 2 and p["SERIAL2_BAUD"] == 921
    assert p["SERVO1_FUNCTION"] == 73 and p["SERVO3_FUNCTION"] == 74
    assert p["ARMING_CHECK"] == 1 and p["BRD_SER2_RTSCTS"] == 0
    assert p["FRAME_CLASS"] == 2
    # watchdog của Pixhawk phải chặt hơn hoặc bằng timeout lệnh vận tốc trong guide
    assert p["GUID_TIMEOUT"] <= 1.0
    assert p["SYSID_MYGCS"] == 1


def test_compare_reports_ok_mismatch_and_missing() -> None:
    rows = compare_params(
        {"A": 1.0, "B": 2.0, "C": 3.0},
        {"A": 1.0, "B": 5.0, "C": None},
    )
    status = {r[0]: r[1] for r in rows}
    assert status == {"A": STATUS_OK, "B": STATUS_MISMATCH, "C": STATUS_MISSING}
    report = format_report(rows)
    assert "2 lệch/thiếu" in report and "MISMATCH" in report


def test_compare_tolerates_float32_rounding() -> None:
    rows = compare_params({"CRUISE_SPEED": 0.8}, {"CRUISE_SPEED": 0.800000011920929})
    assert rows[0][1] == STATUS_OK
