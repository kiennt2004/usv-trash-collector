"""
Đối chiếu tham số ArduRover trên Pixhawk 6C với file chuẩn `config/ardurover_usv.parm`.

Lõi Python thuần (parse + so sánh) kiểm thử được không cần phần cứng; chỉ phần đọc thiết bị
mới import `pymavlink` (lazy). Cách dùng trên Pi 5 / WSL2:

    python3 -m usv_navigation.pixhawk_params --device /dev/ttyAMA0 --baud 921600 \
        --parm /home/kien/ros2_ws/src/usv_navigation/config/ardurover_usv.parm

Mã thoát: 0 = khớp hoàn toàn; 1 = có tham số lệch/thiếu; 2 = không kết nối được.
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path
import sys
import time
from typing import Dict, List, Optional, Sequence, Tuple

STATUS_OK = "OK"
STATUS_MISMATCH = "MISMATCH"
STATUS_MISSING = "MISSING"


def parse_parm_text(text: str) -> Dict[str, float]:
    """Đọc nội dung `.parm` (`NAME,VALUE` hoặc `NAME VALUE`, `#` là chú thích)."""
    params: Dict[str, float] = {}
    for lineno, raw in enumerate(text.splitlines(), start=1):
        line = raw.split("#", 1)[0].strip()
        if not line:
            continue
        parts = line.replace(",", " ").split()
        if len(parts) != 2:
            raise ValueError(f"dòng {lineno}: cần 'NAME,VALUE', nhận '{raw.strip()}'")
        name, value = parts
        try:
            val = float(value)
        except ValueError as exc:
            raise ValueError(f"dòng {lineno}: giá trị '{value}' không phải số") from exc
        if not math.isfinite(val):
            raise ValueError(f"dòng {lineno}: giá trị không hữu hạn")
        params[name.strip().upper()] = val
    return params


def parse_parm_file(path: str | Path) -> Dict[str, float]:
    return parse_parm_text(Path(path).read_text(encoding="utf-8"))


def compare_params(
    expected: Dict[str, float],
    actual: Dict[str, Optional[float]],
    rel_tol: float = 1.0e-4,
    abs_tol: float = 1.0e-6,
) -> List[Tuple[str, str, float, Optional[float]]]:
    """Trả về danh sách `(name, status, expected, actual)` theo thứ tự tên tham số."""
    out: List[Tuple[str, str, float, Optional[float]]] = []
    for name in sorted(expected):
        exp = expected[name]
        act = actual.get(name)
        if act is None:
            out.append((name, STATUS_MISSING, exp, None))
        elif math.isclose(exp, act, rel_tol=rel_tol, abs_tol=abs_tol):
            out.append((name, STATUS_OK, exp, act))
        else:
            out.append((name, STATUS_MISMATCH, exp, act))
    return out


def read_params_from_device(
    device: str,
    baud: int,
    names: Sequence[str],
    timeout_sec: float = 3.0,
) -> Dict[str, Optional[float]]:
    """Đọc từng tham số qua MAVLink (PARAM_REQUEST_READ). Cần `pymavlink`."""
    from pymavlink import mavutil  # type: ignore[import-not-found]

    conn = mavutil.mavlink_connection(device, baud=baud)
    try:
        if conn.wait_heartbeat(timeout=timeout_sec * 2.0) is None:
            raise ConnectionError(f"Không nhận được HEARTBEAT từ {device} @ {baud}")
        result: Dict[str, Optional[float]] = {}
        for name in names:
            result[name] = None
            conn.mav.param_request_read_send(
                conn.target_system, conn.target_component, name.encode("ascii"), -1
            )
            deadline = time.monotonic() + timeout_sec
            while time.monotonic() < deadline:
                msg = conn.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
                if msg is None:
                    continue
                pid = msg.param_id
                if isinstance(pid, bytes):
                    pid = pid.decode("ascii", errors="ignore")
                if str(pid).rstrip("\x00").upper() == name:
                    result[name] = float(msg.param_value)
                    break
        return result
    finally:
        conn.close()


def format_report(rows: Sequence[Tuple[str, str, float, Optional[float]]]) -> str:
    lines = []
    for name, status, exp, act in rows:
        act_s = "-" if act is None else f"{act:g}"
        lines.append(f"[{status:8s}] {name:20s} mong đợi={exp:g}  thực tế={act_s}")
    bad = sum(1 for r in rows if r[1] != STATUS_OK)
    lines.append(f"Tổng {len(rows)} tham số, {bad} lệch/thiếu.")
    return "\n".join(lines)


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="Đối chiếu tham số ArduRover với file .parm")
    ap.add_argument("--device", required=True, help="vd. /dev/ttyAMA0 hoặc /dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--parm", required=True, help="đường dẫn file ardurover_usv.parm")
    ap.add_argument("--timeout", type=float, default=3.0)
    args = ap.parse_args(argv)

    expected = parse_parm_file(args.parm)
    try:
        actual = read_params_from_device(args.device, args.baud, sorted(expected), args.timeout)
    except ImportError:
        print("Thiếu pymavlink: chạy ./scripts/setup_mavlink_pixhawk.sh --install", file=sys.stderr)
        return 2
    except (ConnectionError, OSError) as exc:
        print(f"Không kết nối được Pixhawk: {exc}", file=sys.stderr)
        return 2

    rows = compare_params(expected, actual)
    print(format_report(rows))
    return 0 if all(r[1] == STATUS_OK for r in rows) else 1


if __name__ == "__main__":
    sys.exit(main())
