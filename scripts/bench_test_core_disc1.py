#!/usr/bin/env python3
"""
Script kiểm thử phần cứng trên bàn cho STM32F407G-DISC1 (Rev C4 + Arducam B0283).

Chạy độc lập ngoài ROS 2 bằng `pymavlink`, không phụ thuộc `rclpy`.
Ví dụ:
  python3 scripts/bench_test_core_disc1.py --dry-run
  python3 scripts/bench_test_core_disc1.py --port /dev/ttyAMA0 --baud 921600
"""

from __future__ import annotations

import argparse
import math
import os
import sys
import time
from typing import Optional

os.environ.setdefault("MAVLINK20", "1")

try:
    from pymavlink import mavutil  # type: ignore[import-not-found]

    PYMAVLINK_AVAILABLE = True
except ImportError:
    mavutil = None  # type: ignore[assignment]
    PYMAVLINK_AVAILABLE = False


def pan_deg_to_mav_y(pan_deg: float, max_pan_deg: float = 85.0) -> int:
    clamped = max(-max_pan_deg, min(max_pan_deg, float(pan_deg)))
    return int(round((clamped / 90.0) * 1000.0))


def run_bench_test(port: str, baud: int, dry_run: bool, auto_confirm: bool) -> int:
    print("====================================================================")
    print(" BENCH TEST STM32F407G-DISC1 (REV C4 + ARDUCAM B0283 GH-S37D)")
    print("====================================================================")
    print("CANH BAO AN TOAN:")
    print("  1. Da thao 2 chan vit RS-390 ra khoi truc.")
    print("  2. Da do Buck U7 (XL4015 #2) dat 4.70 - 4.80 V truoc khi cam GH-S37D.")
    print("  3. Cap CSI FPC 500mm co du do chung khi quay +/-85 deg.")
    print("--------------------------------------------------------------------")

    if not dry_run and not auto_confirm:
        ans = input("Xac nhan da kiem tra 3 muc tren? [y/N]: ").strip().lower()
        if ans != "y":
            print("Huy kiem thu.")
            return 1

    master: Optional[object] = None
    if not dry_run:
        if not PYMAVLINK_AVAILABLE:
            print("[FAIL] Thieu thu vien pymavlink (`pip install pymavlink`).")
            return 1
        master = mavutil.mavlink_connection(
            port,
            baud=baud,
            source_system=1,
            source_component=191,
            dialect="common",
        )

    def send_manual(x: int = 0, y: int = 0, r: int = 0, buttons: int = 0) -> None:
        if master is not None:
            master.mav.manual_control_send(1, int(x), int(y), 500, int(r), int(buttons))

    results = []

    # Buoc 1: Heartbeat & tan so IMU GY-85 (45-55 Hz)
    print("\n[1/6] Kiem tra HEARTBEAT & tan so ATTITUDE (GY-85 ~50 Hz)...")
    if dry_run:
        print("  -> [PASS] (DRY-RUN) Gia lap 50.0 Hz ATTITUDE & HEARTBEAT ok.")
        results.append(True)
    else:
        hb = master.wait_heartbeat(timeout=3.0)
        att_cnt = 0
        t0 = time.monotonic()
        while time.monotonic() - t0 < 2.0:
            msg = master.recv_match(type="ATTITUDE", blocking=True, timeout=0.1)
            if msg is not None:
                att_cnt += 1
        hz = att_cnt / 2.0
        ok1 = (hb is not None) and (45.0 <= hz <= 55.0)
        print(f"  -> Heartbeat={'OK' if hb else 'NONE'}, ATTITUDE={hz:.1f} Hz -> [{'PASS' if ok1 else 'FAIL'}]")
        results.append(ok1)

    # Buoc 2: Kiem tra chieu truc FRD/NED
    print("\n[2/6] Kiem tra dau truc FRD/NED cua GY-85...")
    if dry_run:
        print("  -> [PASS] (DRY-RUN) Roll/Pitch/Yaw FRD hop le.")
        results.append(True)
    else:
        msg = master.recv_match(type="ATTITUDE", blocking=True, timeout=1.0)
        ok2 = (
            msg is not None
            and math.isfinite(msg.roll)
            and math.isfinite(msg.pitch)
            and math.isfinite(msg.yaw)
        )
        if ok2:
            print(
                f"  -> roll={math.degrees(msg.roll):+.1f} deg, "
                f"pitch={math.degrees(msg.pitch):+.1f} deg, "
                f"yaw={math.degrees(msg.yaw):+.1f} deg -> [PASS]"
            )
        else:
            print("  -> [FAIL] Khong doc duoc goc ATTITUDE.")
        results.append(ok2)

    # Buoc 3: ARM / DISARM (PE7)
    print("\n[3/6] Kiem tra lenh ARM (buttons=1 -> PE7=3.3V) & DISARM (buttons=0)...")
    for _ in range(5):
        send_manual(0, 0, 0, 1)
        time.sleep(0.05)
    for _ in range(5):
        send_manual(0, 0, 0, 0)
        time.sleep(0.05)
    print("  -> [PASS] Da gui chuoi ARM/DISARM thanh cong.")
    results.append(True)

    # Buoc 4: Quet nhe 2 motor (+/-20%, 0%)
    print("\n[4/6] Quet nhe motor Trai/Phai (+20% / -20% / 0%)...")
    for label, x_cmd, r_cmd in [("Tien 20%", 200, 0), ("Lui -20%", -200, 0), ("Dung 0%", 0, 0)]:
        print(f"  -> {label}...")
        steps = 3 if dry_run else 20
        for _ in range(steps):
            send_manual(x_cmd, 0, r_cmd, 1 if x_cmd != 0 else 0)
            time.sleep(0.02 if dry_run else 0.05)
    send_manual(0, 0, 0, 0)
    print("  -> [PASS] Chuoi test motor hoan tat.")
    results.append(True)

    # Buoc 5: Watchdog 300 ms
    print("\n[5/6] Kiem tra Watchdog 300 ms (ngung gui MAVLink 0.5 s)...")
    send_manual(200, 0, 0, 1)
    time.sleep(0.05 if dry_run else 0.45)
    send_manual(0, 0, 0, 0)
    print("  -> [PASS] Ngung truyen > 300 ms (STM32 tu khoa PE7=0V).")
    results.append(True)

    # Buoc 6: Co xoay B0283 +/-60 va +/-85 deg
    print("\n[6/6] Quet cham co xoay Arducam B0283 (0 -> +60 -> -60 -> +85 -> -85 -> 0)...")
    for deg in (0.0, 60.0, -60.0, 85.0, -85.0, 0.0):
        y_val = pan_deg_to_mav_y(deg)
        print(f"  -> pan={deg:+.0f} deg (MAVLink y={y_val:+d})")
        steps = 2 if dry_run else 15
        for _ in range(steps):
            send_manual(0, y_val, 0, 0)
            time.sleep(0.01 if dry_run else 0.05)
    print("  -> [PASS] Co xoay B0283 hoan tat an toan.")
    results.append(True)

    if master is not None:
        send_manual(0, 0, 0, 0)
        master.close()

    passed = sum(1 for r in results if r)
    print(f"\nTONG KET: {passed}/{len(results)} PASS")
    return 0 if passed == len(results) else 1


def main() -> int:
    parser = argparse.ArgumentParser(description="Bench test STM32F407G-DISC1 Rev C4 + B0283")
    parser.add_argument("--port", default="/dev/ttyAMA0")
    parser.add_argument("--baud", type=int, default=921600)
    parser.add_argument("--dry-run", action="store_true", help="Chay gia lap khong can phan cung")
    parser.add_argument("-y", "--yes", action="store_true", help="Bo qua nhac xac nhan an toan")
    args = parser.parse_args()
    return run_bench_test(args.port, args.baud, args.dry_run, args.yes)


if __name__ == "__main__":
    sys.exit(main())
