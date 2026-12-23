#!/usr/bin/env python3
"""
Thu du lieu SCALED_IMU (10 Hz) tu STM32F407G-DISC1 (khi ENABLE_MAG_CALIB_TX = 1U)
va tinh 6 he so Hard/Soft-Iron de dan thang vao Core/Src/gy85.c.
Cach chay: python3 calibrate_mag.py --port /dev/ttyAMA0 --baud 921600 --duration 25
"""
import argparse
import os
import sys
import time

os.environ["MAVLINK20"] = "1"
from pymavlink import mavutil


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyAMA0")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--duration", type=float, default=25.0)
    args = ap.parse_args()

    print(f"[INFO] Ket noi {args.port} @ {args.baud} bps...")
    mav = mavutil.mavlink_connection(args.port, baud=args.baud, source_system=255)

    xs, ys, zs = [], [], []
    input("Dat thuyen o mep ho (xa sat thep), nhan Enter va bat dau xoay cham 360 deg + nghieng hinh so 8...")
    t0 = time.monotonic()

    try:
        while (time.monotonic() - t0) < args.duration:
            msg = mav.recv_match(type="SCALED_IMU", blocking=True, timeout=0.5)
            if msg is None:
                continue
            xs.append(float(msg.xmag))
            ys.append(float(msg.ymag))
            zs.append(float(msg.zmag))
            if len(xs) % 20 == 0:
                rem = max(0.0, args.duration - (time.monotonic() - t0))
                print(
                    f"  Da thu {len(xs):4d} mau | con lai {rem:4.1f}s | "
                    f"raw=({msg.xmag:5d}, {msg.ymag:5d}, {msg.zmag:5d})"
                )
    except KeyboardInterrupt:
        pass
    finally:
        mav.close()

    if len(xs) < 50:
        print("[FAIL] Khong du mau SCALED_IMU! Kiem tra da bat #define ENABLE_MAG_CALIB_TX 1U trong usv_core.h chua.")
        sys.exit(1)

    off_x = 0.5 * (max(xs) + min(xs))
    off_y = 0.5 * (max(ys) + min(ys))
    off_z = 0.5 * (max(zs) + min(zs))

    rad_x = 0.5 * (max(xs) - min(xs))
    rad_y = 0.5 * (max(ys) - min(ys))
    rad_z = 0.5 * (max(zs) - min(zs))
    rad_avg = (rad_x + rad_y + rad_z) / 3.0

    sc_x = rad_avg / max(1.0, rad_x)
    sc_y = rad_avg / max(1.0, rad_y)
    sc_z = rad_avg / max(1.0, rad_z)

    print("\n=== [NHANH A: Repo stm32_firmware/gy85.c (raw LSB)] ===")
    print(f"    imu->mag_offset[0] = {off_x:.2f}f;")
    print(f"    imu->mag_offset[1] = {off_y:.2f}f;")
    print(f"    imu->mag_offset[2] = {off_z:.2f}f;")
    print(f"    imu->mag_scale[0]  = {sc_x:.4f}f;")
    print(f"    imu->mag_scale[1]  = {sc_y:.4f}f;")
    print(f"    imu->mag_scale[2]  = {sc_z:.4f}f;")

    print("\n=== [NHANH B: CubeIDE usv_stm32_fw/App/Inc/usv_config.h (Gauss = milliGauss / 1000)] ===")
    print(f"#define USV_MAG_OFFSET_X_G   ({off_x / 1000.0:.6f}f)")
    print(f"#define USV_MAG_OFFSET_Y_G   ({off_y / 1000.0:.6f}f)")
    print(f"#define USV_MAG_OFFSET_Z_G   ({off_z / 1000.0:.6f}f)")
    print(f"#define USV_MAG_SCALE_X      ({sc_x:.4f}f)")
    print(f"#define USV_MAG_SCALE_Y      ({sc_y:.4f}f)")
    print(f"#define USV_MAG_SCALE_Z      ({sc_z:.4f}f)")
    print("=== SAU DO DAT LAI #define ENABLE_MAG_CALIB_TX 0U (neu dung Nhanh A) VA NAP LAI ===")


if __name__ == "__main__":
    main()
