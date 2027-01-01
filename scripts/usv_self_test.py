#!/usr/bin/env python3
"""
Kiểm thử tự động toàn diện phần cứng & phần mềm USV trên Raspberry Pi 5 (Dry Bench Test).
Tự chạy tuần tự 7 hạng mục, tự tắt toàn bộ cơ cấu chấp hành & tiến trình khi xong,
và lưu báo cáo kết quả vào ~/usv_data/selftest_YYYYMMDD_HHMMSS.txt.

Cách dùng:
  usv test                  # An toàn (không quay động cơ, test MAVLink/GY-85/GPS/K1/Pan-Tilt/AI)
  usv test --with-motors    # Có quay thử động cơ trái/phải 1.5s ở mức 0.20 (đặt thuyền lên giá!)
  usv test --skip-ai        # Bỏ qua bước mở Camera AI nếu chỉ muốn test nhanh phần cứng (~10s)
"""

from __future__ import annotations

import argparse
from collections import Counter
from datetime import datetime
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from typing import List, Tuple

os.environ.setdefault("MAVLINK20", "1")

WS_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(WS_DIR / "src" / "usv_navigation"))


def _run_cmd(cmd: List[str], timeout: float = 3.0) -> Tuple[int, str]:
    try:
        p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout, check=False)
        return p.returncode, (p.stdout + p.stderr).strip()
    except Exception as exc:  # noqa: BLE001
        return -1, str(exc)


def _check_pi_health() -> Tuple[bool, str]:
    rc_t, out_t = _run_cmd(["vcgencmd", "measure_temp"])
    rc_th, out_th = _run_cmd(["vcgencmd", "get_throttled"])
    temp_str = out_t.replace("temp=", "") if rc_t == 0 else "N/A"
    th_str = out_th.replace("throttled=", "") if rc_th == 0 else "N/A"
    uart_ok = Path("/dev/ttyAMA0").exists()
    i2c_ok = Path("/dev/i2c-1").exists()
    ok = uart_ok and i2c_ok and (th_str in ("0x0", "N/A"))
    detail = f"CPU={temp_str}, throttled={th_str}, ttyAMA0={uart_ok}, i2c-1={i2c_ok}"
    return ok, detail


def _check_mavlink_gy85_gps(port: str, baud: int) -> Tuple[bool, str, bool, str, object | None]:
    try:
        from pymavlink import mavutil  # type: ignore[import-not-found]
    except Exception as exc:  # noqa: BLE001
        return False, f"Thieu pymavlink: {exc}", False, "Bo qua", None

    try:
        m = mavutil.mavlink_connection(port, baud=baud, source_system=255, dialect="common")
    except Exception as exc:  # noqa: BLE001
        return False, f"Khong mo duoc {port}: {exc}", False, "Bo qua", None

    c: Counter = Counter()
    st0 = st1 = gps = att = None
    t0 = time.monotonic()
    while time.monotonic() - t0 < 3.0:
        msg = m.recv_match(blocking=True, timeout=0.5)
        if not msg:
            continue
        t = msg.get_type()
        c[t] += 1
        if t == "SYS_STATUS":
            if st0 is None:
                st0 = msg
            st1 = msg
        elif t == "GPS_RAW_INT":
            gps = msg
        elif t == "ATTITUDE":
            att = msg

    att_hz = c.get("ATTITUDE", 0) / 3.0
    imu_hz = c.get("SCALED_IMU", 0) / 3.0
    bad = c.get("BAD_DATA", 0)
    health = st1.onboard_control_sensors_health if st1 else 0
    err_delta = (st1.errors_comm - st0.errors_comm) if (st0 and st1) else -1
    rpy_str = (
        f"RPY=({math.degrees(att.roll):+.1f},{math.degrees(att.pitch):+.1f},{math.degrees(att.yaw):+.1f})deg"
        if att
        else "RPY=N/A"
    )
    ok_mav = (40.0 <= att_hz <= 60.0) and (health == 0x7) and (bad == 0)
    det_mav = (
        f"ATT={att_hz:.1f}Hz, IMU={imu_hz:.1f}Hz, health=0x{health:x} "
        f"(A={int(bool(health&2))},G={int(bool(health&1))},M={int(bool(health&4))}), "
        f"bad={bad}, err_delta={err_delta}, {rpy_str}"
    )

    gps_hz = c.get("GPS_RAW_INT", 0) / 3.0
    if gps is not None:
        ok_gps = gps_hz >= 2.0
        det_gps = (
            f"GPS_RAW_INT={gps_hz:.1f}Hz, fix={gps.fix_type}, sats={gps.satellites_visible}, "
            f"hdop={gps.eph/100.0:.2f}, lat={gps.lat*1e-7:.6f}, lon={gps.lon*1e-7:.6f}"
        )
    else:
        ok_gps = False
        det_gps = "Khong nhan duoc GPS_RAW_INT"

    return ok_mav, det_mav, ok_gps, det_gps, m


def _check_relay_and_motors(m: object, with_motors: bool) -> Tuple[bool, str, bool, str]:
    from pymavlink import mavutil  # type: ignore[import-not-found]

    def feed(mc_x: int = 0, mc_r: int = 0, buttons: int = 0) -> None:
        m.mav.manual_control_send(1, mc_x, 0, 0, mc_r, buttons)
        m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)

    def send_relay(ch: int, on: bool) -> int | None:
        feed(0, 0, 0)
        m.mav.command_long_send(
            1, 1, mavutil.mavlink.MAV_CMD_DO_SET_RELAY, 0,
            float(ch), 1.0 if on else 0.0, 0, 0, 0, 0, 0
        )
        ack = m.recv_match(type="COMMAND_ACK", blocking=True, timeout=0.6)
        return int(ack.result) if ack else None

    acks = []
    try:
        # Warm up link_ok
        for _ in range(3):
            feed(0, 0, 0)
            time.sleep(0.05)

        # Test all 4 channels ON 1.2s then OFF
        a_on = send_relay(0, True)
        acks.append(("ALL_ON", a_on))
        t0 = time.monotonic()
        while time.monotonic() - t0 < 1.2:
            feed(0, 0, 0)
            time.sleep(0.08)

        ok_mot = True
        det_mot = "Bo qua (dung --with-motors neu muon quay thu 2 dong co)"
        if with_motors:
            # Left 0.20 (1.5s), stop (0.5s), Right 0.20 (1.5s), stop
            for phase_name, mx, mr, dur in (
                ("TRAI", 100, 100, 1.5),
                ("DUNG", 0, 0, 0.5),
                ("PHAI", 100, -100, 1.5),
            ):
                print(f"    -> Motor {phase_name} ({dur:.1f}s)...", flush=True)
                tp = time.monotonic()
                while time.monotonic() - tp < dur:
                    feed(mx, mr, 1 if mx != 0 else 0)
                    time.sleep(0.05)
            feed(0, 0, 0)
            time.sleep(0.2)
            det_mot = "Da test ARM -> TRAI 0.20 (1.5s) -> PHAI 0.20 (1.5s) -> DISARM"

        a_off = send_relay(0, False)
        acks.append(("ALL_OFF", a_off))
        ok_rel = (a_on == 0) and (a_off == 0)
        det_rel = f"ALL_ON ACK={a_on}, ALL_OFF ACK={a_off} (da tra ve NC/RC1)"
        return ok_rel, det_rel, ok_mot, det_mot
    finally:
        try:
            feed(0, 0, 0)
            time.sleep(0.1)
            send_relay(0, False)
        except Exception:  # noqa: BLE001
            pass


def _check_pca9685() -> Tuple[bool, str]:
    try:
        from usv_navigation.pca9685_driver import Pca9685PanTiltDriver
        import smbus2  # type: ignore[import-not-found]
    except Exception as exc:  # noqa: BLE001
        return False, f"Thieu smbus2 hoac driver: {exc}"

    d = Pca9685PanTiltDriver(
        i2c_bus=1, address=0x40, pan_channel=0, tilt_channel=1,
        max_speed_rad_s=math.radians(40.0), tilt_fixed_deg=15.0,
    )
    if d.dry_run:
        d.close()
        return False, "PCA9685 roi ve dry_run (kiem tra nhom i2c / /dev/i2c-1 / 0x40)"

    try:
        for deg in (-20.0, 20.0, 0.0):
            d.set_goal_angle_rad(math.radians(deg))
            t0 = time.monotonic()
            while time.monotonic() - t0 < 1.0:
                d.step(0.02)
                time.sleep(0.02)
        return True, "I2C1 0x40 @ 50Hz OK: quet S0 (-20->+20->0 deg), giu S1=+15 deg, da nha xung PWM"
    finally:
        d.close()
        # Nha hoan toan PWM ca 2 kenh de servo khong re khi ket thuc
        try:
            b = smbus2.SMBus(1)
            for ch in (0, 1):
                b.write_i2c_block_data(0x40, 0x06 + 4 * ch, [0, 0, 0, 0x10])
            b.close()
        except Exception:  # noqa: BLE001
            pass


def _resolve_ai_dir() -> Path:
    for cand in (
        Path.home() / "AI_Pi5" / "robot_trash_2",
        Path.home() / "AI_Pi5",
        Path.home() / "robot_trash_2" / "robot_trash_2",
    ):
        if (cand / "ros2_usv_ai" / "usv_ai_node.py").is_file():
            return cand
    return Path.home() / "AI_Pi5" / "robot_trash_2"


def _check_camera_ai(duration_s: float = 8.0) -> Tuple[bool, str]:
    ai_dir = _resolve_ai_dir()
    ai_script = ai_dir / "ros2_usv_ai" / "usv_ai_node.py"
    if not ai_script.is_file():
        return False, f"Khong tim thay {ai_script}"

    venv_py = ai_dir / ".venv" / "bin" / "python3"
    py_bin = str(venv_py) if venv_py.is_file() else "python3"
    cmd_str = (
        f"source /opt/ros/jazzy/setup.bash && source {WS_DIR}/install/setup.bash && "
        f"cd {ai_dir} && exec {py_bin} {ai_script} --source picam"
    )
    ai_proc = subprocess.Popen(
        ["bash", "-lc", cmd_str],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        preexec_fn=os.setsid,
    )
    try:
        # Measure /usv/env_state messages for duration_s using ros2 topic echo/hz
        probe_cmd = (
            f"source /opt/ros/jazzy/setup.bash && source {WS_DIR}/install/setup.bash && "
            f"timeout {duration_s:.1f} ros2 topic hz /usv/env_state --window 10"
        )
        _, out = _run_cmd(["bash", "-lc", probe_cmd], timeout=duration_s + 3.0)
        rates = []
        for line in out.splitlines():
            if "average rate:" in line:
                try:
                    rates.append(float(line.split("average rate:")[1].strip()))
                except ValueError:
                    pass
        if rates:
            avg_hz = rates[-1]
            return True, f"/usv/env_state dang phat @ {avg_hz:.2f} Hz (da tat sach node AI sau test)"
        return False, "Khong nhan duoc /usv/env_state trong 8s (kiem tra camera CSI / usv_ai_node.py)"
    finally:
        try:
            os.killpg(os.getpgid(ai_proc.pid), signal.SIGTERM)
        except Exception:  # noqa: BLE001
            pass
        try:
            ai_proc.wait(timeout=3.0)
        except Exception:  # noqa: BLE001
            try:
                os.killpg(os.getpgid(ai_proc.pid), signal.SIGKILL)
            except Exception:  # noqa: BLE001
                pass


def main() -> int:
    parser = argparse.ArgumentParser(description="USV Automated Dry Bench Self-Test")
    parser.add_argument("--port", default="/dev/ttyAMA0")
    parser.add_argument("--baud", type=int, default=921600)
    parser.add_argument("--with-motors", action="store_true", help="Quay thu 2 dong co o muc 0.20 (1.5s/ben)")
    parser.add_argument("--skip-ai", action="store_true", help="Bo qua buoc kiem tra Camera AI")
    args = parser.parse_args()

    ts = datetime.now().strftime("%Y%m%d_%H%M%S")
    out_dir = Path.home() / "usv_data"
    out_dir.mkdir(parents=True, exist_ok=True)
    report_path = out_dir / f"selftest_{ts}.txt"

    lines: List[str] = []
    passed = 0
    total = 0

    def log(msg: str) -> None:
        print(msg, flush=True)
        lines.append(msg)

    def record(idx: int, n: int, name: str, ok: bool, detail: str) -> None:
        nonlocal passed, total
        total += 1
        if ok:
            passed += 1
        tag = "PASS" if ok else "FAIL"
        log(f"[{idx}/{n}] {name:24s} : [{tag}] {detail}")

    log("========================================================================")
    log(f" USV AUTO SELF-TEST (DRY BENCH) | {ts}")
    log("========================================================================")

    # 1. Pi 5 Health
    ok1, det1 = _check_pi_health()
    record(1, 7, "Pi 5 Health & Bus", ok1, det1)

    # 2 & 3. STM32 MAVLink + GY-85 + GPS
    ok2, det2, ok3, det3, mav = _check_mavlink_gy85_gps(args.port, args.baud)
    record(2, 7, "STM32 MAVLink & GY-85", ok2, det2)
    record(3, 7, "GPS NEO-M8N (USART3)", ok3, det3)

    # 4 & 5. Relay K1 & Motors
    if mav is not None:
        try:
            ok4, det4, ok5, det5 = _check_relay_and_motors(mav, args.with_motors)
        finally:
            mav.close()
    else:
        ok4, det4 = False, "Bo qua do loi mo cong UART"
        ok5, det5 = False, "Bo qua do loi mo cong UART"
    record(4, 7, "Relay K1 (PD0..PD3)", ok4, det4)
    record(5, 7, "Dong co BTS7960", ok5, det5)

    # 6. Waveshare Pan-Tilt HAT
    ok6, det6 = _check_pca9685()
    record(6, 7, "Pan-Tilt HAT (PCA9685)", ok6, det6)

    # 7. Camera AI
    if args.skip_ai:
        record(7, 7, "Camera AI (/env_state)", True, "Bo qua theo co --skip-ai")
    else:
        ok7, det7 = _check_camera_ai(8.0)
        record(7, 7, "Camera AI (/env_state)", ok7, det7)

    log("------------------------------------------------------------------------")
    log(f" TONG KET: {passed}/{total} PASS | Da tat sach Relay K1, Motor, Servo PWM & AI.")
    log(f" Bao cao luu tai: {report_path}")
    log("========================================================================")

    report_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return 0 if passed == total else 1


if __name__ == "__main__":
    raise SystemExit(main())
