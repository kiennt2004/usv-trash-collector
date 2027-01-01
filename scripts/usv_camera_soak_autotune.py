#!/usr/bin/env python3
"""
Công cụ kiểm thử bền bỉ 20 phút & tự động tinh chỉnh thông số Camera AI + Cảm biến trên Pi 5.

An toàn tuyệt đối:
  - KHÓA ĐỘNG CƠ 100%: chạy `usv real` ở trạng thái DISARMED (không đóng Relay K1, không ARM).
  - Liên tục giám sát `/usv/stm32/bridge_status`; nếu bất ngờ phát hiện ARM sẽ lập tức gọi `usv estop` và dừng.
  - Toàn bộ cảm biến khác chạy thật: Pi Camera IMX708 + Camera AI, STM32 GY-85 IMU, PCA9685 Pan-Tilt, GPS, Web :8088/:8089.

Chu trình (agent-skill performance-optimization):
  Vòng 1 (Measure) -> Dừng sạch (`usv clean`) -> Chẩn đoán & sửa `config.yaml` (có backup)
  -> Vòng 2..N (Verify) -> Nếu kém hơn tự hoàn tác -> Vòng kiểm chứng bền bỉ đủ 20 phút -> Dừng sạch & xuất báo cáo.
"""

from __future__ import annotations

import argparse
from collections import Counter
import json
from pathlib import Path
import shutil
import subprocess
import sys
import threading
import time
from typing import Any, Dict, List, Optional

WS_ROOT = Path(__file__).resolve().parent.parent
SRC_NAV = WS_ROOT / "src" / "usv_navigation"
if str(SRC_NAV) not in sys.path:
    sys.path.insert(0, str(SRC_NAV))

from usv_navigation.camera_autotune_logic import (  # noqa: E402
    SoakMetrics,
    apply_yaml_patches,
    compute_percentiles_ms,
    evaluate_and_tune,
)


def _read_cpu_temp() -> float:
    try:
        return float(Path("/sys/class/thermal/thermal_zone0/temp").read_text(encoding="utf-8").strip()) / 1000.0
    except Exception:  # noqa: BLE001
        return 0.0


def _read_throttled_mask() -> int:
    try:
        out = subprocess.check_output(["vcgencmd", "get_throttled"], text=True, timeout=2.0).strip()
        if "0x" in out:
            return int(out.split("0x", 1)[1], 16)
    except Exception:  # noqa: BLE001
        pass
    return 0


def _run_usv_clean(usv_script: Path) -> None:
    subprocess.run([str(usv_script), "clean"], check=False, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(1.5)


def _collect_round_metrics(
    round_idx: int,
    duration_sec: float,
    usv_script: Path,
    warmup_sec: float = 12.0,
) -> SoakMetrics:
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Imu, PointCloud2
    from std_msgs.msg import String
    from usv_interfaces.msg import EnvironmentState, MountPoseState

    rclpy.init()

    class SoakMonitor(Node):
        def __init__(self) -> None:
            super().__init__("usv_camera_soak_monitor")
            self.lock = threading.Lock()
            self.measuring = False
            self.env_stamps: List[float] = []
            self.mount_count = 0
            self.imu_count = 0
            self.obs_count = 0
            self.status_counts: Counter[int] = Counter()
            self.objects_total = 0
            self.objects_range_valid = 0
            self.invalid_reasons: Counter[str] = Counter()
            self.shorelines_total = 0
            self.shorelines_mask_valid = 0
            self.gps_fix_ok = False
            self.motor_armed_samples = 0
            self.motor_bridge_samples = 0
            self.armed_abort = False

            self.create_subscription(EnvironmentState, "/usv/env_state", self._on_env, 10)
            self.create_subscription(MountPoseState, "/usv/camera_mount_state", self._on_mount, 20)
            self.create_subscription(Imu, "/usv/imu/data", self._on_imu, 20)
            self.create_subscription(PointCloud2, "/camera_obstacles", self._on_obs, 10)
            self.create_subscription(String, "/gps/status", self._on_gps, 10)
            self.create_subscription(String, "/usv/stm32/bridge_status", self._on_bridge, 10)

        def _on_env(self, msg: Any) -> None:
            if not self.measuring:
                return
            now = time.monotonic()
            with self.lock:
                self.env_stamps.append(now)
                self.status_counts[int(getattr(msg, "system_status", -1))] += 1
                for obj in getattr(msg, "objects", []):
                    self.objects_total += 1
                    if bool(getattr(obj, "range_valid", False)):
                        self.objects_range_valid += 1
                    else:
                        reason = str(getattr(obj, "invalid_reason", "") or "UNKNOWN")
                        self.invalid_reasons[reason] += 1
                for sh in getattr(msg, "shorelines", []):
                    self.shorelines_total += 1
                    if bool(getattr(sh, "mask_valid", True)):
                        self.shorelines_mask_valid += 1

        def _on_mount(self, _msg: Any) -> None:
            if self.measuring:
                with self.lock:
                    self.mount_count += 1

        def _on_imu(self, _msg: Any) -> None:
            if self.measuring:
                with self.lock:
                    self.imu_count += 1

        def _on_obs(self, _msg: Any) -> None:
            if self.measuring:
                with self.lock:
                    self.obs_count += 1

        def _on_gps(self, msg: String) -> None:
            try:
                d = json.loads(msg.data)
                if d.get("fix_ok"):
                    with self.lock:
                        self.gps_fix_ok = True
            except Exception:  # noqa: BLE001
                pass

        def _on_bridge(self, msg: String) -> None:
            try:
                d = json.loads(msg.data)
                with self.lock:
                    self.motor_bridge_samples += 1
                    if bool(d.get("armed_req", False)):
                        self.motor_armed_samples += 1
                        self.armed_abort = True
            except Exception:  # noqa: BLE001
                pass

    node = SoakMonitor()
    spin_stop = threading.Event()

    def _spin() -> None:
        while not spin_stop.is_set() and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)

    th = threading.Thread(target=_spin, daemon=True)
    th.start()

    temps: List[float] = []
    throttled = 0
    actual_dur = 0.0
    try:
        print(f"[VÒNG {round_idx}] Đợi hệ thống khởi động & ổn định {warmup_sec:.0f}s (động cơ KHÓA DISARMED)...", flush=True)
        t_w = time.monotonic()
        while time.monotonic() - t_w < warmup_sec:
            if node.armed_abort:
                break
            time.sleep(0.2)

        node.measuring = True
        t0 = time.monotonic()
        next_log = t0 + 15.0
        print(f"[VÒNG {round_idx}] Bắt đầu đo thực tế trong {duration_sec:.0f}s...", flush=True)
        while time.monotonic() - t0 < duration_sec:
            if node.armed_abort:
                print("[AN TOÀN] PHÁT HIỆN ĐỘNG CƠ ARM! Gọi E-STOP ngay lập tức!", file=sys.stderr, flush=True)
                subprocess.run([str(usv_script), "estop"], check=False)
                break
            t_c = _read_cpu_temp()
            if t_c > 0.0:
                temps.append(t_c)
            throttled |= _read_throttled_mask()
            now = time.monotonic()
            if now >= next_log:
                el = now - t0
                with node.lock:
                    ec = len(node.env_stamps)
                    mc = node.mount_count
                    ic = node.imu_count
                    oc = node.obs_count
                print(
                    f"  [{el:5.0f}/{duration_sec:.0f}s] AI={ec/max(el,1):.2f}Hz | "
                    f"Mount={mc/max(el,1):.1f}Hz | IMU={ic/max(el,1):.1f}Hz | "
                    f"Obs={oc/max(el,1):.1f}Hz | CPU={t_c:.1f}°C",
                    flush=True,
                )
                next_log = now + 15.0
            time.sleep(1.0)
        actual_dur = max(1.0, time.monotonic() - t0)
        node.measuring = False
    finally:
        spin_stop.set()
        th.join(timeout=2.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    with node.lock:
        intervals = [b - a for a, b in zip(node.env_stamps, node.env_stamps[1:])]
        p50, p95, max_gap = compute_percentiles_ms(intervals)
        return SoakMetrics(
            round_idx=round_idx,
            duration_sec=round(actual_dur, 1),
            env_count=len(node.env_stamps),
            env_hz=round(len(node.env_stamps) / actual_dur, 2),
            env_dt_p50_ms=p50,
            env_dt_p95_ms=p95,
            env_max_gap_s=max_gap,
            status_counts=dict(node.status_counts),
            objects_total=node.objects_total,
            objects_range_valid=node.objects_range_valid,
            invalid_reasons=dict(node.invalid_reasons),
            shorelines_total=node.shorelines_total,
            shorelines_mask_valid=node.shorelines_mask_valid,
            mount_hz=round(node.mount_count / actual_dur, 1),
            imu_hz=round(node.imu_count / actual_dur, 1),
            obstacles_hz=round(node.obs_count / actual_dur, 1),
            gps_fix_ok=node.gps_fix_ok,
            motor_armed_samples=node.motor_armed_samples,
            motor_bridge_samples=node.motor_bridge_samples,
            cpu_temp_avg_c=round(sum(temps) / len(temps), 1) if temps else 0.0,
            cpu_temp_max_c=round(max(temps), 1) if temps else 0.0,
            throttled_mask=throttled,
        )


def main() -> None:
    import yaml  # type: ignore[import-not-found]

    parser = argparse.ArgumentParser(description="Kiểm thử 20 phút & tự chỉnh thông số Camera AI (khóa động cơ)")
    parser.add_argument("--total-minutes", type=float, default=20.0, help="Tổng thời gian chạy tối đa (mặc định 20 phút)")
    parser.add_argument("--round-seconds", type=float, default=180.0, help="Thời lượng mỗi vòng đo trước khi tinh chỉnh (mặc định 180s = 3 phút)")
    parser.add_argument("--warmup-seconds", type=float, default=14.0, help="Thời gian khởi động stack trước khi tính mẫu")
    default_ai_dir = next(
        (
            str(c)
            for c in (
                Path.home() / "AI_Pi5" / "robot_trash_2",
                Path.home() / "AI_Pi5",
                Path.home() / "robot_trash_2" / "robot_trash_2",
            )
            if (c / "config.yaml").is_file()
        ),
        str(Path.home() / "AI_Pi5" / "robot_trash_2"),
    )
    parser.add_argument("--ai-dir", default=default_ai_dir)
    parser.add_argument("--ai-source", default="picam")
    parser.add_argument("--gps", action="store_true", help="Bật thêm node GPS thật khi kiểm thử")
    parser.add_argument("--dry-run-stm32", action="store_true", help="Chạy STM32 dry-run (không mở UART)")
    parser.add_argument("--target-hz", type=float, default=4.5, help="Ngưỡng FPS mục tiêu tối thiểu cho Camera AI")
    parser.add_argument("--restore-orig", action="store_true", help="Khôi phục config.yaml.orig từ lần chạy gần nhất")
    args = parser.parse_args()

    ai_dir = Path(args.ai_dir).expanduser().resolve()
    cfg_path = ai_dir / "config.yaml"
    usv_script = WS_ROOT / "scripts" / "run_usv_auto.sh"
    out_root = Path.home() / "usv_data" / "cam_tune"
    run_dir = out_root / time.strftime("run_%Y%m%d_%H%M%S")
    run_dir.mkdir(parents=True, exist_ok=True)

    if args.restore_orig:
        origs = sorted(out_root.glob("run_*/config.yaml.orig"))
        if not origs:
            print("[LỖI] Không tìm thấy file sao lưu config.yaml.orig nào.", file=sys.stderr)
            raise SystemExit(1)
        shutil.copy2(origs[-1], cfg_path)
        print(f"[OK] Đã khôi phục {cfg_path} từ {origs[-1]}")
        return

    if not cfg_path.is_file():
        print(f"[LỖI] Không tìm thấy {cfg_path}", file=sys.stderr)
        raise SystemExit(1)

    has_ncnn_416 = (ai_dir / "models" / "yolo26n_416_ncnn_model").is_dir()
    deadline = time.monotonic() + args.total_minutes * 60.0
    history: List[Dict[str, Any]] = []
    best_score = -1.0
    last_backup: Optional[Path] = None
    round_idx = 0

    print("==========================================================================")
    print(f" BẮT ĐẦU KIỂM THỬ & TỰ CHỈNH CAMERA AI ({args.total_minutes:.0f} PHÚT | KHÓA ĐỘNG CƠ)")
    print(f" Thư mục báo cáo : {run_dir}")
    print(f" Config AI       : {cfg_path} (ncnn_416={'CÓ' if has_ncnn_416 else 'KHÔNG'})")
    print("==========================================================================", flush=True)

    try:
        while True:
            rem = deadline - time.monotonic()
            if rem < 40.0:
                break
            round_idx += 1
            round_dur = min(args.round_seconds, max(30.0, rem - args.warmup_seconds - 10.0))

            _run_usv_clean(usv_script)
            cmd = [str(usv_script), "real", "--ai-source", args.ai_source]
            if args.gps:
                cmd.append("--gps")
            if args.dry_run_stm32:
                cmd.append("--dry-run")

            log_file = run_dir / f"round_{round_idx}_stack.log"
            with log_file.open("w", encoding="utf-8") as lf:
                proc = subprocess.Popen(cmd, stdout=lf, stderr=subprocess.STDOUT)
                try:
                    metrics = _collect_round_metrics(
                        round_idx=round_idx,
                        duration_sec=round_dur,
                        usv_script=usv_script,
                        warmup_sec=args.warmup_seconds,
                    )
                finally:
                    proc.terminate()
                    try:
                        proc.wait(timeout=8.0)
                    except subprocess.TimeoutExpired:
                        proc.kill()
                    _run_usv_clean(usv_script)

            cur_cfg = yaml.safe_load(cfg_path.read_text(encoding="utf-8")) or {}
            decision = evaluate_and_tune(
                metrics,
                cur_cfg,
                has_ncnn_416=has_ncnn_416,
                target_min_hz=args.target_hz,
            )

            # Kiểm tra hồi quy: nếu vòng này kém hơn vòng tốt nhất -> hoàn tác bản vá ngay
            reverted = False
            if last_backup is not None and best_score >= 0 and decision.score + 2.0 < best_score:
                shutil.copy2(last_backup, cfg_path)
                reverted = True
                print(
                    f"[VÒNG {round_idx}] Điểm tụt ({decision.score} < {best_score}) -> HOÀN TÁC {last_backup.name}!",
                    flush=True,
                )
            elif decision.score > best_score:
                best_score = decision.score

            entry = {
                "round": round_idx,
                "metrics": metrics.to_dict(),
                "decision": decision.to_dict(),
                "reverted": reverted,
            }
            history.append(entry)
            (run_dir / f"round_{round_idx}_metrics.json").write_text(
                json.dumps(entry, indent=2, ensure_ascii=False), encoding="utf-8"
            )

            print(f"\n[KẾT QUẢ VÒNG {round_idx}] {decision.summary_vi}", flush=True)
            for b in decision.bottlenecks:
                print(f"  - Vấn đề : {b}", flush=True)
            for r in decision.bridge_recommendations:
                print(f"  - Gợi ý  : {r}", flush=True)

            if metrics.motor_armed_samples > 0:
                print("[DỪNG KHẨN] Kết thúc ngay do vi phạm trạng thái khóa động cơ!", file=sys.stderr, flush=True)
                break

            if decision.passed:
                rem_after = deadline - time.monotonic()
                if rem_after > 90.0 and round_idx == 1:
                    # Đã đạt chuẩn ngay vòng 1 -> chạy nốt vòng soak bền bỉ để kiểm chứng nhiệt & ổn định
                    print(
                        f"[VÒNG {round_idx}] Đã đạt chuẩn! Chạy thêm 1 vòng kiểm chứng bền bỉ ({min(rem_after - 25.0, 300.0):.0f}s)...",
                        flush=True,
                    )
                    args.round_seconds = min(rem_after - 25.0, 300.0)
                    last_backup = None
                    continue
                print("[HOÀN TẤT] Hệ thống Camera AI + Cảm biến đã đạt chuẩn mượt mà!", flush=True)
                break

            if not decision.config_patches or reverted:
                print("[DỪNG VÒNG LẶP] Không còn tham số tự động an toàn nào để chỉnh thêm.", flush=True)
                break

            print(f"[TỰ CHỈNH VÒNG {round_idx} -> {round_idx+1}] Áp dụng bản vá config.yaml:", flush=True)
            for k, v in decision.config_patches.items():
                print(f"    {k} = {v!r}", flush=True)
            last_backup = apply_yaml_patches(cfg_path, decision.config_patches, run_dir, round_idx)
    finally:
        _run_usv_clean(usv_script)
        report_lines = [
            "# Báo cáo Kiểm thử & Tinh chỉnh Camera AI (Khóa động cơ)",
            "",
            f"- Thư mục dữ liệu: `{run_dir}`",
            f"- Số vòng đã chạy: `{len(history)}`",
            f"- Điểm cao nhất: `{best_score}/100`",
            "",
            "| Vòng | AI Hz | P95 (ms) | RUNNING % | Mount Hz | IMU Hz | Obs Hz | CPU max | Điểm | Trạng thái |",
            "|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---|",
        ]
        for h in history:
            m = h["metrics"]
            d = h["decision"]
            st = "PASS" if d["passed"] else ("REVERTED" if h["reverted"] else "TUNED")
            report_lines.append(
                f"| {h['round']} | {m['env_hz']:.2f} | {m['env_dt_p95_ms']:.0f} | "
                f"{m['running_ratio']*100:.1f}% | {m['mount_hz']:.1f} | {m['imu_hz']:.1f} | "
                f"{m['obstacles_hz']:.1f} | {m['cpu_temp_max_c']:.1f}°C | {d['score']:.1f} | {st} |"
            )
        report_path = run_dir / "FINAL_REPORT.md"
        report_path.write_text("\n".join(report_lines) + "\n", encoding="utf-8")
        print(f"\n[BÁO CÁO TỔNG HỢP] Đã lưu tại: {report_path}", flush=True)


if __name__ == "__main__":
    main()
