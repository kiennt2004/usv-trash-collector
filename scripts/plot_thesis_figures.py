#!/usr/bin/env python3
"""
Generate publication-quality thesis figures (300 DPI PNG + vector SVG) for Chapter 5:
  - Hình 5.8:  IACO Stage 1 scaling & tour quality vs M (fig_5_8_iaco_scaling)
  - Hình 5.9:  Gazebo SIL hydrodynamic step responses (fig_5_9_step_response)
  - Hình 5.10: Trajectory comparison MPPI vs Bidirectional ILOS + MRPP (fig_5_10_trajectory_comparison)
  - Phụ hình 5.10b: Quantitative GNC time-series & bar comparison (fig_5_10b_gnc_profiles)
  - Phụ hình 5.10c: Odometry dead-reckoning drift tolerance (fig_5_10c_odom_drift)
"""

from __future__ import annotations

import csv
import json
import math
from pathlib import Path
import shutil
from typing import Dict, List, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, FancyArrowPatch, Patch, Rectangle
from matplotlib.lines import Line2D
import numpy as np

EXP_DIR = Path("/home/kien/ros2_ws/docs/experiments")
WIN_EXPORT_DIR = Path("/mnt/d/Study/DATN/ket_qua_mo_phong")

OBSTACLES = [
    (101, 4.5, 1.50, 0.25),
    (102, 8.0, -1.80, 0.35),
    (103, 8.0, 0.20, 0.30),
    (104, 11.5, 2.20, 0.30),
    (105, 13.0, -2.50, 0.25),
    (106, 15.0, 0.50, 0.35),
]

TRASH_GT = [
    (1, 2.80, -1.60),
    (2, 3.35, -2.20),
    (3, 3.70, -1.30),
    (4, 5.80, 2.10),
    (5, 6.30, 1.40),
    (6, 6.60, 2.80),
    (7, 9.80, -1.10),
    (8, 10.30, -2.40),
    (9, 10.60, -0.40),
    (10, 13.50, 2.60),
    (11, 14.20, 1.60),
    (12, 16.20, -1.40),
]

plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 10,
    "axes.titlesize": 11,
    "axes.titleweight": "bold",
    "axes.labelsize": 10,
    "axes.edgecolor": "#222222",
    "axes.linewidth": 0.9,
    "grid.color": "#d4d8dd",
    "grid.linestyle": "--",
    "grid.linewidth": 0.6,
    "legend.frameon": True,
    "legend.facecolor": "white",
    "legend.edgecolor": "#cbd5e1",
    "figure.facecolor": "white",
    "axes.facecolor": "white",
    "savefig.dpi": 300,
    "savefig.bbox": "tight",
})


def _save_fig(fig: plt.Figure, stem: str) -> None:
    png_path = EXP_DIR / f"{stem}.png"
    svg_path = EXP_DIR / f"{stem}.svg"
    fig.savefig(png_path, dpi=300, bbox_inches="tight")
    fig.savefig(svg_path, bbox_inches="tight")
    plt.close(fig)
    print(f"[PLOT] Saved {png_path.name} & {svg_path.name}")


def load_csv(path: Path) -> List[Dict[str, str]]:
    with path.open("r", encoding="utf-8") as f:
        return list(csv.DictReader(f))


# ==============================================================================
# HÌNH 5.8: IACO STAGE 1 SCALING & TOUR QUALITY
# ==============================================================================
def plot_fig_5_8() -> None:
    summary_path = EXP_DIR / "iaco_benchmark_summary.json"
    if not summary_path.exists():
        print("[SKIP] Missing iaco_benchmark_summary.json")
        return
    data = json.loads(summary_path.read_text(encoding="utf-8"))["by_M"]
    ms = np.array([d["M"] for d in data])
    tot_mean = np.array([d["total_ms_mean"] for d in data])
    tot_std = np.array([d["total_ms_std"] for d in data])
    sol_mean = np.array([d["solver_ms_mean"] for d in data])
    dmat_mean = np.array([d["dmat_ms_mean"] for d in data])

    l_iaco = np.array([d["len_iaco_mean_m"] for d in data])
    l_nn = np.array([d["len_nn_mean_m"] for d in data])
    l_nn2 = np.array([d["len_nn2opt_mean_m"] for d in data])

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12.2, 4.6))

    # Left: Solve time breakdown vs M
    ax1.errorbar(
        ms, tot_mean, yerr=tot_std, fmt="-o", color="#1d4ed8",
        linewidth=2.0, markersize=6, capsize=3.5, label="Tổng thời gian (IACO + Dijkstra)"
    )
    ax1.plot(ms, sol_mean, "--s", color="#0f766e", linewidth=1.6, markersize=5, label="Lõi giải IACO")
    ax1.plot(ms, dmat_mean, ":^", color="#d97706", linewidth=1.6, markersize=5, label="Ma trận tránh bờ (Bresenham+Dijkstra)")
    ax1.axhline(150.0, color="#dc2626", linestyle="--", linewidth=1.5, label="Ngưỡng TR-06 (150 ms, M ≤ 15)")
    ax1.axvspan(4.5, 15.5, color="#dcfce7", alpha=0.35, zorder=0)
    ax1.text(10.0, 165, "Đạt TR-06 (< 150 ms)", color="#15803d", fontsize=8.5, ha="center", fontweight="bold")
    ax1.set_title("(a) Thời gian giải IACO Stage 1 theo số điểm nóng M")
    ax1.set_xlabel("Số điểm nóng rác M")
    ax1.set_ylabel("Thời gian thực thi (ms)")
    ax1.set_xticks(ms)
    ax1.grid(True, alpha=0.7)
    ax1.legend(loc="upper left", fontsize=8.2)

    # Right: Tour length comparison
    ax2.plot(ms, l_nn, "--^", color="#dc2626", linewidth=1.7, markersize=5.5, label="Nearest Neighbor (Tham lam)")
    ax2.plot(ms, l_nn2, "-.s", color="#d97706", linewidth=1.7, markersize=5, label="Nearest Neighbor + 2-Opt")
    ax2.plot(ms, l_iaco, "-o", color="#1d4ed8", linewidth=2.2, markersize=6, label="IACO (MMAS + OX1 + 2-Opt)")
    for d in data:
        if d["gap_vs_bruteforce_pct"] is not None:
            ax2.scatter([d["M"]], [d["len_iaco_mean_m"]], s=110, facecolors="none", edgecolors="#15803d", linewidths=1.8, zorder=5)
    ax2.scatter([], [], s=90, facecolors="none", edgecolors="#15803d", linewidths=1.8, label="Khớp tối ưu vét cạn (0,00% tại M ≤ 7)")
    # Annotate savings at M=30
    save_pct = data[-1]["improvement_vs_nn_pct"]
    ax2.annotate(
        f"Rút ngắn {save_pct:.1f}%\nso với NN",
        xy=(ms[-1], l_iaco[-1]),
        xytext=(ms[-1] - 8.5, l_iaco[-1] - 7.5),
        arrowprops=dict(arrowstyle="->", color="#1d4ed8", lw=1.2),
        fontsize=8.5, fontweight="bold", color="#1e3a8a",
        bbox=dict(boxstyle="round,pad=0.3", fc="#eff6ff", ec="#93c5fd"),
    )
    ax2.set_title("(b) So sánh chiều dài chu trình khép kín (10 seed/mức)")
    ax2.set_xlabel("Số điểm nóng rác M")
    ax2.set_ylabel("Tổng chiều dài lộ trình (m)")
    ax2.set_xticks(ms)
    ax2.grid(True, alpha=0.7)
    ax2.legend(loc="upper left", fontsize=8.2)

    fig.tight_layout(w_pad=2.5)
    _save_fig(fig, "fig_5_8_iaco_scaling")


# ==============================================================================
# HÌNH 5.9: HYDRODYNAMIC STEP RESPONSE ON CANAL_USV.SDF
# ==============================================================================
def plot_fig_5_9() -> None:
    csv_path = EXP_DIR / "step_response.csv"
    sum_path = EXP_DIR / "step_response_summary.json"
    if not csv_path.exists():
        print("[SKIP] Missing step_response.csv")
        return
    rows = load_csv(csv_path)
    summary = json.loads(sum_path.read_text(encoding="utf-8"))

    t = np.array([float(r["t_sim"]) for r in rows])
    vx = np.array([float(r["vx"]) for r in rows])
    wz = np.array([float(r["wz"]) for r in rows])
    cvx = np.array([float(r["cmd_vx"]) for r in rows])
    cwz = np.array([float(r["cmd_wz"]) for r in rows])
    phases = [r["phase"] for r in rows]

    fig, axes = plt.subplots(3, 1, figsize=(10.5, 7.8))

    # (a) Forward step + coast-to-stop
    m1 = np.array([p in ("rest0", "fwd_step", "coast_stop") for p in phases])
    t1 = t[m1]
    axes[0].plot(t1, cvx[m1], "--", color="#334155", linewidth=1.6, label="Lệnh đặt $v_{x,cmd}$ (+0,65 m/s → 0)")
    axes[0].plot(t1, vx[m1], "-", color="#1d4ed8", linewidth=2.1, label="Đáp ứng thực tế $v_x(t)$")
    axes[0].axvline(1.5, color="#64748b", linestyle=":", linewidth=1.0)
    axes[0].axvline(8.5, color="#dc2626", linestyle=":", linewidth=1.2)
    axes[0].text(
        5.0, 0.35,
        f"Xác lập: {summary['fwd_ss_mps']:.3f} m/s\n"
        f"Thời gian tăng $t_{{90}}$: {summary['fwd_t90_s']:.2f} s\n"
        f"Trôi hướng mũi: {summary['fwd_yaw_drift_rad']:.4f} rad",
        fontsize=8.5, bbox=dict(boxstyle="round,pad=0.35", fc="#eff6ff", ec="#93c5fd"),
    )
    axes[0].text(
        9.8, 0.44,
        f"Ngắt lực đẩy (watchdog):\nQuãng trôi quán tính: {summary['coast_dist_m']:.3f} m\n"
        f"Dừng hẳn (|v|<0,02): {summary['coast_stop_time_s']:.2f} s",
        fontsize=8.5, bbox=dict(boxstyle="round,pad=0.35", fc="#fef2f2", ec="#fca5a5"),
    )
    axes[0].set_title("(a) Đáp ứng bước nhảy vận tốc tiến (+0,65 m/s) và trôi quán tính khi ngắt lực đẩy")
    axes[0].set_ylabel("Vận tốc tiến $v_x$ (m/s)")
    axes[0].set_xlabel("Thời gian mô phỏng (s)")
    axes[0].set_ylim(-0.08, 0.82)
    axes[0].grid(True, alpha=0.7)
    axes[0].legend(loc="lower right", fontsize=8.5)

    # (b) Reverse step
    m2 = np.array([p in ("coast_stop", "rev_step", "rest1") for p in phases]) & (t >= 13.5) & (t <= 24.0)
    t2 = t[m2] - 13.5
    axes[1].plot(t2, cvx[m2], "--", color="#334155", linewidth=1.6, label="Lệnh đặt $v_{x,cmd}$ (-0,20 m/s)")
    axes[1].plot(t2, vx[m2], "-", color="#ea580c", linewidth=2.1, label="Đáp ứng thực tế $v_x(t)$")
    axes[1].text(
        3.2, -0.11,
        f"Xác lập lùi: {summary['rev_ss_mps']:.3f} m/s  |  $t_{{90}}$ = {summary['rev_t90_s']:.2f} s",
        fontsize=8.5, bbox=dict(boxstyle="round,pad=0.35", fc="#fff7ed", ec="#fdba74"),
    )
    axes[1].set_title("(b) Đáp ứng bước nhảy vận tốc lùi (-0,20 m/s)")
    axes[1].set_ylabel("Vận tốc lùi $v_x$ (m/s)")
    axes[1].set_xlabel("Thời gian tương đối (s)")
    axes[1].set_ylim(-0.27, 0.05)
    axes[1].grid(True, alpha=0.7)
    axes[1].legend(loc="lower right", fontsize=8.5)

    # (c) Yaw step
    m3 = np.array([p in ("rest1", "yaw_step") for p in phases]) & (t >= 24.5)
    t3 = t[m3] - 24.5
    axes[2].plot(t3, cwz[m3], "--", color="#334155", linewidth=1.6, label="Lệnh đặt $\\omega_{z,cmd}$ (+1,00 rad/s)")
    axes[2].plot(t3, wz[m3], "-", color="#15803d", linewidth=2.1, label="Đáp ứng thực tế $\\omega_z(t)$")
    axes[2].text(
        2.5, 0.55,
        f"Xác lập quay mũi: {summary['yaw_ss_rps']:.3f} rad/s  |  $t_{{90}}$ = {summary['yaw_t90_s']:.2f} s",
        fontsize=8.5, bbox=dict(boxstyle="round,pad=0.35", fc="#f0fdf4", ec="#86efac"),
    )
    axes[2].set_title("(c) Đáp ứng bước nhảy vận tốc góc quay mũi (+1,00 rad/s)")
    axes[2].set_ylabel("Vận tốc góc $\\omega_z$ (rad/s)")
    axes[2].set_xlabel("Thời gian tương đối (s)")
    axes[2].set_ylim(-0.1, 1.22)
    axes[2].grid(True, alpha=0.7)
    axes[2].legend(loc="lower right", fontsize=8.5)

    fig.tight_layout(h_pad=1.5)
    _save_fig(fig, "fig_5_9_step_response")


# ==============================================================================
# HÌNH 5.10: TRAJECTORY COMPARISON (MPPI vs BIDIRECTIONAL ILOS + MRPP)
# ==============================================================================
def _draw_canal_environment(ax: plt.Axes) -> None:
    # Water background
    ax.add_patch(Rectangle((-1.2, -5.0), 20.6, 10.0, facecolor="#f0f9ff", edgecolor="none", zorder=0))
    # Concrete canal banks
    ax.add_patch(Rectangle((-1.2, 5.0), 20.6, 0.75, facecolor="#94a3b8", edgecolor="#334155", hatch="///", linewidth=1.0, zorder=2))
    ax.add_patch(Rectangle((-1.2, -5.75), 20.6, 0.75, facecolor="#94a3b8", edgecolor="#334155", hatch="///", linewidth=1.0, zorder=2))
    # C* coverage bounds [0, 18] x [-4.5, 4.5]
    ax.add_patch(
        Rectangle(
            (0.0, -4.5), 18.0, 9.0,
            facecolor="none", edgecolor="#0f766e", linestyle="--", linewidth=1.1, alpha=0.8, zorder=2
        )
    )
    # 6 Static Obstacles + inflation halo
    for oid, ox, oy, r in OBSTACLES:
        ax.add_patch(Circle((ox, oy), r + 0.60, facecolor="#fee2e2", edgecolor="#ef4444", linestyle=":", linewidth=0.9, alpha=0.45, zorder=2))
        ax.add_patch(Circle((ox, oy), r, facecolor="#475569", edgecolor="#0f172a", linewidth=1.2, zorder=4))
        ax.text(ox, oy + r + 0.14, f"O{oid - 100}", fontsize=7.5, ha="center", va="bottom", color="#334155", fontweight="bold", zorder=6)

    # 12 Floating Trash GT locations
    for tid, tx, ty in TRASH_GT:
        ax.scatter([tx], [ty], marker="o", s=34, facecolor="#facc15", edgecolor="#854d0e", linewidth=1.0, zorder=5)
        ax.text(tx + 0.14, ty + 0.12, f"R{tid}", fontsize=6.8, color="#713f12", fontweight="bold", zorder=6)

    ax.set_xlim(-1.0, 19.2)
    ax.set_ylim(-5.65, 5.65)
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True, alpha=0.45, zorder=1)


def _plot_phase_trajectory(ax: plt.Axes, rows: List[Dict[str, str]], metrics: dict, title: str) -> None:
    _draw_canal_environment(ax)

    # Filter from mission start onward
    mrows = [r for r in rows if float(r["t_mission"]) >= 0.0]
    if not mrows:
        mrows = rows

    xs = np.array([float(r["x"]) for r in mrows])
    ys = np.array([float(r["y"]) for r in mrows])
    states = [r["mission_state"] for r in mrows]

    state_colors = {
        "PHASE1_CSTAR_COVERAGE": "#2563eb",
        "IACO_STAGE2_COLLECT": "#ea580c",
        "POST_CAPTURE_360_SCAN": "#9333ea",
        "PHASE2_IACO_STAGE1_PATROL": "#16a34a",
    }

    # Plot continuous colored segments by mission state
    seg_start = 0
    for i in range(1, len(states) + 1):
        if i == len(states) or states[i] != states[seg_start]:
            st = states[seg_start]
            col = state_colors.get(st, "#475569")
            lw = 1.9 if st != "PHASE2_IACO_STAGE1_PATROL" else 2.2
            ls = "-" if st != "PHASE2_IACO_STAGE1_PATROL" else "--"
            end_i = min(i + 1, len(states))
            ax.plot(xs[seg_start:end_i], ys[seg_start:end_i], color=col, linewidth=lw, linestyle=ls, alpha=0.88, zorder=3)
            seg_start = i

    # Add sparse direction arrows every ~18 m along trajectory
    cum_d = 0.0
    next_arrow_d = 12.0
    for i in range(1, len(xs)):
        step = math.hypot(xs[i] - xs[i - 1], ys[i] - ys[i - 1])
        cum_d += step
        if cum_d >= next_arrow_d and step > 0.02:
            ax.annotate(
                "",
                xy=(xs[i], ys[i]),
                xytext=(xs[i - 1], ys[i - 1]),
                arrowprops=dict(arrowstyle="-|>", color="#0f172a", lw=0.8, mutation_scale=9),
                zorder=6,
            )
            next_arrow_d += 18.0

    # Start & Phase 1 completion markers
    ax.scatter([xs[0]], [ys[0]], marker="*", s=180, facecolor="#16a34a", edgecolor="#052e16", linewidth=1.0, zorder=8)
    # Find index where PHASE2 starts
    p2_idx = next((i for i, s in enumerate(states) if s == "PHASE2_IACO_STAGE1_PATROL"), len(xs) - 1)
    ax.scatter([xs[p2_idx]], [ys[p2_idx]], marker="s", s=75, facecolor="#dc2626", edgecolor="#450a0a", linewidth=1.0, zorder=8)

    # Metrics summary box
    cov_str = f"{metrics.get('cstar_covered_cells', '?')}/{metrics.get('cstar_water_cells', '?')} ({metrics.get('cstar_coverage_pct', 0):.1f}%)"
    dur_val = metrics.get("phase1_duration_s", 0)
    dur_str = f"{dur_val:.1f} s" if metrics.get("status") == "completed" else f"≥ {dur_val:.1f} s (chưa xong)"
    box_txt = (
        f"Pha 1: {dur_str} | Quãng đường: {metrics.get('phase1_path_length_m', 0):.1f} m\n"
        f"Phủ C*: {cov_str} | Rác: {metrics.get('captured_count', 0)}/12\n"
        f"CTE RMSE: {metrics.get('cte_rmse_m', 0):.3f} m | d_min(tâm): {metrics.get('d_min_center_m', 0):.2f} m | Orbit cancel: {metrics.get('orbit_cancel_total', 0)}"
    )
    ax.text(
        0.015, 0.96, box_txt,
        transform=ax.transAxes, va="top", ha="left", fontsize=8.0,
        bbox=dict(boxstyle="round,pad=0.35", fc="white", ec="#64748b", alpha=0.93),
        zorder=9,
    )
    ax.set_title(title)
    ax.set_ylabel("y (m)")


def plot_fig_5_10(mppi_label: str, ilos_label: str) -> None:
    mppi_csv = EXP_DIR / f"{mppi_label}_trajectory.csv"
    ilos_csv = EXP_DIR / f"{ilos_label}_trajectory.csv"
    mppi_json = EXP_DIR / f"{mppi_label}_metrics.json"
    ilos_json = EXP_DIR / f"{ilos_label}_metrics.json"
    if not (mppi_csv.exists() and ilos_csv.exists()):
        print("[SKIP] Missing trajectory CSVs for Hình 5.10")
        return

    mppi_rows = load_csv(mppi_csv)
    ilos_rows = load_csv(ilos_csv)
    mppi_m = json.loads(mppi_json.read_text(encoding="utf-8"))
    ilos_m = json.loads(ilos_json.read_text(encoding="utf-8"))

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12.0, 9.4), sharex=True)
    _plot_phase_trajectory(ax1, mppi_rows, mppi_m, "(a) Chế độ 1: Smac DUBIN + MPPIController")
    _plot_phase_trajectory(ax2, ilos_rows, ilos_m, "(b) Chế độ 2: Smac DUBIN + Bidirectional ILOS + MRPP (+ Visual Servoing)")
    ax2.set_xlabel("x (m)")

    # Shared legend at bottom
    legend_handles = [
        Line2D([0], [0], color="#2563eb", lw=2.2, label="Pha 1: Phủ trực tuyến C*"),
        Line2D([0], [0], color="#ea580c", lw=2.2, label="IACO Stage 2: Gom cụm rác"),
        Line2D([0], [0], color="#9333ea", lw=2.2, label="Quét kiểm tra 360° sau bắt"),
        Line2D([0], [0], color="#16a34a", lw=2.2, ls="--", label="Pha 2: Tuần tra IACO Stage 1"),
        Line2D([0], [0], marker="*", color="w", markerfacecolor="#16a34a", markeredgecolor="#052e16", markersize=11, label="Điểm xuất phát (0, 0)"),
        Line2D([0], [0], marker="s", color="w", markerfacecolor="#dc2626", markeredgecolor="#450a0a", markersize=7, label="Kết thúc Pha 1"),
        Line2D([0], [0], marker="o", color="w", markerfacecolor="#facc15", markeredgecolor="#854d0e", markersize=7, label="12 mẫu rác (R1–R12)"),
        Patch(facecolor="#475569", edgecolor="#0f172a", label="6 vật cản tĩnh (O1–O6)"),
        Patch(facecolor="#fee2e2", edgecolor="#ef4444", linestyle=":", label="Vùng đệm an toàn (+0,60 m)"),
    ]
    fig.legend(handles=legend_handles, loc="lower center", ncol=3, bbox_to_anchor=(0.5, -0.055), fontsize=8.5)
    fig.tight_layout(h_pad=1.2)
    _save_fig(fig, "fig_5_10_trajectory_comparison")


# ==============================================================================
# PHỤ HÌNH 5.10b: QUANTITATIVE GNC TIME-SERIES & BAR COMPARISON
# ==============================================================================
def plot_fig_5_10b(mppi_label: str, ilos_label: str, ilos_novs_label: str | None = None) -> None:
    mppi_rows = load_csv(EXP_DIR / f"{mppi_label}_trajectory.csv")
    ilos_rows = load_csv(EXP_DIR / f"{ilos_label}_trajectory.csv")
    mppi_m = json.loads((EXP_DIR / f"{mppi_label}_metrics.json").read_text(encoding="utf-8"))
    ilos_m = json.loads((EXP_DIR / f"{ilos_label}_metrics.json").read_text(encoding="utf-8"))
    novs_m = None
    if ilos_novs_label and (EXP_DIR / f"{ilos_novs_label}_metrics.json").exists():
        novs_m = json.loads((EXP_DIR / f"{ilos_novs_label}_metrics.json").read_text(encoding="utf-8"))

    def extract_p1(rows):
        p1 = [r for r in rows if float(r["t_mission"]) >= 0.0 and r["mission_state"] != "PHASE2_IACO_STAGE1_PATROL"]
        tm = np.array([float(r["t_mission"]) for r in p1])
        vx = np.array([float(r["vx"]) for r in p1])
        dmin = np.array([float(r["d_min_m"]) for r in p1])
        cte_t = np.array([float(r["t_mission"]) for r in p1 if r["cte_m"]])
        cte_v = np.array([float(r["cte_m"]) for r in p1 if r["cte_m"]])
        return tm, vx, dmin, cte_t, cte_v

    tm_m, vx_m, dm_m, ct_m, cv_m = extract_p1(mppi_rows)
    tm_i, vx_i, dm_i, ct_i, cv_i = extract_p1(ilos_rows)

    fig, axes = plt.subplots(2, 2, figsize=(12.2, 7.6))

    # (a) CTE over time
    axes[0, 0].plot(ct_m, cv_m, color="#dc2626", alpha=0.65, lw=1.0, label=f"MPPI (RMSE={mppi_m['cte_rmse_m']:.3f} m)")
    axes[0, 0].plot(ct_i, cv_i, color="#1d4ed8", alpha=0.80, lw=1.1, label=f"ILOS+MRPP+VS (RMSE={ilos_m['cte_rmse_m']:.3f} m)")
    axes[0, 0].set_title("(a) Sai số lệch ngang quỹ đạo CTE(t) trong Pha 1")
    axes[0, 0].set_xlabel("Thời gian nhiệm vụ (s)")
    axes[0, 0].set_ylabel("CTE (m)")
    axes[0, 0].grid(True, alpha=0.6)
    axes[0, 0].legend(fontsize=8.3)

    # (b) Safety clearance d_min(t)
    axes[0, 1].plot(tm_m, dm_m, color="#dc2626", alpha=0.70, lw=1.1, label=f"MPPI (min={mppi_m['d_min_center_m']:.2f} m)")
    axes[0, 1].plot(tm_i, dm_i, color="#1d4ed8", alpha=0.85, lw=1.2, label=f"ILOS+MRPP+VS (min={ilos_m['d_min_center_m']:.2f} m)")
    axes[0, 1].axhline(0.16, color="#0f172a", ls="--", lw=1.1, label="Nửa bề rộng thân tàu (0,16 m — ngưỡng va chạm)")
    axes[0, 1].set_title("(b) Khoảng cách an toàn tới bờ & vật cản $d_{min}(t)$")
    axes[0, 1].set_xlabel("Thời gian nhiệm vụ (s)")
    axes[0, 1].set_ylabel("$d_{min}$ từ tâm tàu (m)")
    axes[0, 1].grid(True, alpha=0.6)
    axes[0, 1].legend(fontsize=8.3)

    # (c) Forward velocity profile
    axes[1, 0].plot(tm_m, vx_m, color="#dc2626", alpha=0.65, lw=1.0, label=f"MPPI (TB={mppi_m['mean_vx_mps']:.2f} m/s)")
    axes[1, 0].plot(tm_i, vx_i, color="#1d4ed8", alpha=0.80, lw=1.1, label=f"ILOS+MRPP+VS (TB={ilos_m['mean_vx_mps']:.2f} m/s)")
    axes[1, 0].axhline(0.65, color="#475569", ls=":", lw=1.0, label="Giới hạn tiến thiết kế (0,65 m/s)")
    axes[1, 0].set_title("(c) Đáp ứng vận tốc tiến $v_x(t)$ trong Pha 1")
    axes[1, 0].set_xlabel("Thời gian nhiệm vụ (s)")
    axes[1, 0].set_ylabel("$v_x$ (m/s)")
    axes[1, 0].grid(True, alpha=0.6)
    axes[1, 0].legend(fontsize=8.3)

    # (d) Normalized summary bar comparison (% relative to MPPI = 100%, with exact values labeled)
    metrics_list = [
        ("Thời gian\nPha 1", "phase1_duration_s", lambda v: f"{v:.0f}s"),
        ("Quãng đường\nPha 1", "phase1_path_length_m", lambda v: f"{v:.0f}m"),
        ("Tốc độ phủ\n(m²/s)", "coverage_speed_m2_s", lambda v: f"{v:.3f}"),
        ("Vận tốc TB\n(m/s)", "mean_vx_mps", lambda v: f"{v:.2f}"),
        ("CTE RMSE\n(cm)", "cte_rmse_m", lambda v: f"{v*100:.1f}"),
    ]
    x_idx = np.arange(len(metrics_list))

    def raw_vals(m):
        return [float(m.get(k, 0.0) or 0.0) for _, k, _ in metrics_list]

    r_mppi = raw_vals(mppi_m)
    r_ilos = raw_vals(ilos_m)
    n_mppi = [100.0 for _ in r_mppi]
    n_ilos = [(vi / vm * 100.0) if vm > 0 else 0.0 for vi, vm in zip(r_ilos, r_mppi)]

    if novs_m is not None:
        r_novs = raw_vals(novs_m)
        n_novs = [(vn / vm * 100.0) if vm > 0 else 0.0 for vn, vm in zip(r_novs, r_mppi)]
        w = 0.26
        b1 = axes[1, 1].bar(x_idx - w, n_mppi, w, color="#dc2626", alpha=0.85, label="MPPI (mốc 100%)")
        b2 = axes[1, 1].bar(x_idx, n_novs, w, color="#d97706", alpha=0.85, label="ILOS (không VS)")
        b3 = axes[1, 1].bar(x_idx + w, n_ilos, w, color="#1d4ed8", alpha=0.85, label="ILOS + MRPP + VS")
        for bars, rvals in ((b1, r_mppi), (b2, r_novs), (b3, r_ilos)):
            for bar, rv, (_, _, fmt) in zip(bars, rvals, metrics_list):
                h = bar.get_height()
                axes[1, 1].text(bar.get_x() + bar.get_width() / 2, h + 2.5, fmt(rv), ha="center", va="bottom", fontsize=7.0, rotation=0)
    else:
        w = 0.34
        b1 = axes[1, 1].bar(x_idx - w / 2, n_mppi, w, color="#dc2626", alpha=0.85, label="MPPI (mốc 100%)")
        b2 = axes[1, 1].bar(x_idx + w / 2, n_ilos, w, color="#1d4ed8", alpha=0.85, label="ILOS + MRPP + VS")
        for bars, rvals in ((b1, r_mppi), (b2, r_ilos)):
            for bar, rv, (_, _, fmt) in zip(bars, rvals, metrics_list):
                h = bar.get_height()
                axes[1, 1].text(bar.get_x() + bar.get_width() / 2, h + 2.5, fmt(rv), ha="center", va="bottom", fontsize=7.3)

    axes[1, 1].axhline(100.0, color="#64748b", ls=":", lw=1.0)
    axes[1, 1].set_title("(d) Tương quan các chỉ số GNC (% so với MPPI, ghi kèm giá trị thực)")
    axes[1, 1].set_ylabel("Tỷ lệ so với MPPI (%)")
    axes[1, 1].set_ylim(0, 210)
    axes[1, 1].set_xticks(x_idx)
    axes[1, 1].set_xticklabels([m[0] for m in metrics_list], fontsize=8.3)
    axes[1, 1].grid(True, axis="y", alpha=0.6)
    axes[1, 1].legend(loc="upper left", fontsize=8.0)

    fig.tight_layout(h_pad=1.6, w_pad=1.8)
    _save_fig(fig, "fig_5_10b_gnc_profiles")


# ==============================================================================
# PHỤ HÌNH 5.10c: ODOMETRY DRIFT TOLERANCE (enable_gps:=false)
# ==============================================================================
def plot_fig_5_10c() -> None:
    p = EXP_DIR / "odom_drift_summary.json"
    if not p.exists():
        print("[SKIP] Missing odom_drift_summary.json")
        return
    rows = json.loads(p.read_text(encoding="utf-8"))
    labels = [f"{r['vel_scale_err_pct']:.0f}%\n({r['yaw_drift_deg_per_min']:.1f}°/p)" for r in rows]
    cte_mean = [r["true_cte_rmse_mean_m"] for r in rows]
    cte_std = [r["true_cte_rmse_std_m"] for r in rows]
    end_err = [r["end_pos_err_mean_m"] for r in rows]

    x = np.arange(len(rows))
    fig, ax = plt.subplots(figsize=(9.5, 4.3))
    w = 0.36
    ax.bar(x - w / 2, cte_mean, w, yerr=cte_std, capsize=3, color="#1d4ed8", alpha=0.85, label="Sai số bám thực CTE RMSE (m)")
    ax.bar(x + w / 2, end_err, w, color="#ea580c", alpha=0.85, label="Sai số tích lũy cuối hành trình 24 m (m)")
    ax.axhline(0.65, color="#dc2626", ls="--", lw=1.3, label="Ngưỡng biên an toàn khoang/bờ (0,65 m)")
    ax.set_title("Đánh giá ngưỡng chịu trôi odometry khi tắt GPS (enable_gps:=false, hành trình 24 m)")
    ax.set_xlabel("Mức sai lệch tỷ lệ vận tốc (%) và trôi góc mũi (°/phút)")
    ax.set_ylabel("Sai số vị trí thực (m)")
    ax.set_xticks(x)
    ax.set_xticklabels(labels, fontsize=8.5)
    ax.grid(True, axis="y", alpha=0.6)
    ax.legend(fontsize=8.5)
    fig.tight_layout()
    _save_fig(fig, "fig_5_10c_odom_drift")


def copy_to_windows() -> None:
    try:
        WIN_EXPORT_DIR.mkdir(parents=True, exist_ok=True)
        for ext in ("*.png", "*.svg", "*.csv", "*.json", "*.md"):
            for f in EXP_DIR.glob(ext):
                shutil.copy2(f, WIN_EXPORT_DIR / f.name)
        print(f"[EXPORT] Copied all outputs to {WIN_EXPORT_DIR}")
    except Exception as e:
        print(f"[WARN] Could not copy to Windows dir: {e}")


if __name__ == "__main__":
    plot_fig_5_8()
    plot_fig_5_9()
    plot_fig_5_10("mppi_r2", "ilos_vs_r2")
    plot_fig_5_10b("mppi_r2", "ilos_vs_r2", "ilos_novs_r1")
    plot_fig_5_10c()
    copy_to_windows()
