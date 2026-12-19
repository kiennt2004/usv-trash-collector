"""
Unit tests và mô phỏng động học vòng kín (Closed-loop Kinematic Simulation) cho `guidance_node.py`.

Kiểm chứng toàn diện (Python thuần, ZERO `numpy`):
  (a) Forward ILOS triệt tiêu sai số lệch ngang xác lập `|e_y| < 0.03 m` dưới dòng chảy ngang `0.15 m/s`.
  (b) Reverse ILOS (`dir = -1`, `v < 0`) hội tụ ổn định `|e_y| < 0.03 m` không bị Reverse Singularity spinout.
  (c) Conditional Anti-Windup chặn tích phân khi xuất phát xa (`e_y = 2.0 m > 0.60 m`), chống vọt lố.
  (d) MRPP giảm tốc tuyến tính về `v_capture = 0.25 m/s` khi `d <= 0.65 m`, giảm tốc theo độ cong
      `r_min = 0.45 m`, và kẹp tốc độ lùi `<= 0.32 m/s`.
  (e) Co-axial Visual Servoing: lọc thông thấp `alpha_hull = 0.25`, trễ Schmitt (`32 deg` / `25 deg`),
      vùng chết (`3.5 deg`), bão hòa mượt (`18.0 deg`), dừng tức thời khi `person_alert` / `STATUS_FAULT`,
      nhường quyền khi `POST_CAPTURE_360_SCAN`, và hãm mượt qua đỉnh đảo chiều Reeds-Shepp (`|v| < 0.05 m/s`).
"""

from __future__ import annotations

import ast
from dataclasses import dataclass
import math
from pathlib import Path
from typing import List, Tuple

from usv_navigation.guidance_node import (
    CLASS_TRASH,
    GuidanceConfig,
    GuidanceLawCore,
    MISSION_STATE_SCAN_360,
    MODE_EMERGENCY_STOP,
    MODE_ILOS_FORWARD,
    MODE_ILOS_REVERSE,
    MODE_VISUAL_CAPTURE,
    MODE_VISUAL_PIVOT,
    MODE_YIELD_SCAN_360,
    STATUS_FAULT,
    STATUS_RUNNING,
    wrap_to_pi,
)

GUIDANCE_SRC = (
    Path(__file__).resolve().parent.parent / "usv_navigation" / "guidance_node.py"
)


@dataclass
class _MockDetectedObject:
    """Giả lập `usv_interfaces/msg/DetectedObject` phục vụ kiểm thử Python thuần."""

    class_id: int = CLASS_TRASH
    track_id: int = 1
    confidence: float = 0.95
    x_m: float = 1.0
    y_m: float = 0.0
    width_plane_m: float = 0.12
    range_valid: bool = True
    size_valid: bool = True
    norm_x_error: float = 0.0


def _simulate_kinematics(
    core: GuidanceLawCore,
    init_pose: Tuple[float, float, float],
    steps: int,
    dt: float = 0.05,
    v_current_x: float = 0.0,
    v_current_y: float = 0.0,
) -> List[Tuple[float, float, float, float, float, float]]:
    """
    Mô phỏng động học tàu mặt nước dưới tác động dòng chảy phẳng:
        x += (v * cos(psi) + v_current_x) * dt
        y += (v * sin(psi) + v_current_y) * dt
        psi = wrap_to_pi(psi + w * dt)
    Trả về lịch sử `[(t, x, y, psi, vx, e_y), ...]`.
    """
    x, y, psi = float(init_pose[0]), float(init_pose[1]), float(init_pose[2])
    history: List[Tuple[float, float, float, float, float, float]] = []
    t = 0.0
    for _ in range(steps):
        res = core.step(robot_pose=(x, y, psi), now_sec=t, dt_override=dt)
        x += (res.vx * math.cos(psi) + v_current_x) * dt
        y += (res.vx * math.sin(psi) + v_current_y) * dt
        psi = wrap_to_pi(psi + res.wz * dt)
        history.append((t, x, y, psi, res.vx, res.cross_track_error_m))
        t = round(t + dt, 6)
    return history


def test_zero_numpy_dependency_in_guidance_node() -> None:
    """Xác nhận `guidance_node.py` hoàn toàn không import `numpy`."""
    tree = ast.parse(GUIDANCE_SRC.read_text(encoding="utf-8"))
    imported_roots = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                imported_roots.add(alias.name.split(".")[0])
        elif isinstance(node, ast.ImportFrom) and node.module:
            imported_roots.add(node.module.split(".")[0])

    assert "numpy" not in imported_roots


def test_forward_ilos_monotonic_and_eliminates_cross_current_drift() -> None:
    """
    (a) Kiểm chứng Forward ILOS:
      1. Khi không có dòng chảy (`ki=0` LOS cơ sở), `e_y -> 0` đơn điệu chặt chẽ.
      2. Dưới dòng chảy ngang không đổi `v_current_y = +0.15 m/s`, Forward ILOS (`ki=0.08`)
         hội tụ đơn điệu từ `e_y = +0.45 m` xuống `|e_y| < 0.03 m` và bù góc crab `psi < 0`.
    """
    # 1. Hội tụ đơn điệu không dòng chảy từ e_y = +0.45 m
    core_no_curr = GuidanceLawCore(GuidanceConfig(ki_sideslip=0.0, goal_decel_dist_m=0.0))
    core_no_curr.set_path([(0.0, 0.0, 0.0), (50.0, 0.0, 0.0)])
    hist_clean = _simulate_kinematics(core_no_curr, init_pose=(0.0, 0.45, 0.0), steps=300)

    ey_clean = [row[5] for row in hist_clean]
    for k in range(1, len(ey_clean)):
        assert ey_clean[k] <= ey_clean[k - 1] + 1.0e-6
        assert ey_clean[k] >= -1.0e-4
    assert abs(ey_clean[-1]) < 0.005

    # 2. Dưới dòng chảy ngang v_current_y = +0.15 m/s (bắt đầu từ e_y = +0.45 m):
    # Sau quá độ quay mũi ban đầu (~0.75 s từ psi=0, v=0), e_y giảm đơn điệu mượt mà
    # không vọt lố và triệt tiêu sai số xác lập |e_y| < 0.03 m!
    core_ilos = GuidanceLawCore(GuidanceConfig(goal_decel_dist_m=0.0))
    core_ilos.set_path([(0.0, 0.0, 0.0), (60.0, 0.0, 0.0)])
    hist_curr = _simulate_kinematics(
        core_ilos,
        init_pose=(0.0, 0.45, 0.0),
        steps=1000,  # 50 s @ 20 Hz
        dt=0.05,
        v_current_y=0.15,
    )

    ey_curr = [row[5] for row in hist_curr]
    # Từ bước thứ 20 (t = 1.0 s, khi mũi tàu đã hướng vào đường đi) trở đi, e_y giảm đơn điệu về 0
    for k in range(20, len(ey_curr)):
        assert ey_curr[k] <= ey_curr[k - 1] + 1.0e-4
        assert ey_curr[k] >= -0.005
    # Sai số lệch ngang trạng thái xác lập trong 5 giây cuối < 0.03 m
    for _, _, y_pos, psi_end, vx_end, ey_end in hist_curr[-100:]:
        assert abs(ey_end) < 0.03
        assert abs(y_pos) < 0.03
        assert vx_end > 0.70
        # Mũi tàu phải nghiêng sang phải (psi < -0.15 rad) để chống dòng đẩy +Y
        assert psi_end < -0.15

    # Đối chứng: nếu tắt tích phân (ki = 0), dòng 0.15 m/s gây trôi xác lập ~0.22 m >> 0.03 m
    core_no_ki = GuidanceLawCore(GuidanceConfig(ki_sideslip=0.0, goal_decel_dist_m=0.0))
    core_no_ki.set_path([(0.0, 0.0, 0.0), (60.0, 0.0, 0.0)])
    hist_no_ki = _simulate_kinematics(
        core_no_ki,
        init_pose=(0.0, 0.0, 0.0),
        steps=600,
        dt=0.05,
        v_current_y=0.15,
    )
    assert abs(hist_no_ki[-1][5]) > 0.15


def test_reverse_ilos_stability_without_singularity_spinout() -> None:
    """
    (b) Kiểm chứng Reverse ILOS (`dir = -1`, `v < 0`):
      - Phát hiện đúng `direction == -1` từ tích vô hướng `(dx, dy) . (cos(yaw_k), sin(yaw_k)) < 0`.
      - Tàu lùi dọc theo đoạn `(0, 0) -> (25, 0)` với mũi hướng `-X` (`yaw = pi`), vận tốc `v < 0`,
        hội tụ đơn điệu về `|e_y| < 0.03 m` cả khi tĩnh lẫn khi có dòng chảy ngang `0.10 m/s`,
        và tuyệt đối không bị quay vòng 180° (Reverse Singularity spinout).
    """
    # 1. Bám lùi không dòng chảy (ki=0 -> đơn điệu chặt chẽ) với mũi hướng -X (yaw = pi)
    rev_path = [(0.0, 0.0, math.pi), (25.0, 0.0, math.pi)]
    core_rev_clean = GuidanceLawCore(GuidanceConfig(ki_sideslip=0.0, goal_decel_dist_m=0.0))
    assert core_rev_clean.set_path(rev_path) == 1
    assert core_rev_clean.segments[0].direction == -1

    hist_rev_clean = _simulate_kinematics(
        core_rev_clean,
        init_pose=(0.0, 0.40, math.pi),
        steps=500,
        dt=0.05,
    )
    ey_rev_clean = [row[5] for row in hist_rev_clean]
    for k in range(1, len(ey_rev_clean)):
        assert ey_rev_clean[k] <= ey_rev_clean[k - 1] + 1.0e-6
    assert abs(ey_rev_clean[-1]) < 0.01

    # 2. Bám lùi đầy đủ ILOS (ki=0.08) dưới dòng chảy ngang v_current_y = +0.10 m/s
    core_rev = GuidanceLawCore(GuidanceConfig(goal_decel_dist_m=0.0))
    core_rev.set_path(rev_path)
    hist_rev = _simulate_kinematics(
        core_rev,
        init_pose=(0.0, 0.35, math.pi),
        steps=1100,  # 55 s @ 20 Hz
        dt=0.05,
        v_current_y=0.10,
    )

    for _, _, _, psi_val, vx_val, _ in hist_rev[5:]:
        # Luôn chạy lùi (vx < 0) và bị kẹp độ lớn <= v_rev_max = 0.32 m/s
        assert -0.32 - 1.0e-6 <= vx_val < 0.0
        # Không bao giờ bị spinout lật mũi về hướng +X (góc lệch so với pi luôn < 70 deg)
        assert abs(wrap_to_pi(psi_val - math.pi)) < math.radians(70.0)

    for _, x_end, y_end, _, vx_end, ey_end in hist_rev[-80:]:
        assert x_end > 10.0  # Thực sự lùi tiến về phía +X theo đoạn P_0 -> P_1
        assert abs(ey_end) < 0.03
        assert abs(y_end) < 0.03
        assert math.isclose(vx_end, -0.32, abs_tol=1.0e-3)


def test_reeds_shepp_cusp_detection_and_smooth_stop_before_reversal() -> None:
    """
    Kiểm chứng Reeds-Shepp Cusp Detector:
      - Quỹ đạo K-turn gồm nhánh tiến `(0,0,0) -> (2.4,0,0)` (`dir = +1`), đỉnh cusp tại `(2.4, 0)`,
        và nhánh lùi `(2.4,0,0) -> (0.4, -0.25, 0)` (`dir = -1`, mũi tàu vẫn hướng `0` nhưng lùi về `-X`).
      - Tàu tăng tốc tiến, giảm tốc mượt khi tới đỉnh cusp về `|v| < 0.05 m/s` TRƯỚC khi đổi dấu sang `v < 0`.
    """
    kturn_path = [
        (0.0, 0.0, 0.0),
        (1.2, 0.0, 0.0),
        (2.4, 0.0, 0.0),       # Đỉnh đảo chiều (Cusp)
        (1.4, -0.12, 0.0),     # Lùi (dx < 0 trong khi yaw = 0 -> dot < 0 -> dir = -1)
        (0.4, -0.25, 0.0),
    ]
    core = GuidanceLawCore()
    assert core.set_path(kturn_path) == 4
    assert [s.direction for s in core.segments] == [1, 1, -1, -1]
    assert core.get_cusp_indices() == [1]

    x, y, psi = 0.0, 0.0, 0.0
    dt = 0.05
    velocities: List[float] = []
    modes: List[str] = []
    directions: List[int] = []

    for step_idx in range(260):
        t = step_idx * dt
        res = core.step(robot_pose=(x, y, psi), now_sec=t, dt_override=dt)
        x += res.vx * math.cos(psi) * dt
        y += res.vx * math.sin(psi) * dt
        psi = wrap_to_pi(psi + res.wz * dt)
        velocities.append(res.vx)
        modes.append(res.mode)
        directions.append(res.direction)

    # Đã đi cả nhánh tiến (> +0.5 m/s) lẫn nhánh lùi (< -0.25 m/s)
    assert max(velocities) > 0.50
    assert min(velocities) < -0.25
    assert MODE_ILOS_FORWARD in modes
    assert MODE_ILOS_REVERSE in modes

    # Tại thời điểm chuyển từ nhánh tiến (dir = +1) sang nhánh lùi (dir = -1), |v| < 0.05 m/s
    sign_flip_indices = [
        i for i in range(1, len(directions)) if directions[i] != directions[i - 1]
    ]
    assert len(sign_flip_indices) == 1
    flip_i = sign_flip_indices[0]
    assert abs(velocities[flip_i - 1]) < 0.05
    assert abs(velocities[flip_i]) < 0.05

    # Mọi bước chuyển vận tốc tuân thủ giới hạn gia tốc ax_max = 0.80 m/s^2 (|dv| <= 0.04 m/s)
    for i in range(1, len(velocities)):
        assert abs(velocities[i] - velocities[i - 1]) <= core.config.ax_max * dt + 1.0e-6


def test_conditional_anti_windup_prevents_overshoot_from_far_offset() -> None:
    """
    (c) Kiểm chứng Conditional Anti-Windup khi xuất phát rất xa đường đi (`e_y = 2.0 m > 0.60 m`):
      - Khi `|e_y| > 0.60 m`, `z_int` giữ nguyên bằng `0.0` (không tích lũy sai số lớn).
      - Vọt lố qua trục `y = 0` cực nhỏ (`< 0.04 m`) và nhỏ hơn hẳn so với bộ tích phân không khóa.
    """
    core_aw = GuidanceLawCore(GuidanceConfig(anti_windup_emax_m=0.60, goal_decel_dist_m=0.0))
    core_aw.set_path([(0.0, 0.0, 0.0), (60.0, 0.0, 0.0)])

    x, y, psi = 0.0, 2.0, 0.0
    dt = 0.05
    ys_aw: List[float] = []
    for k in range(650):
        res = core_aw.step(robot_pose=(x, y, psi), now_sec=k * dt, dt_override=dt)
        if abs(res.cross_track_error_m) > 0.60 + 1.0e-6:
            assert res.z_int == 0.0
        x += res.vx * math.cos(psi) * dt
        y += res.vx * math.sin(psi) * dt
        psi = wrap_to_pi(psi + res.wz * dt)
        ys_aw.append(y)

    overshoot_aw = abs(min(0.0, min(ys_aw)))
    assert overshoot_aw < 0.04
    assert abs(ys_aw[-1]) < 0.01

    # So sánh với bộ tích phân tuyến tính không khóa anti-windup (bị tích phân lớn từ y=2.0 m)
    core_unclamped = GuidanceLawCore(
        GuidanceConfig(anti_windup_emax_m=100.0, ki_sideslip=0.35, goal_decel_dist_m=0.0)
    )
    core_unclamped.set_path([(0.0, 0.0, 0.0), (40.0, 0.0, 0.0)])
    hist_unclamped = _simulate_kinematics(core_unclamped, init_pose=(0.0, 2.0, 0.0), steps=400)
    overshoot_unclamped = abs(min(0.0, min(row[2] for row in hist_unclamped)))

    core_clamped_same_ki = GuidanceLawCore(
        GuidanceConfig(anti_windup_emax_m=0.60, ki_sideslip=0.35, goal_decel_dist_m=0.0)
    )
    core_clamped_same_ki.set_path([(0.0, 0.0, 0.0), (40.0, 0.0, 0.0)])
    hist_clamped_same_ki = _simulate_kinematics(
        core_clamped_same_ki, init_pose=(0.0, 2.0, 0.0), steps=400
    )
    overshoot_clamped_same_ki = abs(min(0.0, min(row[2] for row in hist_clamped_same_ki)))
    assert overshoot_clamped_same_ki < overshoot_unclamped


def test_mrpp_speed_governor_trash_ramp_curvature_and_reverse_cap() -> None:
    """
    (d) Kiểm chứng MRPP Speed Governor:
      - Giảm tốc tuyến tính chính xác từ `v_cruise = 0.75 m/s` (`d >= 2.2 m`) về
        `v_capture = 0.25 m/s` (`d <= 0.65 m`) để nén sóng mũi (`Fn << 0.1`).
      - Kẹp tốc độ lùi `<= 0.32 m/s`.
      - Ước lượng đúng độ cong cung tròn bán kính `r_min = 0.45 m` (`|kappa| = 1/0.45`)
        và giảm tốc tỉ lệ `v_cruise * (kappa_thresh / |kappa|)` (kẹp dưới `>= 0.15 m/s`).
    """
    core = GuidanceLawCore(GuidanceConfig(enable_coaxial_capture=False, goal_decel_dist_m=0.0))

    # 1. Kiểm tra đường dốc tuyến tính theo khoảng cách tới rác d
    assert math.isclose(core.compute_mrpp_speed(0.0, trash_dist_m=None, direction=1), 0.75)
    assert math.isclose(core.compute_mrpp_speed(0.0, trash_dist_m=3.00, direction=1), 0.75)
    assert math.isclose(core.compute_mrpp_speed(0.0, trash_dist_m=2.20, direction=1), 0.75)

    # Trung điểm d = (2.20 + 0.65) / 2 = 1.425 m -> v = (0.75 + 0.25) / 2 = 0.50 m/s
    assert math.isclose(
        core.compute_mrpp_speed(0.0, trash_dist_m=1.425, direction=1),
        0.50,
        abs_tol=1.0e-9,
    )
    # Điểm 25%: d = 0.65 + 0.25 * 1.55 = 1.0375 m -> v = 0.25 + 0.25 * 0.50 = 0.375 m/s
    assert math.isclose(
        core.compute_mrpp_speed(0.0, trash_dist_m=1.0375, direction=1),
        0.375,
        abs_tol=1.0e-9,
    )
    # Bên trong vùng vớt d <= 0.65 m -> giữ cứng v_capture = 0.25 m/s
    assert math.isclose(core.compute_mrpp_speed(0.0, trash_dist_m=0.65, direction=1), 0.25)
    assert math.isclose(core.compute_mrpp_speed(0.0, trash_dist_m=0.20, direction=1), 0.25)

    # 2. Kẹp trần tốc độ lùi <= 0.32 m/s
    assert math.isclose(core.compute_mrpp_speed(0.0, trash_dist_m=None, direction=-1), 0.32)
    assert math.isclose(core.compute_mrpp_speed(0.0, trash_dist_m=2.50, direction=-1), 0.32)
    # Nếu vừa lùi vừa gần rác (< 0.65 m), min(0.25, 0.32) = 0.25 <= 0.32
    assert core.compute_mrpp_speed(0.0, trash_dist_m=0.50, direction=-1) <= 0.32

    # 3. Ước lượng độ cong cung tròn R = r_min = 0.45 m và giảm tốc độ cong
    r_arc = 0.45
    arc_poses: List[Tuple[float, float, float]] = []
    for i in range(45):
        theta = i * 0.08
        px = r_arc * math.sin(theta)
        py = r_arc * (1.0 - math.cos(theta))
        arc_poses.append((px, py, theta))
    core.set_path(arc_poses)

    kappa_est = core.estimate_lookahead_curvature(0.0, 0.0)
    assert math.isclose(kappa_est, 1.0 / r_arc, rel_tol=0.03)

    expected_v_curv = max(0.15, 0.75 * (core.config.kappa_thresh / kappa_est))
    assert math.isclose(
        core.compute_mrpp_speed(kappa_est, trash_dist_m=None, direction=1),
        expected_v_curv,
        abs_tol=1.0e-6,
    )
    # Độ cong cực gắt (kappa = 10.0 1/m) -> kẹp sàn >= 0.15 m/s
    assert math.isclose(core.compute_mrpp_speed(10.0, trash_dist_m=None, direction=1), 0.15)

    # 4. Mô phỏng vòng kín tiến lại gần mảnh rác cố định tại (4.0, 0.0) với MRPP
    core.set_path([(0.0, 0.0, 0.0), (10.0, 0.0, 0.0)])
    x, y, psi = 0.0, 0.0, 0.0
    dt = 0.05
    inside_capture_speeds: List[float] = []
    for k in range(180):
        t = k * dt
        dist_to_trash = math.hypot(4.0 - x, 0.0 - y)
        if x <= 4.0:
            core.update_trash_observation(distance_m=dist_to_trash, now_sec=t)
        res = core.step(robot_pose=(x, y, psi), now_sec=t, dt_override=dt)
        if x <= 3.95 and dist_to_trash <= 0.65:
            assert math.isclose(res.v_raw, 0.25, abs_tol=1.0e-6)
            inside_capture_speeds.append(res.vx)
        x += res.vx * math.cos(psi) * dt
        y += res.vx * math.sin(psi) * dt
        psi = wrap_to_pi(psi + res.wz * dt)

    assert inside_capture_speeds
    assert math.isclose(inside_capture_speeds[-1], 0.25, abs_tol=0.02)


def test_coaxial_visual_servoing_hysteresis_deadband_saturation_and_emergency_stop() -> None:
    """
    (e) Kiểm chứng 4 lớp chống chattering của Co-axial Hull Visual Servoing & Safety Interlock:
      1. Lọc thông thấp `pan_angle_rad` với `alpha_hull = 0.25`.
      2. Trễ Schmitt: vào `PIVOT_TURN` (`v = 0`) khi `|phi_cam_filt| > 32 deg`,
         giữ `PIVOT_TURN` ở `28 deg`, thoát về `v = 0.25 m/s` chỉ khi `< 25 deg`.
      3. Vùng chết `|heading_err| <= 3.5 deg` -> `w_raw = 0.0`.
      4. Bão hòa mượt lớp biên `18.0 deg` -> `w_raw = wz_max * clamp(err / 18 deg, -1, 1)`.
      5. `person_alert == True` và `STATUS_FAULT` cắt tức thời `vx = 0.0, wz = 0.0` không trễ,
         và `POST_CAPTURE_360_SCAN` nhường quyền xuất `/cmd_vel` sạch sẽ.
    """
    core = GuidanceLawCore()

    # 1. Kiểm tra bộ lọc thông thấp alpha_hull = 0.25 trên pan_angle_rad
    step_in = math.radians(40.0)
    f1 = core.update_mount_state(step_in)
    assert math.isclose(f1, 0.25 * step_in, abs_tol=1.0e-9)
    f2 = core.update_mount_state(step_in)
    assert math.isclose(f2, (0.25 + 0.75 * 0.25) * step_in, abs_tol=1.0e-9)

    # Đặt mục tiêu CLASS_TRASH ở khoảng cách 1.0 m (<= visual_capture_dist_m = 1.4 m)
    core.ingest_env_objects(
        objects=[_MockDetectedObject(class_id=CLASS_TRASH, x_m=0.86, y_m=0.0, range_valid=True)],
        frame_id="camera_link",
        now_sec=1.0,
    )
    assert core.latest_trash is not None
    assert core.latest_trash.distance_m <= 1.40

    # 2. Kiểm tra trễ Schmitt (Hysteresis 32.0 deg / 25.0 deg)
    # 2a. Góc lọc 30.0 deg (<= 32 deg) -> chưa vào PIVOT_TURN, vẫn tiến thu gom v_raw = 0.25 m/s
    core.phi_cam_filt = math.radians(30.0)
    res_30 = core.step(robot_pose=(0.0, 0.0, 0.0), now_sec=1.05, dt_override=0.05)
    assert res_30.mode == MODE_VISUAL_CAPTURE
    assert res_30.in_pivot_turn is False
    assert math.isclose(res_30.v_raw, 0.25, abs_tol=1.0e-9)

    # 2b. Vượt ngưỡng 32.0 deg (33.5 deg) -> vào PIVOT_TURN (v_raw = 0.0)
    core.phi_cam_filt = math.radians(33.5)
    res_33 = core.step(robot_pose=(0.0, 0.0, 0.0), now_sec=1.10, dt_override=0.05)
    assert res_33.mode == MODE_VISUAL_PIVOT
    assert res_33.in_pivot_turn is True
    assert res_33.v_raw == 0.0

    # 2c. Giảm xuống vùng trễ 28.0 deg (vẫn >= 25.0 deg) -> GIỮ NGUYÊN PIVOT_TURN (v_raw = 0.0)
    core.phi_cam_filt = math.radians(28.0)
    res_28 = core.step(robot_pose=(0.0, 0.0, 0.0), now_sec=1.15, dt_override=0.05)
    assert res_28.mode == MODE_VISUAL_PIVOT
    assert res_28.in_pivot_turn is True
    assert res_28.v_raw == 0.0

    # 2d. Giảm xuống dưới 25.0 deg (24.0 deg) -> THOÁT PIVOT_TURN về v_raw = v_capture = 0.25 m/s
    core.phi_cam_filt = math.radians(24.0)
    res_24 = core.step(robot_pose=(0.0, 0.0, 0.0), now_sec=1.20, dt_override=0.05)
    assert res_24.mode == MODE_VISUAL_CAPTURE
    assert res_24.in_pivot_turn is False
    assert math.isclose(res_24.v_raw, 0.25, abs_tol=1.0e-9)

    # 3. Kiểm tra vùng chết Deadband (|heading_err| <= 3.5 deg -> w_raw = 0.0)
    for deg_in_db in (0.0, 2.0, -3.49, 3.5):
        core.phi_cam_filt = math.radians(deg_in_db)
        _, w_db, _, _ = core.compute_coaxial_visual_command()
        assert w_db == 0.0

    # 4. Kiểm tra hàm bão hòa lớp biên mượt (saturation 18.0 deg, không dùng sign() giật cục)
    core.phi_cam_filt = math.radians(9.0)
    _, w_half, _, _ = core.compute_coaxial_visual_command()
    assert math.isclose(w_half, 0.5 * core.config.wz_max, abs_tol=1.0e-9)

    core.phi_cam_filt = math.radians(-9.0)
    _, w_neg_half, _, _ = core.compute_coaxial_visual_command()
    assert math.isclose(w_neg_half, -0.5 * core.config.wz_max, abs_tol=1.0e-9)

    core.phi_cam_filt = math.radians(27.0)
    _, w_sat_pos, _, _ = core.compute_coaxial_visual_command()
    assert math.isclose(w_sat_pos, core.config.wz_max, abs_tol=1.0e-9)

    core.phi_cam_filt = math.radians(-27.0)
    _, w_sat_neg, _, _ = core.compute_coaxial_visual_command()
    assert math.isclose(w_sat_neg, -core.config.wz_max, abs_tol=1.0e-9)

    # 5. Kiểm tra khóa an toàn person_alert & STATUS_FAULT cắt về 0 TỨC THỜI (bỏ qua trễ slew!)
    core.update_trash_observation(None, now_sec=2.0)
    core.set_path([(0.0, 0.0, 0.0), (20.0, 0.0, 0.0)])
    # Tăng tốc lên tốc độ hành trình
    for idx in range(25):
        r_cruise = core.step(robot_pose=(0.0, 0.3, 0.0), now_sec=2.0 + idx * 0.05, dt_override=0.05)
    assert r_cruise.vx > 0.70
    assert abs(r_cruise.wz) > 0.30

    # Phát hiện người trên kênh (person_alert = True) -> dừng ngay về (0.0, 0.0) trong 1 tick!
    core.update_safety_state(person_alert=True, system_status=STATUS_RUNNING)
    r_stop = core.step(robot_pose=(1.0, 0.3, 0.0), now_sec=3.5, dt_override=0.05)
    assert r_stop.mode == MODE_EMERGENCY_STOP
    assert r_stop.should_publish is True
    assert r_stop.vx == 0.0 and r_stop.wz == 0.0
    assert core.current_vx == 0.0 and core.current_wz == 0.0

    # Hết cảnh báo người -> tăng tốc mềm trở lại từ 0.0 (không vọt ga lại 0.75 m/s)
    core.update_safety_state(person_alert=False, system_status=STATUS_RUNNING)
    r_resume = core.step(robot_pose=(1.0, 0.0, 0.0), now_sec=3.55, dt_override=0.05)
    assert math.isclose(r_resume.vx, core.config.ax_max * 0.05, abs_tol=1.0e-9)

    # Lỗi phần cứng camera AI (STATUS_FAULT) -> cũng cắt tức thời về (0.0, 0.0)
    core.update_safety_state(person_alert=False, system_status=STATUS_FAULT)
    r_fault = core.step(robot_pose=(1.0, 0.0, 0.0), now_sec=3.60, dt_override=0.05)
    assert r_fault.mode == MODE_EMERGENCY_STOP
    assert r_fault.vx == 0.0 and r_fault.wz == 0.0

    # 6. Nhường quyền điều khiển /cmd_vel sạch sẽ khi mission_manager quét xác nhận 360°
    core.update_safety_state(person_alert=False, system_status=STATUS_RUNNING)
    core.update_mission_state(MISSION_STATE_SCAN_360)
    r_scan = core.step(robot_pose=(1.0, 0.0, 0.0), now_sec=3.65, dt_override=0.05)
    assert r_scan.mode == MODE_YIELD_SCAN_360
    assert r_scan.should_publish is False
    assert r_scan.vx == 0.0 and r_scan.wz == 0.0


def test_reverse_large_misalignment_and_goal_arrival_tolerances() -> None:
    """
    Kiểm chứng bổ sung:
      1. Xuất phát bám lùi khi góc mũi lệch lớn (130 deg) + dòng chảy ngang 0.15 m/s:
         tàu tự xoay chỉnh hướng trước rồi mới lùi, hội tụ |e_y| < 0.03 m không spinout.
      2. Cập đích cuối của quỹ đạo /plan trong dung sai Nav2 SimpleGoalChecker (< 0.20 m, < 0.20 rad).
    """
    # 1. Bám lùi dưới dòng chảy ngang 0.15 m/s khi góc mũi ban đầu lệch lớn khỏi pi
    rev_path = [(0.0, 0.0, math.pi), (30.0, 0.0, math.pi)]
    core_rev = GuidanceLawCore(GuidanceConfig(goal_decel_dist_m=0.0))
    core_rev.set_path(rev_path)
    hist_rev = _simulate_kinematics(
        core_rev,
        init_pose=(0.0, -0.40, math.radians(50.0)),  # Lệch 130 deg so với hướng mũi chuẩn pi!
        steps=1300,
        dt=0.05,
        v_current_y=0.15,
    )
    for _, x_end, y_end, _, vx_end, ey_end in hist_rev[-60:]:
        assert x_end > 12.0
        assert vx_end < -0.25
        assert abs(ey_end) < 0.03
        assert abs(y_end) < 0.03

    # 2. Cập đích cuối và căn chỉnh góc yaw đích khớp SimpleGoalChecker (0.20 m / 0.20 rad)
    goal_yaw = math.radians(45.0)
    core_goal = GuidanceLawCore()
    core_goal.set_path([(0.0, 0.0, 0.0), (3.0, 0.0, goal_yaw)])
    hist_goal = _simulate_kinematics(core_goal, init_pose=(0.0, 0.20, 0.0), steps=250, dt=0.05)
    _, xf, yf, psif, vxf, _ = hist_goal[-1]
    assert math.hypot(xf - 3.0, yf - 0.0) < 0.20
    assert abs(wrap_to_pi(goal_yaw - psif)) < 0.20
    assert abs(vxf) < 1.0e-4


def test_stage2_target_lock_ignores_closer_bystander_clears_and_expires() -> None:
    """
    Kiểm chứng khóa mục tiêu IACO Stage 2 (`/usv/target_trash_pose`):
      1. Khi có đồng thời 2 mảnh rác trong tầm `visual_capture_dist_m = 1.40 m`:
         - Rác vãng lai (bystander) gần hơn ở `0.75 m` lệch phải (`y_base = -0.51 m`)
         - Mục tiêu Stage 2 đã khóa ở `1.15 m` lệch trái nhẹ (`y_base = +0.22 m`)
         -> Khi chưa khóa: chọn mảnh gần nhất (`0.75 m`).
         -> Khi đã khóa mục tiêu Stage 2: ưu tiên bám đúng mục tiêu khóa (`1.15 m`),
            không bị mảnh `0.75 m` cướp lái, kể cả khi mục tiêu khóa tạm khuất 1 nhịp!
      2. Khi hết hạn `target_lock_timeout_sec = 3.0 s`: tự động nhả khóa, quay về chọn rác gần nhất.
      3. Khi xóa khóa (`None`, `NaN`, hoặc vào `POST_CAPTURE_360_SCAN`): mở khóa ngay lập tức.
    """
    core = GuidanceLawCore()
    assert math.isclose(core.config.visual_capture_dist_m, 1.40, abs_tol=1.0e-9)
    assert math.isclose(core.config.target_lock_match_radius_m, 0.65, abs_tol=1.0e-9)
    assert math.isclose(core.config.target_lock_timeout_sec, 3.0, abs_tol=1.0e-9)

    robot_pose = (2.0, 0.0, 0.0)  # camera_x_mount_m = 0.14 m, pan = 0.0 rad

    # Bystander: base_link = (0.55, -0.51) -> dist = hypot(0.55, -0.51) = 0.7501 m
    bystander_obj = _MockDetectedObject(
        class_id=CLASS_TRASH,
        track_id=10,
        x_m=0.55 - core.config.camera_x_mount_m,
        y_m=-0.51,
        range_valid=True,
    )
    # Locked Stage 2 target: base_link = (1.1288, +0.22) -> dist = hypot(1.1288, 0.22) = 1.1500 m
    # Trên khung map (robot ở x=2.0, y=0.0, yaw=0.0): (3.1288, 0.22)
    locked_xb = 1.1288
    locked_yb = 0.22
    locked_map_xy = (robot_pose[0] + locked_xb, robot_pose[1] + locked_yb)
    stage2_obj = _MockDetectedObject(
        class_id=CLASS_TRASH,
        track_id=20,
        x_m=locked_xb - core.config.camera_x_mount_m,
        y_m=locked_yb,
        range_valid=True,
    )

    # 1. Chưa có khóa mục tiêu -> chọn mảnh rác gần nhất (bystander ở ~0.75 m, y_base < 0)
    obs_unlocked = core.ingest_env_objects(
        objects=[bystander_obj, stage2_obj],
        frame_id="camera_link",
        robot_pose=robot_pose,
        now_sec=10.0,
    )
    assert obs_unlocked is not None
    assert math.isclose(obs_unlocked.distance_m, 0.75, abs_tol=0.01)
    assert obs_unlocked.y_base_m < -0.45

    # 2. Kích hoạt khóa mục tiêu Stage 2 tại (3.1288, 0.22) ở t = 10.1 s
    core.update_locked_target(locked_map_xy[0], locked_map_xy[1], now_sec=10.1)
    assert core.locked_target_map == locked_map_xy

    # Ngay cả trước khi frame camera mới tới, step() phải loại bỏ ngay bystander cũ ngoài bán kính 0.65 m
    core.set_path([(2.0, 0.0, 0.0), (5.0, 0.0, 0.0)])
    res_pre_frame = core.step(robot_pose=robot_pose, now_sec=10.12, dt_override=0.05)
    assert res_pre_frame.mode == MODE_ILOS_FORWARD

    # Khi cả 2 mảnh cùng xuất hiện trong camera -> chọn đúng mảnh Stage 2 ở ~1.15 m (y_base = +0.22 > 0)
    obs_locked = core.ingest_env_objects(
        objects=[bystander_obj, stage2_obj],
        frame_id="camera_link",
        robot_pose=robot_pose,
        now_sec=10.2,
    )
    assert obs_locked is not None
    assert math.isclose(obs_locked.distance_m, 1.15, abs_tol=0.01)
    assert math.isclose(obs_locked.y_base_m, locked_yb, abs_tol=1.0e-6)

    res_vis = core.step(robot_pose=robot_pose, now_sec=10.25, dt_override=0.05)
    assert res_vis.mode == MODE_VISUAL_CAPTURE
    # Mục tiêu khóa nằm bên trái (+y) nên góc lệch hướng dương (không bị kéo sang phải bởi bystander!)
    assert res_vis.heading_error_rad > 0.0

    # 3. Mục tiêu khóa tạm khuất 1 frame trong khi bystander 0.75 m vẫn nằm trong khung hình (t = 10.5 s)
    # -> tiếp tục lờ đi bystander, không cho phép bystander cướp chế độ VISUAL_CAPTURE!
    obs_occluded = core.ingest_env_objects(
        objects=[bystander_obj],
        frame_id="camera_link",
        robot_pose=robot_pose,
        now_sec=10.5,
    )
    assert obs_occluded is None
    res_keep_plan = core.step(robot_pose=robot_pose, now_sec=10.55, dt_override=0.05)
    assert res_keep_plan.mode == MODE_ILOS_FORWARD

    # 4. Quá thời gian target_lock_timeout_sec = 3.0 s (t = 13.2 s > 10.1 + 3.0) -> tự hết hạn khóa
    obs_expired = core.ingest_env_objects(
        objects=[bystander_obj],
        frame_id="camera_link",
        robot_pose=robot_pose,
        now_sec=13.2,
    )
    assert core.locked_target_map is None
    assert obs_expired is not None
    assert math.isclose(obs_expired.distance_m, 0.75, abs_tol=0.01)

    # 5. Kiểm tra mở khóa tường minh bằng None, NaN và khi chuyển sang POST_CAPTURE_360_SCAN
    core.update_locked_target(locked_map_xy[0], locked_map_xy[1], now_sec=15.0)
    assert core.locked_target_map is not None
    core.update_locked_target(None, None, now_sec=15.1)
    assert core.locked_target_map is None

    obs_after_clear = core.ingest_env_objects(
        objects=[bystander_obj, stage2_obj],
        frame_id="camera_link",
        robot_pose=robot_pose,
        now_sec=15.2,
    )
    assert obs_after_clear is not None
    assert math.isclose(obs_after_clear.distance_m, 0.75, abs_tol=0.01)

    core.update_locked_target(locked_map_xy[0], locked_map_xy[1], now_sec=16.0)
    core.update_locked_target(float("nan"), 0.0, now_sec=16.1)
    assert core.locked_target_map is None

    core.update_locked_target(locked_map_xy[0], locked_map_xy[1], now_sec=17.0)
    assert core.locked_target_map is not None
    core.update_mission_state(MISSION_STATE_SCAN_360)
    assert core.locked_target_map is None


def test_bow_corridor_shore_emergency_ignores_side_bank_and_allows_reverse() -> None:
    """Bờ ngang mạn không phanh oan; bờ trước mũi cắt chiều tiến vx > 0 nhưng vẫn cho lùi vx < 0."""
    from dataclasses import dataclass, field

    @dataclass
    class _Pt:
        x: float
        y: float

    @dataclass
    class _Contour:
        mask_valid: bool = True
        boundary_points_m: list = field(default_factory=list)

    core = GuidanceLawCore(GuidanceConfig(rear_gate_enabled=False))
    core.set_path([(0.0, 0.0, 0.0), (10.0, 0.0, 0.0)])

    # 1. Bờ song song bên mạn (|y_base| = 0.55 > 0.35 m) -> không kích phanh
    core.ingest_shorelines([_Contour(boundary_points_m=[_Pt(x=0.50, y=0.55)])], frame_id="base_link")
    assert core.latest_shore_dist_m is None
    r_side = core.step(robot_pose=(0.0, 0.0, 0.0), now_sec=1.0, dt_override=0.05)
    assert r_side.shore_emergency is False and r_side.vx > 0.0

    # 2. Bờ chắn ngay trước mũi (x_base = 0.60 -> d_shore = 0.325 < 0.45 m) -> cắt vx > 0
    core.ingest_shorelines([_Contour(boundary_points_m=[_Pt(x=0.60, y=0.10)])], frame_id="base_link", now_sec=1.02)
    assert math.isclose(core.latest_shore_dist_m or 0.0, 0.325, abs_tol=1e-6)
    r_bow = core.step(robot_pose=(0.0, 0.0, 0.0), now_sec=1.05, dt_override=0.05)
    assert r_bow.shore_emergency is True and r_bow.vx == 0.0

    # 3. Khi quỹ đạo yêu cầu lùi (hướng đuôi về đích) -> vẫn cho vx < 0 để thoát bờ!
    core.set_path([(0.0, 0.0, 0.0), (-5.0, 0.0, 0.0)])
    r_rev = core.step(robot_pose=(0.0, 0.0, 0.0), now_sec=1.10, dt_override=0.05)
    assert r_rev.shore_emergency is True
    assert r_rev.vx < 0.0

    # 4. Khi hành lang mũi đã trống (hoặc quá hạn > 0.8s) -> tự nhả shore_emergency = False
    core.ingest_shorelines([], frame_id="base_link", now_sec=1.15)
    core.set_path([(0.0, 0.0, 0.0), (10.0, 0.0, 0.0)])
    r_clear = core.step(robot_pose=(0.0, 0.0, 0.0), now_sec=1.20, dt_override=0.05)
    r_clear_2 = core.step(robot_pose=(0.0, 0.0, 0.0), now_sec=1.25, dt_override=0.05)
    assert r_clear.shore_emergency is False and r_clear_2.vx > 0.0


