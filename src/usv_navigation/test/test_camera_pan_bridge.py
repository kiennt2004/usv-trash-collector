"""Unit tests bằng Python thuần cho cầu nối Servo ST3215 & Tri nhận Camera AI Thực."""

from __future__ import annotations

import ast
from dataclasses import dataclass, field
import math
from pathlib import Path
import struct
from typing import List

from usv_navigation.camera_pan_bridge_node import (
    CLASS_OBSTACLE,
    CLASS_TRASH,
    PAN_MODE_EXTERNAL,
    PAN_MODE_IBVS,
    PAN_MODE_SWEEP,
    STATE_SCAN_360,
    STATUS_FAULT,
    STATUS_RUNNING,
    PanControllerConfig,
    PanControllerCore,
    PerceptionBridgeConfig,
    PerceptionBridgeCore,
    SimPanServo,
    pack_pointcloud2_bytes,
)

PKG_ROOT = Path(__file__).resolve().parent.parent


# ============================================================================
# Các cấu trúc giả lập nhẹ thay thế ROS messages khi chạy pytest độc lập
# ============================================================================


@dataclass
class FakeStamp:
    sec: int = 0
    nanosec: int = 0


@dataclass
class FakeHeader:
    stamp: FakeStamp = field(default_factory=FakeStamp)
    frame_id: str = "camera_link"


@dataclass
class FakePoint32:
    x: float
    y: float
    z: float = 0.0


@dataclass
class FakeDetectedObject:
    class_id: int = CLASS_OBSTACLE
    track_id: int = 1
    confidence: float = 0.92
    x_m: float = 2.0
    y_m: float = 0.0
    width_plane_m: float = 0.36
    range_valid: bool = True
    size_valid: bool = True
    invalid_reason: str = ""
    norm_x_error: float = 0.0


@dataclass
class FakeShorelineContour:
    boundary_points_m: List[FakePoint32] = field(default_factory=list)
    mask_valid: bool = True


@dataclass
class FakeEnvironmentState:
    header: FakeHeader = field(default_factory=FakeHeader)
    frame_id: str = "camera_link"
    system_status: int = STATUS_RUNNING
    person_alert: bool = False
    objects: List[FakeDetectedObject] = field(default_factory=list)
    shorelines: List[FakeShorelineContour] = field(default_factory=list)


def _make_header(stamp_sec: float, frame_id: str = "camera_link") -> FakeHeader:
    sec = int(math.floor(stamp_sec))
    nanosec = int(round((stamp_sec - sec) * 1.0e9))
    return FakeHeader(stamp=FakeStamp(sec=sec, nanosec=nanosec), frame_id=frame_id)


# 2. KIỂM THỬ BỘ ĐIỀU KHIỂN CỔ XOAY 3 CHẾ ĐỘ & IBVS VISUAL SERVOING
# ============================================================================


def test_ibvs_ema_deadband_and_left_turn_polarity() -> None:
    ctrl = PanControllerCore(
        PanControllerConfig(
            ibvs_ema_alpha=0.35,
            ibvs_deadband=0.04,
            ibvs_kp_rad_s=1.50,
            ibvs_kd_rad=0.14,
            ibvs_max_slew_rad_s=1.80,
        )
    )

    # 1. Sai số nằm trong vùng chết |e| <= 0.04 -> giữ cố định tuyệt đối, không nhích servo
    p_hold_1 = ctrl.update_ibvs_error(0.035, now_sec=1.0, current_pan_rad=0.25, track_id=7)
    assert math.isclose(p_hold_1, 0.25, abs_tol=1.0e-12)
    assert ctrl.last_ibvs_omega_cmd == 0.0

    p_hold_2 = ctrl.update_ibvs_error(-0.040, now_sec=1.1, current_pan_rad=0.25, track_id=7)
    # EMA: 0.35 * (-0.04) + 0.65 * 0.035 = +0.00875 -> |e_ema| <= 0.04 -> tiếp tục đứng yên
    assert math.isclose(ctrl.ibvs_ema_error or 0.0, 0.00875, abs_tol=1.0e-9)
    assert math.isclose(p_hold_2, 0.25, abs_tol=1.0e-12)

    # 2. Mục tiêu lệch TRÁI tâm ảnh (+e > 0) -> góc pan phải tăng dương (+pan quay sang trái)
    ctrl.reset_ibvs()
    p_left_1 = ctrl.update_ibvs_error(0.50, now_sec=2.0, current_pan_rad=0.0, track_id=8)
    assert p_left_1 > 0.0

    # Kiểm chứng chính xác công thức EMA alpha = 0.35 ở nhịp kế tiếp
    p_left_2 = ctrl.update_ibvs_error(0.20, now_sec=2.1, current_pan_rad=p_left_1, track_id=8)
    expected_ema = 0.35 * 0.20 + 0.65 * 0.50  # 0.395
    assert math.isclose(ctrl.ibvs_ema_error or 0.0, expected_ema, abs_tol=1.0e-9)
    assert p_left_2 > p_left_1

    # 3. Mục tiêu lệch PHẢI tâm ảnh (-e < 0) -> góc pan phải giảm âm (-pan quay sang phải)
    ctrl.reset_ibvs()
    p_right = ctrl.update_ibvs_error(-0.60, now_sec=3.0, current_pan_rad=0.0, track_id=9)
    assert p_right < 0.0

    # 4. Mô phỏng vòng kín IBVS 10 Hz + Servo 50 Hz + đọc IMU roll/pitch
    r_imu, p_imu = ctrl.update_imu_quaternion(math.sin(0.05), 0.0, 0.0, math.cos(0.05))
    assert math.isclose(r_imu, 0.10, abs_tol=1.0e-6)
    assert math.isclose(p_imu, 0.0, abs_tol=1.0e-6)

    ctrl.reset_ibvs()
    servo = SimPanServo(max_pan_rad=math.radians(85.0))
    true_trash_bearing = 0.38  # +21.8° bên trái mũi tàu
    half_hfov = math.radians(33.0)
    t = 10.0
    for step_idx in range(75):  # 1.5s ở 50 Hz
        if step_idx % 5 == 0:  # AI cập nhật 10 Hz
            norm_err = (true_trash_bearing - servo.present_pan_rad) / half_hfov
            ctrl.update_ibvs_error(norm_err, now_sec=t, current_pan_rad=servo.present_pan_rad, track_id=5)
        desired, mode = ctrl.step(now_sec=t, current_pan_rad=servo.present_pan_rad, is_pan_moving=servo.is_pan_moving)
        assert mode == PAN_MODE_IBVS
        servo.set_goal_angle_rad(desired)
        servo.step(0.02)
        t = round(t + 0.02, 4)

    # Sau 1.5s, cổ servo hội tụ mượt vào vùng chết tâm ảnh và dừng hẳn (is_pan_moving == False)
    assert abs(true_trash_bearing - servo.present_pan_rad) <= 0.04 * half_hfov + 0.015
    assert servo.is_pan_moving is False


def test_three_mode_arbitration_scan360_override_and_standalone_sweep() -> None:
    ctrl = PanControllerCore(
        PanControllerConfig(
            max_pan_rad=math.radians(90.0),
            sweep_step_rad=math.radians(45.0),
            sweep_dwell_sec=0.40,
            external_cmd_timeout_sec=2.0,
            ibvs_target_timeout_sec=0.50,
        )
    )

    # Chế độ 1: Chưa có lệnh ngoài và chưa thấy rác -> STANDALONE_SWEEP có thời gian dừng dwell
    ang_0, mode_0 = ctrl.step(now_sec=0.0, current_pan_rad=0.0, is_pan_moving=False)
    assert mode_0 == PAN_MODE_SWEEP
    assert math.isclose(ang_0, 0.0, abs_tol=1.0e-6)

    # Khi chưa đủ thời gian dwell 0.40s -> giữ nguyên góc để ảnh ổn định không nhòe
    ang_wait, _ = ctrl.step(now_sec=0.25, current_pan_rad=0.0, is_pan_moving=False)
    assert math.isclose(ang_wait, 0.0, abs_tol=1.0e-6)

    # Đủ 0.40s dwell và servo đã đứng yên -> bước sang nấc quét kế tiếp (+45°)
    ang_next, mode_next = ctrl.step(now_sec=0.45, current_pan_rad=0.0, is_pan_moving=False)
    assert mode_next == PAN_MODE_SWEEP
    assert math.isclose(ang_next, math.radians(45.0), abs_tol=1.0e-5)

    # Chế độ 2: Nhận lệnh từ /usv/mission_pan_cmd -> chuyển sang EXTERNAL_CMD
    ctrl.update_external_cmd(math.radians(-60.0), now_sec=1.0)
    ang_ext, mode_ext = ctrl.step(now_sec=1.05, current_pan_rad=0.0, is_pan_moving=True)
    assert mode_ext == PAN_MODE_EXTERNAL
    assert math.isclose(ang_ext, math.radians(-60.0), abs_tol=1.0e-6)

    # Chế độ 3: Phát hiện rác thu gom được (width=0.12 <= 0.18) -> IBVS_TRASH chiếm quyền bám mượt
    trash_obj = FakeDetectedObject(
        class_id=CLASS_TRASH,
        track_id=12,
        confidence=0.90,
        x_m=1.8,
        y_m=0.4,
        width_plane_m=0.12,
        range_valid=True,
        size_valid=True,
        norm_x_error=0.45,
    )
    locked = ctrl.ingest_env_objects_for_ibvs([trash_obj], now_sec=1.20, current_pan_rad=0.0)
    assert locked is True
    ang_ibvs, mode_ibvs = ctrl.step(now_sec=1.22, current_pan_rad=0.0, is_pan_moving=False)
    assert mode_ibvs == PAN_MODE_IBVS
    assert ang_ibvs > 0.0

    # Trong pha POST_CAPTURE_360_SCAN: EXTERNAL_CMD bắt buộc giữ quyền để quét trọn 360°
    ctrl.update_mission_state(STATE_SCAN_360)
    ctrl.update_external_cmd(math.radians(-90.0), now_sec=1.30)
    assert ctrl.ingest_env_objects_for_ibvs([trash_obj], now_sec=1.31, current_pan_rad=0.0) is False
    ang_scan, mode_scan = ctrl.step(now_sec=1.32, current_pan_rad=0.0, is_pan_moving=False)
    assert mode_scan == PAN_MODE_EXTERNAL
    assert math.isclose(ang_scan, math.radians(-90.0), abs_tol=1.0e-6)


# ============================================================================
# 3. KIỂM THỬ CẦU NỐI TRI NHẬN AI, TRẢI BỀ RỘNG VẬT CẢN & BỘ NHỚ 15 GIÂY
# ============================================================================


def test_lateral_obstacle_width_point_spreading() -> None:
    # 1. Vật cản thẳng trước mặt (x=3.0, y=0.0) rộng 0.36 m, bước 0.06 m -> 7 điểm dọc trục Y
    pts = PerceptionBridgeCore.spread_obstacle_lateral_points(
        x_m=3.0,
        y_m=0.0,
        width_plane_m=0.36,
        size_valid=True,
        spacing_m=0.06,
        fallback_radius_m=0.12,
    )
    assert len(pts) == 7
    ys = [p[1] for p in pts]
    assert all(math.isclose(p[0], 3.0, abs_tol=1.0e-9) for p in pts)
    assert math.isclose(min(ys), -0.18, abs_tol=1.0e-9)
    assert math.isclose(max(ys), 0.18, abs_tol=1.0e-9)
    for i in range(len(ys) - 1):
        assert ys[i + 1] - ys[i] <= 0.06 + 1.0e-9

    # 2. Khi size_valid=False -> dùng bán kính dự phòng 0.12 m (tổng bề rộng 0.24 m -> [-0.12, +0.12])
    fallback_pts = PerceptionBridgeCore.spread_obstacle_lateral_points(
        x_m=2.5,
        y_m=0.0,
        width_plane_m=0.99,
        size_valid=False,
        spacing_m=0.06,
        fallback_radius_m=0.12,
    )
    assert len(fallback_pts) == 5
    f_ys = [p[1] for p in fallback_pts]
    assert math.isclose(min(f_ys), -0.12, abs_tol=1.0e-9)
    assert math.isclose(max(f_ys), 0.12, abs_tol=1.0e-9)

    # 3. Vật cản nằm chéo góc (x=2.0, y=2.0): mọi vector độ lệch phải vuông góc chính xác với tia nhìn
    diag_pts = PerceptionBridgeCore.spread_obstacle_lateral_points(
        x_m=2.0,
        y_m=2.0,
        width_plane_m=0.30,
        size_valid=True,
        spacing_m=0.06,
    )
    span_dist = math.hypot(
        diag_pts[-1][0] - diag_pts[0][0],
        diag_pts[-1][1] - diag_pts[0][1],
    )
    assert math.isclose(span_dist, 0.30, abs_tol=1.0e-9)
    for px, py in diag_pts:
        dot_ray = (px - 2.0) * 2.0 + (py - 2.0) * 2.0
        assert math.isclose(dot_ray, 0.0, abs_tol=1.0e-9)


def test_oversized_trash_promotion_and_collectible_trash_exclusion() -> None:
    bridge = PerceptionBridgeCore(
        PerceptionBridgeConfig(
            cam_x_mount_m=0.14,
            max_collectible_width_m=0.18,
            grid_cell_m=0.10,
        )
    )
    bridge.update_odom_pose(0.0, 0.0, 0.0)
    bridge.record_mount_sample(timestamp_sec=10.0, pan_angle_rad=0.0, is_pan_moving=False)

    # Mảnh rác nhỏ vớt được (0.12 m <= 0.18 m): KHÔNG được đưa vào /camera_obstacles
    small_trash = FakeDetectedObject(
        class_id=CLASS_TRASH,
        track_id=1,
        x_m=2.0,
        y_m=0.0,
        width_plane_m=0.12,
        range_valid=True,
        size_valid=True,
    )
    msg_small = FakeEnvironmentState(
        header=_make_header(10.0),
        frame_id="camera_link",
        objects=[small_trash],
    )
    res_small = bridge.ingest_env_state(msg_small, now_sec=10.05)
    assert res_small.accepted is True
    assert res_small.promoted_oversized_trash_count == 0
    assert len(bridge.temporal_memory) == 0

    # Rác quá khổ (khúc gỗ 0.42 m > 0.18 m, size_valid=True): PHẢI được thăng cấp thành vật cản Costmap!
    oversized_log = FakeDetectedObject(
        class_id=CLASS_TRASH,
        track_id=2,
        x_m=2.0,
        y_m=0.0,
        width_plane_m=0.42,
        range_valid=True,
        size_valid=True,
    )
    msg_large = FakeEnvironmentState(
        header=_make_header(10.1),
        frame_id="camera_link",
        objects=[oversized_log],
    )
    res_large = bridge.ingest_env_state(msg_large, now_sec=10.15)
    assert res_large.accepted is True
    assert res_large.promoted_oversized_trash_count == 1
    assert res_large.added_points_count >= 7

    base_pts = bridge.prune_and_project_to_base(now_sec=10.15)
    # x_base = cam_x_mount_m (0.14) + x_cam (2.0) = 2.14 m -> làm tròn lưới 0.10 m ~ 2.10..2.14 m
    assert len(base_pts) >= 5
    ys_base = [p[1] for p in base_pts]
    assert max(ys_base) - min(ys_base) >= 0.38
    assert all(math.isclose(p[2], 0.10, abs_tol=1.0e-9) for p in base_pts)


def test_stale_rejection_safety_interlock_pan_moving_gate_and_15s_decay() -> None:
    bridge = PerceptionBridgeCore(
        PerceptionBridgeConfig(
            cam_x_mount_m=0.14,
            max_stale_age_sec=0.35,
            voxel_decay_sec=15.0,
            grid_cell_m=0.10,
        )
    )
    bridge.update_odom_pose(0.0, 0.0, 0.0)
    # Camera đang hướng sang TRÁI +90° (+pi/2) và đứng yên tại t = 20.0 s
    bridge.record_mount_sample(timestamp_sec=20.0, pan_angle_rad=math.pi / 2.0, is_pan_moving=False)

    obs = FakeDetectedObject(
        class_id=CLASS_OBSTACLE,
        track_id=101,
        x_m=2.0,
        y_m=0.0,
        width_plane_m=0.24,
        range_valid=True,
        size_valid=True,
    )
    shore = FakeShorelineContour(
        boundary_points_m=[FakePoint32(x=3.0, y=0.0)],
        mask_valid=True,
    )

    # 1. Bản tin quá hạn (now - stamp = 0.40s > 0.35s) -> bị từ chối hoàn toàn
    stale_msg = FakeEnvironmentState(
        header=_make_header(19.60),
        frame_id="camera_link",
        objects=[obs],
        shorelines=[shore],
    )
    res_stale = bridge.ingest_env_state(stale_msg, now_sec=20.00)
    assert res_stale.stale_rejected is True
    assert res_stale.accepted is False
    assert bridge.stale_rejected_count == 1
    assert len(bridge.temporal_memory) == 0

    # 2. Cảnh báo khẩn cấp person_alert / STATUS_FAULT -> báo dừng khẩn cấp ngay lập tức
    alert_msg = FakeEnvironmentState(
        header=_make_header(20.00),
        person_alert=True,
        objects=[obs],
    )
    res_alert = bridge.ingest_env_state(alert_msg, now_sec=20.02)
    assert res_alert.emergency_stop is True
    assert bridge.emergency_active is True

    fault_msg = FakeEnvironmentState(
        header=_make_header(20.02),
        system_status=STATUS_FAULT,
    )
    res_fault = bridge.ingest_env_state(fault_msg, now_sec=20.04)
    assert res_fault.emergency_stop is True

    # 3. Khi servo đang quay nhanh (is_pan_moving=True) -> bỏ qua không ghi nhòe vào Costmap
    bridge.record_mount_sample(timestamp_sec=20.10, pan_angle_rad=math.pi / 2.0, is_pan_moving=True)
    moving_msg = FakeEnvironmentState(
        header=_make_header(20.10),
        objects=[obs],
        shorelines=[shore],
    )
    res_moving = bridge.ingest_env_state(moving_msg, now_sec=20.12)
    assert res_moving.pan_moving_skipped is True
    assert len(bridge.temporal_memory) == 0

    # 4. Khi servo dừng ổn định tại góc +90° (t = 21.0s) -> ghi vào lưới odom & nhớ đúng 15.0 giây
    bridge.record_mount_sample(timestamp_sec=21.00, pan_angle_rad=math.pi / 2.0, is_pan_moving=False)
    valid_msg = FakeEnvironmentState(
        header=_make_header(21.00),
        frame_id="camera_link",
        objects=[obs],
        shorelines=[shore],
    )
    res_ok = bridge.ingest_env_state(valid_msg, now_sec=21.05)
    assert res_ok.accepted is True
    assert res_ok.emergency_stop is False
    assert res_ok.added_points_count > 0

    # Tại pan = +90°, điểm bờ (x_cam=3.0, y_cam=0.0) biến đổi sang odom: x = 0.14, y = +3.0
    # Khi tàu tiến lên x_odom = 1.14 m (t = 35.90s, đã trôi qua 14.85s <= 15.0s):
    # Điểm bờ vẫn còn trong bộ nhớ và chiếu về base_link thành x_base = -1.00 m, y_base = +3.00 m!
    bridge.update_odom_pose(1.14, 0.0, 0.0)
    pts_before_expiry = bridge.prune_and_project_to_base(now_sec=35.90)
    assert len(pts_before_expiry) > 0
    assert any(
        math.isclose(px, -1.00, abs_tol=0.06) and math.isclose(py, 3.00, abs_tol=0.06)
        for px, py, _pz in pts_before_expiry
    )

    # Kiểm tra đóng gói nhị phân PointCloud2 (12 byte/điểm FLOAT32)
    raw_pc2 = pack_pointcloud2_bytes(pts_before_expiry)
    assert len(raw_pc2) == 12 * len(pts_before_expiry)
    ux, uy, uz = struct.unpack_from("<fff", raw_pc2, 0)
    assert math.isfinite(ux) and math.isfinite(uy) and math.isclose(uz, 0.10, abs_tol=1.0e-6)

    # Tại t = 36.20s (36.20 - 21.05 = 15.15s > 15.0s) -> toàn bộ ô hết hạn bị xóa sạch!
    pts_after_expiry = bridge.prune_and_project_to_base(now_sec=36.20)
    assert pts_after_expiry == []
    assert len(bridge.temporal_memory) == 0


def test_zero_numpy_dependency_in_camera_pan_bridge() -> None:
    src_path = PKG_ROOT / "usv_navigation" / "camera_pan_bridge_node.py"
    tree = ast.parse(src_path.read_text(encoding="utf-8"), filename=str(src_path))
    imported_modules = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                imported_modules.add(alias.name.split(".")[0])
        elif isinstance(node, ast.ImportFrom) and node.module:
            imported_modules.add(node.module.split(".")[0])
    assert "numpy" not in imported_modules


def test_patrol_ping_pong_60_and_vs_lock_zero() -> None:
    """Kiểm chứng Phase 2.2: chạy luồng ping-pong ±60° không nhảy cóc & khóa 0° khi vớt rác."""
    ctrl = PanControllerCore(
        PanControllerConfig(
            max_pan_rad=math.radians(85.0),
            sweep_max_rad=math.radians(60.0),
            sweep_step_rad=math.radians(30.0),
            sweep_dwell_sec=0.20,
            enable_ibvs=False,
        )
    )
    angles_deg = []
    t = 0.0
    cur_pan = 0.0
    for _ in range(20):
        target, _mode = ctrl.step(now_sec=t, current_pan_rad=cur_pan, is_pan_moving=False)
        deg = round(math.degrees(target), 2)
        if not angles_deg or abs(deg - angles_deg[-1]) > 1.0e-3:
            angles_deg.append(deg)
        cur_pan = target
        t += 0.25

    assert all(-60.01 <= d <= 60.01 for d in angles_deg)
    for i in range(1, len(angles_deg)):
        assert abs(angles_deg[i] - angles_deg[i - 1]) <= 30.01

    for vs_state in ("CAPTURE_VS", "BLIND_SCOOP"):
        ctrl.update_mission_state(vs_state)
        target, _ = ctrl.step(now_sec=t + 0.1, current_pan_rad=cur_pan, is_pan_moving=False)
        assert math.isclose(target, 0.0, abs_tol=1.0e-9)
