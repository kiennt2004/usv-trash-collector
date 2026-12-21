"""Unit tests (Python thuần): đường biên vật cản, bóng che, bộ nhớ phân loại, cổng đi lùi."""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import List

from usv_navigation.camera_pan_bridge_node import (
    CONTOUR_OBSTACLE,
    CONTOUR_SHORE,
    PerceptionBridgeConfig,
    PerceptionBridgeCore,
    densify_polyline,
    extrude_shadow_points,
)
from usv_navigation.guidance_node import (
    MODE_REAR_UNVERIFIED,
    GuidanceConfig,
    GuidanceLawCore,
)


@dataclass
class P32:
    x: float
    y: float
    z: float = 0.0


@dataclass
class Stamp:
    sec: int = 0
    nanosec: int = 0


@dataclass
class Hdr:
    stamp: Stamp = field(default_factory=Stamp)
    frame_id: str = "base_link"


@dataclass
class Contour:
    boundary_points_m: List[P32] = field(default_factory=list)
    mask_valid: bool = True
    contour_type: int = CONTOUR_SHORE
    closed: bool = False


@dataclass
class Env:
    header: Hdr = field(default_factory=Hdr)
    frame_id: str = "base_link"
    system_status: int = 1
    person_alert: bool = False
    objects: list = field(default_factory=list)
    shorelines: List[Contour] = field(default_factory=list)


def _bridge(**kw) -> PerceptionBridgeCore:
    cfg = PerceptionBridgeConfig(grid_cell_m=0.10, **kw)
    b = PerceptionBridgeCore(cfg)
    b.update_odom_pose(0.0, 0.0, 0.0)
    b.record_mount_sample(timestamp_sec=1.0, pan_angle_rad=0.0, is_pan_moving=False)
    return b


def test_densify_polyline_closes_gaps_to_spacing() -> None:
    pts = densify_polyline([(0.0, 0.0), (1.0, 0.0)], 0.08)
    gaps = [math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts[:-1], pts[1:])]
    assert max(gaps) <= 0.08 + 1e-9
    assert pts[0] == (0.0, 0.0) and math.isclose(pts[-1][0], 1.0)
    closed = densify_polyline([(0, 0), (1, 0), (1, 1)], 0.2, closed=True)
    assert math.isclose(closed[-1][0], 0.0, abs_tol=1e-9) and math.isclose(closed[-1][1], 0.0, abs_tol=1e-9)
    assert densify_polyline([(float("nan"), 0.0)], 0.1) == []
    # Hai điểm cách xa hơn max_gap_m (vd. hai bên bờ) KHÔNG được nối thành bức tường
    far = densify_polyline([(0.0, 2.0), (0.0, -2.0)], 0.08, max_gap_m=1.0)
    assert far == [(0.0, 2.0), (0.0, -2.0)]


def test_extrude_shadow_goes_away_from_camera() -> None:
    sh = extrude_shadow_points([(2.0, 0.0)], (0.0, 0.0), depth_m=0.6, step_m=0.1)
    assert len(sh) == 6
    assert all(p[0] > 2.0 for p in sh) and math.isclose(sh[-1][0], 2.6, abs_tol=1e-9)
    assert extrude_shadow_points([(2.0, 0.0)], (0.0, 0.0), depth_m=0.0) == []


def test_obstacle_contour_adds_dense_points_and_shadow() -> None:
    b = _bridge()
    c = Contour([P32(2.0, -0.3), P32(2.0, 0.3)], contour_type=CONTOUR_OBSTACLE)
    res = b.ingest_env_state(Env(header=Hdr(Stamp(1, 0)), shorelines=[c]), now_sec=1.05)
    assert res.accepted
    xs = [v[0] for v in b.temporal_memory.values()]
    assert any(x > 2.3 for x in xs), "phải có điểm bóng che phía sau vật cản"
    # Lưới nhớ 0.10 m: khe giữa hai điểm liền kề phải nhỏ hơn nhiều bề ngang thân (0.32 m)
    front = sorted(v[1] for v in b.temporal_memory.values() if abs(v[0] - 2.0) < 0.06)
    assert len(front) >= 6
    assert all(b2 - a2 <= 0.20 for a2, b2 in zip(front[:-1], front[1:]))


def test_shore_has_no_shadow_and_longer_memory_than_obstacle() -> None:
    b = _bridge(voxel_decay_sec=15.0, shore_decay_sec=60.0)
    shore = Contour([P32(3.0, 1.0), P32(4.0, 1.0)], contour_type=CONTOUR_SHORE)
    obst = Contour([P32(3.0, -1.0), P32(3.0, -0.6)], contour_type=CONTOUR_OBSTACLE)
    b.ingest_env_state(Env(header=Hdr(Stamp(1, 0)), shorelines=[shore, obst]), now_sec=1.05)
    # bờ không sinh bóng che
    assert not any(v[1] > 1.15 for v in b.temporal_memory.values())
    pts_20 = b.prune_and_project_to_base(now_sec=20.0)  # >15 s, <60 s
    ys = [p[1] for p in pts_20]
    assert ys and all(y > 0.0 for y in ys), "chỉ còn bờ (y>0), vật cản + bóng che đã hết hạn"
    assert b.prune_and_project_to_base(now_sec=70.0) == []


def test_real_measurement_overrides_shadow_cell() -> None:
    b = _bridge()
    first = Contour([P32(2.0, 0.0)], contour_type=CONTOUR_OBSTACLE)
    b.ingest_env_state(Env(header=Hdr(Stamp(1, 0)), shorelines=[first]), now_sec=1.05)
    assert b._shadow_keys, "phải có ô bóng che"
    real = Contour([P32(2.3, 0.0)], contour_type=CONTOUR_SHORE)
    b.ingest_env_state(Env(header=Hdr(Stamp(1, 100000000)), shorelines=[real]), now_sec=1.15)
    key = (int(round(2.3 / 0.1)), 0)
    assert key not in b._shadow_keys


def test_rear_clear_needs_both_rear_sides_and_expires() -> None:
    b = _bridge(rear_verify_window_sec=10.0)
    assert b.rear_clear(5.0) is False
    assert b.rear_unseen_side(5.0) in (1, -1)
    b.record_view_coverage(math.radians(135.0), 5.0)
    assert b.rear_clear(5.0) is False
    assert b.rear_unseen_side(5.0) == -1, "đã thấy trái-sau, còn thiếu phải-sau"
    b.record_view_coverage(math.radians(-135.0), 6.0)
    assert b.rear_clear(6.0) is True and b.rear_unseen_side(6.0) == 0
    assert b.rear_clear(17.0) is False, "quá cửa sổ 10 s phải xác minh lại"


def _reverse_core(rear_clear: bool) -> GuidanceLawCore:
    core = GuidanceLawCore(GuidanceConfig(rear_unverified_timeout_sec=6.0, v_rev_unverified=0.15))
    core.rear_clear = rear_clear
    # Quỹ đạo lùi thẳng: mũi hướng +x, đi từ x=3 về x=0
    core.set_path([(3.0, 0.0, 0.0), (0.0, 0.0, 0.0)])
    return core


def test_reverse_blocked_until_rear_verified_then_creep_after_timeout() -> None:
    core = _reverse_core(rear_clear=False)
    pose = (3.0, 0.0, 0.0)
    r = core.step(pose, now_sec=0.0, dt_override=0.05)
    assert r.mode == MODE_REAR_UNVERIFIED and abs(r.vx) < 1e-6
    assert core.reverse_requested is True
    r = core.step(pose, now_sec=3.0, dt_override=0.05)
    assert r.mode == MODE_REAR_UNVERIFIED
    # quá 6 s vẫn chưa xác minh -> lùi chậm tối đa 0.15 m/s
    vmin = 0.0
    for k in range(80):
        r = core.step(pose, now_sec=6.5 + 0.05 * k, dt_override=0.05)
        vmin = min(vmin, r.vx)
    assert -0.15 - 1e-6 <= vmin < -0.01


def test_reverse_free_when_rear_clear() -> None:
    core = _reverse_core(rear_clear=True)
    pose = (3.0, 0.0, 0.0)
    vmin = 0.0
    for k in range(120):
        r = core.step(pose, now_sec=0.05 * k, dt_override=0.05)
        vmin = min(vmin, r.vx)
    assert core.reverse_requested is False
    assert vmin <= -0.19
