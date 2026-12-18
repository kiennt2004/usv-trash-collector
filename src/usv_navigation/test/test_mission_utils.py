"""Unit tests bằng Python thuần cho mission_utils, C* next_leg và mark_ignored."""

import math

from usv_navigation.cstar_coverage import (
    ACTION_COMPLETE,
    CStarConfig,
    CStarCoveragePlanner,
    CoverageGrid,
    CoverageGridConfig,
)
from usv_navigation.mission_utils import (
    approach_goal_pose,
    enu_to_latlon,
    latlon_to_enu,
    occupancy_to_cost,
    quaternion_from_yaw,
    segment_yaw,
    transform_point_2d,
    yaw_from_quaternion,
)
from usv_navigation.trash_registry import TRASH_IGNORED_UNREACHABLE, ActiveTrashRegistry


def test_latlon_enu_roundtrip() -> None:
    lat0, lon0 = 21.0055, 105.8433  # Khu vực ĐHBK Hà Nội
    x_e, y_n = 24.5, -12.3
    lat, lon = enu_to_latlon(x_e, y_n, lat0, lon0)
    x_back, y_back = latlon_to_enu(lat, lon, lat0, lon0)
    assert math.isclose(x_back, x_e, abs_tol=1.0e-5)
    assert math.isclose(y_back, y_n, abs_tol=1.0e-5)


def test_yaw_quaternion_and_occupancy_to_cost() -> None:
    for yaw in (-2.5, -0.7, 0.0, 1.2, 3.0):
        qx, qy, qz, qw = quaternion_from_yaw(yaw)
        assert math.isclose(yaw_from_quaternion(qx, qy, qz, qw), yaw, abs_tol=1.0e-9)

    assert occupancy_to_cost(-1, unknown_cost=0) == 0
    assert occupancy_to_cost(0) == 0
    assert occupancy_to_cost(99) == 253
    assert occupancy_to_cost(100) == 254
    assert 120 <= occupancy_to_cost(50) <= 135


def test_approach_goal_pose_and_transforms() -> None:
    gx, gy, gyaw = approach_goal_pose((0.0, 0.0), (2.0, 0.0), offset_m=0.18)
    assert math.isclose(gx, 1.82, abs_tol=1.0e-9)
    assert math.isclose(gy, 0.0, abs_tol=1.0e-9)
    assert math.isclose(gyaw, 0.0, abs_tol=1.0e-9)

    assert math.isclose(segment_yaw([(0.0, 0.0), (0.0, 2.0)], default=0.0) or 0.0, math.pi / 2.0)
    tx, ty = transform_point_2d(1.0, 0.0, (2.0, 3.0, math.pi / 2.0))
    assert math.isclose(tx, 2.0, abs_tol=1.0e-9)
    assert math.isclose(ty, 4.0, abs_tol=1.0e-9)


def test_cstar_next_leg_matches_full_coverage_with_fewer_goals() -> None:
    grid = CoverageGrid(
        CoverageGridConfig(x_min=0.0, x_max=10.0, y_min=0.0, y_max=4.0, cell_size_m=1.0)
    )
    grid.mark_blocked(4, 1)
    planner = CStarCoveragePlanner(grid, CStarConfig(sweep_axis="x", sensor_radius_m=2.5))
    planner.initialize((0.5, 0.5))

    legs = 0
    while legs < 100:
        step = planner.next_leg(max_leg_cells=10)
        if step.action == ACTION_COMPLETE:
            break
        legs += 1

    assert planner.is_complete() is True
    # Lưới 10x4 = 39 ô trống nhưng nhờ gộp chặng thẳng nên số Goal gửi Nav2 < 18!
    assert legs < 18


def test_mark_ignored_persists_across_new_observations() -> None:
    reg = ActiveTrashRegistry()
    rec, _ = reg.observe_trash(3.0, 0.5, timestamp_sec=1.0, track_id=42)
    assert reg.mark_ignored(rec.trash_uid) is True
    assert rec.state == TRASH_IGNORED_UNREACHABLE

    # Dù camera tiếp tục nhìn thấy mảnh rác đó, nó vẫn giữ trạng thái IGNORED_UNREACHABLE
    reg.observe_trash(3.02, 0.49, timestamp_sec=2.0, track_id=42)
    assert rec.state == TRASH_IGNORED_UNREACHABLE
    assert reg.get_collectible_records() == []
