"""Unit tests bằng Python thuần cho usv_navigation.cstar_coverage."""

import ast
import math
from pathlib import Path
import pytest

from usv_navigation.cstar_coverage import (
    ACTION_COMPLETE,
    ACTION_HOLE_TSP,
    ACTION_PAUSED,
    CELL_BLOCKED,
    CELL_COVERED,
    CELL_UNVISITED,
    CStarConfig,
    CStarCoveragePlanner,
    CoverageGrid,
    CoverageGridConfig,
    astar_grid_path,
    simplify_collinear_cells,
)


def _assert_valid_trajectory(grid: CoverageGrid, cells) -> None:
    assert len(cells) >= 1
    for c in cells:
        assert grid.in_bounds(c[0], c[1])
        assert not grid.is_blocked(c), f"Quỹ đạo đi vào ô bị chặn {c}"
    for idx in range(len(cells) - 1):
        dx = abs(cells[idx + 1][0] - cells[idx][0])
        dy = abs(cells[idx + 1][1] - cells[idx][1])
        assert dx + dy == 1, f"Bước nhảy không kề nhau: {cells[idx]} -> {cells[idx + 1]}"


def test_coverage_grid_basics_and_costmap_sync() -> None:
    cfg = CoverageGridConfig(x_min=0.0, x_max=6.0, y_min=-2.0, y_max=2.0, cell_size_m=1.0)
    grid = CoverageGrid(cfg)
    assert grid.width == 6 and grid.height == 4

    c = grid.world_to_grid(2.5, 0.5)
    assert c == (2, 2)
    wx, wy = grid.grid_to_world(2, 2)
    assert math.isclose(wx, 2.5) and math.isclose(wy, 0.5)
    assert grid.world_to_grid(-0.1, 0.0) is None

    # Đồng bộ Costmap độ phân giải 0.5 m có vật cản ở góc (x=3.25, y=0.75) -> ô (3, 2)
    costmap = [[0] * 12 for _ in range(8)]
    costmap[5][6] = 254  # wy = -2.0 + 5.5*0.5 = 0.75, wx = 0.0 + 6.5*0.5 = 3.25
    blocked = grid.sync_from_costmap(costmap, origin_xy=(0.0, -2.0), resolution=0.5)
    assert (3, 2) in blocked
    assert grid.get(3, 2) == CELL_BLOCKED

    grid.mark_covered_at_world(0.5, -1.5, radius_m=0.8)
    assert grid.get(0, 0) == CELL_COVERED
    ascii_map = grid.to_ascii(robot_cell=(0, 0))
    assert "R" in ascii_map and "#" in ascii_map


def test_open_canal_boustrophedon_sweep_axis_x() -> None:
    grid = CoverageGrid(
        CoverageGridConfig(x_min=0.0, x_max=6.0, y_min=0.0, y_max=3.0, cell_size_m=1.0)
    )
    planner = CStarCoveragePlanner(grid, CStarConfig(sweep_axis="x", sensor_radius_m=2.0))
    summary = planner.plan_full_coverage((0.5, 0.5))

    assert summary.completed is True
    assert math.isclose(summary.coverage_ratio, 1.0, abs_tol=1e-9)
    assert summary.dead_end_escapes == 0
    # 3 dải ngang dọc trục X -> mỗi lần chuyển dải 2 góc vuông -> đúng 4 lần rẽ!
    assert summary.num_turns == 4
    _assert_valid_trajectory(grid, summary.trajectory_cells)


def test_dead_end_escape_and_island_100_percent_coverage() -> None:
    # Kịch bản hồ 10x10 ô có đảo lớn + hẻm cụt chữ U buộc kích hoạt Escaping Dead-Ends
    grid = CoverageGrid(
        CoverageGridConfig(x_min=0.0, x_max=10.0, y_min=0.0, y_max=10.0, cell_size_m=1.0)
    )
    # Tường tạo hẻm cụt + đảo giữa hồ
    for ix in range(3, 7):
        grid.mark_blocked(ix, 4)
        grid.mark_blocked(ix, 5)
    for iy in range(6, 9):
        grid.mark_blocked(2, iy)
        grid.mark_blocked(6, iy)

    planner = CStarCoveragePlanner(grid, CStarConfig(sweep_axis="y", sensor_radius_m=2.5))
    summary = planner.plan_full_coverage((0.5, 0.5))

    assert summary.completed is True
    assert math.isclose(summary.coverage_ratio, 1.0, abs_tol=1e-9)
    assert summary.dead_end_escapes >= 1
    assert planner.rcg.is_planar_euler_bound_satisfied()
    # Cắt tỉa nút nội thất phải giữ lại ít nút hơn tổng số nút RCG
    assert 0 < summary.essential_node_count < summary.rcg_node_count
    _assert_valid_trajectory(grid, summary.trajectory_cells)


def test_coverage_hole_prevention_local_tsp_triggers() -> None:
    # Tạo tình huống ngay cạnh tàu có 1 hốc nhỏ 2 ô cô lập ở trên (y=1,2) trong khi phía
    # bên phải vẫn mở rộng ra vùng nước lớn -> C* phải phát hiện và vá bằng ACTION_HOLE_TSP
    grid = CoverageGrid(
        CoverageGridConfig(x_min=0.0, x_max=8.0, y_min=0.0, y_max=4.0, cell_size_m=1.0)
    )
    # Bao vây 2 ô (1, 1) và (1, 2) bởi tường bên trái/phải/trên, chỉ mở miệng tại (1, 0)
    for iy in (1, 2, 3):
        grid.mark_blocked(0, iy)
        grid.mark_blocked(2, iy)
    grid.mark_blocked(1, 3)

    planner = CStarCoveragePlanner(
        grid, CStarConfig(sweep_axis="x", sensor_radius_m=3.0, max_hole_cells=6)
    )
    planner.initialize((0.5, 0.5))  # Ô (0, 0)
    step1 = planner.next_step(auto_advance=True)  # Tiến tới (1, 0)
    assert step1.target_cell == (1, 0)

    # Tại (1, 0): có 2 hướng UNVISITED là (2, 0) (vùng lớn) và (1, 1)->(1, 2) (lỗ rỗng 2 ô!)
    step2 = planner.next_step(auto_advance=True)
    assert step2.action == ACTION_HOLE_TSP
    assert grid.get(1, 1) == CELL_COVERED
    assert grid.get(1, 2) == CELL_COVERED

    # Chạy tiếp cho đến khi phủ 100% phần còn lại
    for _ in range(200):
        res = planner.next_step(auto_advance=True)
        if res.action == ACTION_COMPLETE:
            break
    assert planner.is_complete() is True


def test_pause_resume_and_dynamic_obstacles_for_trash_interrupt() -> None:
    grid = CoverageGrid(
        CoverageGridConfig(x_min=0.0, x_max=8.0, y_min=-2.0, y_max=2.0, cell_size_m=1.0)
    )
    planner = CStarCoveragePlanner(grid, CStarConfig(sweep_axis="x", sensor_radius_m=2.0))
    planner.initialize((0.5, -1.5))

    # Quét vài bước đầu
    for _ in range(4):
        planner.next_step(auto_advance=True)

    # Giả lập Camera AI thấy rác -> tạm dừng C*
    planner.pause()
    paused_res = planner.next_step(auto_advance=True)
    assert paused_res.action == ACTION_PAUSED

    # Trong lúc vớt rác (IACO Stage 2 + Quét 360°), tàu đi sang (5.5, 0.5) và thấy cọc ở (4.5, 0.5)
    planner.update_observation(
        robot_xy=(5.5, 0.5),
        blocked_points_xy=[(4.5, 0.5)],
    )
    assert grid.get(4, 2) == CELL_BLOCKED

    # Sạch rác -> khôi phục C* tại vị trí mới và quét nốt tới 100%
    planner.resume_from((5.5, 0.5))
    completed = False
    for _ in range(300):
        res = planner.next_step(auto_advance=True)
        if res.action == ACTION_COMPLETE:
            completed = True
            break
    assert completed is True
    assert math.isclose(grid.coverage_ratio(planner.start_cell), 1.0, abs_tol=1e-9)


def test_sealed_unreachable_corner_still_completes_100_percent_reachable() -> None:
    grid = CoverageGrid(
        CoverageGridConfig(x_min=0.0, x_max=5.0, y_min=0.0, y_max=5.0, cell_size_m=1.0)
    )
    # Bịt kín hoàn toàn góc (4, 4) bằng 2 ô tường (3, 4) và (4, 3)
    grid.mark_blocked(3, 4)
    grid.mark_blocked(4, 3)

    planner = CStarCoveragePlanner(grid, CStarConfig(sweep_axis="x", sensor_radius_m=2.0))
    summary = planner.plan_full_coverage((0.5, 0.5))

    assert summary.completed is True
    assert math.isclose(summary.coverage_ratio, 1.0, abs_tol=1e-9)
    assert grid.get(4, 4) == CELL_UNVISITED  # Ô bị cô lập hoàn toàn không đi vào được
    _assert_valid_trajectory(grid, summary.trajectory_cells)


def test_astar_and_collinear_simplification() -> None:
    grid = CoverageGrid(
        CoverageGridConfig(x_min=0.0, x_max=5.0, y_min=0.0, y_max=5.0, cell_size_m=1.0)
    )
    for iy in range(4):
        grid.mark_blocked(2, iy)
    path = astar_grid_path((0, 0), (4, 0), grid, allow_diagonal=False)
    assert path is not None
    assert path[0] == (0, 0) and path[-1] == (4, 0)
    _assert_valid_trajectory(grid, path)

    straight = [(0, 0), (1, 0), (2, 0), (3, 0), (3, 1), (3, 2)]
    assert simplify_collinear_cells(straight) == [(0, 0), (3, 0), (3, 2)]


def test_find_nearest_free_cell_snap_initialize_and_resume_from_blocked() -> None:
    grid = CoverageGrid(
        CoverageGridConfig(x_min=0.0, x_max=6.0, y_min=0.0, y_max=4.0, cell_size_m=1.0)
    )
    # Chặn cụm ô góc trái dưới (0,0), (1,0), (0,1)
    grid.mark_blocked(0, 0)
    grid.mark_blocked(1, 0)
    grid.mark_blocked(0, 1)

    planner = CStarCoveragePlanner(grid, CStarConfig(sweep_axis="x", sensor_radius_m=2.5))

    # 1. Mặc định snap_to_free=False vẫn ném ValueError khi điểm bắt đầu bị chặn hoặc ngoài biên
    with pytest.raises(ValueError):
        planner.initialize((0.2, 0.2))
    with pytest.raises(ValueError):
        planner.initialize((-0.5, 0.2), snap_to_free=True)

    # 2. find_nearest_free_cell và initialize(..., snap_to_free=True) tự bắt sang ô trống gần nhất
    nearest = planner.find_nearest_free_cell((0.4, 0.4))
    assert nearest is not None and not grid.is_blocked(nearest)
    assert nearest in {(1, 1), (2, 0), (0, 2)}

    snapped_start = planner.initialize((0.4, 0.4), snap_to_free=True)
    assert snapped_start == nearest
    assert grid.is_covered(snapped_start)

    # 3. Nếu tàu đang đứng ở (3.5, 1.5) -> ô (3, 1) và ô đó bị Costmap đánh dấu chặn khi pause,
    # resume_from() phải tự thoát sang ô nước trống lân cận thay vì giữ tàu trong ô bị khóa
    planner.pause()
    grid.mark_blocked(3, 1)
    resumed_cell = planner.resume_from((3.5, 1.5))
    assert resumed_cell is not None
    assert not grid.is_blocked(resumed_cell)
    assert abs(resumed_cell[0] - 3) + abs(resumed_cell[1] - 1) == 1

    # Lưới bị chặn 100% -> find_nearest_free_cell trả về None
    full_blocked = CoverageGrid(
        CoverageGridConfig(x_min=0.0, x_max=2.0, y_min=0.0, y_max=2.0, cell_size_m=1.0)
    )
    full_blocked.mark_blocked_rect_world(0.0, 0.0, 2.0, 2.0)
    assert CStarCoveragePlanner(full_blocked).find_nearest_free_cell((0.5, 0.5)) is None


def test_planner_sync_costmap_protects_robot_cell_and_removes_rcg_nodes() -> None:
    grid = CoverageGrid(
        CoverageGridConfig(x_min=0.0, x_max=6.0, y_min=0.0, y_max=4.0, cell_size_m=1.0)
    )
    planner = CStarCoveragePlanner(grid, CStarConfig(sweep_axis="x", sensor_radius_m=3.0))
    planner.initialize((1.5, 1.5))  # Ô tàu hiện tại: (1, 1)
    assert (2, 1) in planner.rcg.nodes

    # Costmap độ phân giải 1.0 m báo cả ô tàu (1, 1) lẫn ô lân cận (2, 1) đều vượt ngưỡng lethal 200
    costmap_2d = [[0] * 6 for _ in range(4)]
    costmap_2d[1][1] = 254  # Ô đang chứa tàu -> phải được bảo vệ không bị khóa!
    costmap_2d[1][2] = 220  # Ô vật cản thực sự -> phải bị khóa và xóa khỏi RCG!

    newly_blocked = planner.sync_costmap(
        costmap_2d,
        origin_xy=(0.0, 0.0),
        resolution=1.0,
        lethal_threshold=200,
        protect_xy=(1.5, 1.5),
    )
    assert (2, 1) in newly_blocked
    assert (1, 1) not in newly_blocked
    assert grid.is_blocked((2, 1)) is True
    assert grid.is_blocked((1, 1)) is False
    assert (2, 1) not in planner.rcg.nodes

    # Kiểm tra cả trường hợp protect_xy=None -> tự động bảo vệ planner.current_cell
    costmap_2d[1][1] = 254
    costmap_2d[2][2] = 240
    newly_blocked_2 = planner.sync_costmap(
        costmap_2d,
        origin_xy=(0.0, 0.0),
        resolution=1.0,
        lethal_threshold=200,
        protect_xy=None,
    )
    assert (2, 2) in newly_blocked_2
    assert grid.is_blocked((1, 1)) is False


def test_pure_python_no_numpy_imports() -> None:
    """Đảm bảo cả iaco_solver.py và cstar_coverage.py không import NumPy hay rclpy."""
    pkg_dir = Path(__file__).resolve().parent.parent / "usv_navigation"
    for fname in ("iaco_solver.py", "cstar_coverage.py"):
        tree = ast.parse((pkg_dir / fname).read_text(encoding="utf-8"))
        imported = set()
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    imported.add(alias.name.split(".")[0])
            elif isinstance(node, ast.ImportFrom) and node.module:
                imported.add(node.module.split(".")[0])
        assert "numpy" not in imported, f"{fname} không được import numpy"
        assert "rclpy" not in imported, f"{fname} không được import rclpy"


def test_next_leg_auto_advance_false_and_two_way_sync_costmap() -> None:
    """Kiểm chứng Phase 2.1: không tô sẵn 10 ô và mở khóa 2 chiều ô vật cản hết hạn."""
    grid = CoverageGrid(
        CoverageGridConfig(x_min=0.0, x_max=10.0, y_min=0.0, y_max=4.0, cell_size_m=1.0)
    )
    planner = CStarCoveragePlanner(
        grid, CStarConfig(sweep_axis="x", sensor_radius_m=2.0, simplify_waypoints=False)
    )
    planner.initialize((0.5, 0.5))
    before_covered = grid.count_states()["covered"]
    leg = planner.next_leg(max_leg_cells=10, auto_advance=False)
    after_covered = grid.count_states()["covered"]
    assert len(leg.path_cells) > 2
    assert after_covered == before_covered  # Không tô sẵn các ô phía trước

    # Bơm vật cản tạm vào (3, 1) -> CELL_BLOCKED, rồi xóa khỏi costmap -> CELL_UNVISITED
    costmap = [[0] * 10 for _ in range(4)]
    costmap[1][3] = 254
    planner.sync_costmap(costmap, origin_xy=(0.0, 0.0), resolution=1.0, lethal_threshold=200)
    assert grid.is_blocked((3, 1)) is True

    costmap[1][3] = 0
    planner.sync_costmap(costmap, origin_xy=(0.0, 0.0), resolution=1.0, lethal_threshold=200)
    assert grid.is_unvisited((3, 1)) is True


def test_cstar_waits_instead_of_completing_when_skipped_cell_blocks_unvisited() -> None:
    """Không trả về ACTION_COMPLETE nếu vẫn còn ô chưa phủ phía sau ô tạm khóa 60s."""
    from usv_navigation.cstar_coverage import ACTION_PAUSED

    grid = CoverageGrid(
        CoverageGridConfig(x_min=0.0, x_max=3.0, y_min=0.0, y_max=1.0, cell_size_m=1.0)
    )
    planner = CStarCoveragePlanner(grid, CStarConfig(sweep_axis="x", sensor_radius_m=2.0))
    planner.initialize((0.5, 0.5))
    # (0,0) đã phủ, (1,0) bị khóa tạm 60s, (2,0) chưa phủ -> phải tạm chờ thay vì COMPLETE
    grid.mark_cell_unreachable(1.5, 0.5, duration_sec=60.0, now_sec=10.0)
    assert grid.has_active_skipped_cells() is True
    assert grid.has_unvisited_behind_skipped((0, 0)) is True

    res = planner.next_step(auto_advance=False)
    assert res.action == ACTION_PAUSED

    # Khi hết hạn 60s -> prune mở lại (1,0) và C* tiếp tục quét (1,0) -> (2,0)
    grid.prune_skipped_cells(71.0)
    assert grid.has_active_skipped_cells() is False
    res2 = planner.next_step(auto_advance=False)
    assert res2.target_cell == (1, 0)
