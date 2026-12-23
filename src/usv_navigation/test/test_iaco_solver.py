"""Unit tests bằng Python thuần cho usv_navigation.iaco_solver (không dùng NumPy)."""

import math
import random

from usv_navigation.iaco_solver import (
    UNREACHABLE_COST,
    brute_force_closed,
    brute_force_open,
    closed_tour_length,
    euclidean_distance_matrix,
    heading_penalty_costs,
    obstacle_aware_distance_matrix,
    solve_stage1_closed_tour,
    solve_stage2_open_path,
    stage1_default_params,
    stage2_default_params,
    weighted_tour_latency,
)


def test_euclidean_distance_matrix() -> None:
    pts = [(0.0, 0.0), (3.0, 4.0), (3.0, 0.0)]
    d_mat = euclidean_distance_matrix(pts)
    assert len(d_mat) == 3 and all(len(r) == 3 for r in d_mat)
    for i in range(3):
        assert math.isclose(d_mat[i][i], 0.0, abs_tol=1e-12)
        for j in range(3):
            assert math.isclose(d_mat[i][j], d_mat[j][i], rel_tol=1e-12)
    assert math.isclose(d_mat[0][1], 5.0, rel_tol=1e-9)
    assert math.isclose(d_mat[0][2], 3.0, rel_tol=1e-9)
    assert math.isclose(d_mat[1][2], 4.0, rel_tol=1e-9)


def test_stage1_matches_brute_force_m7() -> None:
    rng = random.Random(42)
    pts = [(rng.uniform(0.0, 10.0), rng.uniform(0.0, 10.0)) for _ in range(7)]
    weights = [1.0] * 7
    d_mat = euclidean_distance_matrix(pts)
    opt = brute_force_closed(d_mat)
    res = solve_stage1_closed_tour(pts, weights=weights, params=stage1_default_params(seed=42))
    assert sorted(res.order) == list(range(7))
    assert res.length <= opt.length * 1.001 + 1e-9


def test_stage1_m25_permutation_and_length_consistency() -> None:
    rng = random.Random(123)
    pts = [(rng.uniform(-5.0, 15.0), rng.uniform(-5.0, 15.0)) for _ in range(25)]
    weights = [float(rng.randint(1, 5)) for _ in range(25)]
    res = solve_stage1_closed_tour(pts, weights=weights, params=stage1_default_params(seed=123))
    assert sorted(res.order) == list(range(25))
    d_mat = euclidean_distance_matrix(pts)
    recomputed = closed_tour_length(res.order, d_mat)
    assert math.isclose(res.length, recomputed, rel_tol=1e-6, abs_tol=1e-6)


def test_stage1_rotation_starts_nearest_hotspot() -> None:
    pts = [(0.0, 0.0), (5.0, 0.0), (5.0, 4.0), (0.0, 4.0), (2.5, 2.0)]
    start_xy = (4.9, 3.9)  # Gần nhất với hotspot index 2
    res = solve_stage1_closed_tour(
        pts,
        start_xy=start_xy,
        params=stage1_default_params(seed=10),
    )
    assert res.order[0] == 2


def test_stage1_edge_cases() -> None:
    res0 = solve_stage1_closed_tour([])
    assert res0.order == [] and res0.length == 0.0

    res1 = solve_stage1_closed_tour([(1.0, 2.0)])
    assert res1.order == [0] and res1.length == 0.0

    res2 = solve_stage1_closed_tour([(0.0, 0.0), (3.0, 4.0)])
    assert sorted(res2.order) == [0, 1]
    assert math.isclose(res2.length, 10.0, rel_tol=1e-9)

    pts3 = [(0.0, 0.0), (3.0, 0.0), (0.0, 4.0)]
    res3 = solve_stage1_closed_tour(pts3)
    assert sorted(res3.order) == [0, 1, 2]
    assert math.isclose(res3.length, 12.0, rel_tol=1e-9)


def test_stage1_circle_no_crossings() -> None:
    n_pts = 12
    radius = 5.0
    pts_ordered = [
        (radius * math.cos(2.0 * math.pi * k / n_pts), radius * math.sin(2.0 * math.pi * k / n_pts))
        for k in range(n_pts)
    ]
    pts_shuffled = list(pts_ordered)
    random.Random(99).shuffle(pts_shuffled)

    expected_perimeter = n_pts * 2.0 * radius * math.sin(math.pi / n_pts)
    res = solve_stage1_closed_tour(pts_shuffled, params=stage1_default_params(seed=99))
    assert math.isclose(res.length, expected_perimeter, rel_tol=1e-6)


def test_stage2_k1_k2_and_brute_force_k6() -> None:
    start_pose = (0.0, 0.0, 0.0)
    res1 = solve_stage2_open_path(start_pose, [(2.0, 0.0)])
    assert res1.order == [0]
    assert math.isclose(res1.length, 2.0, rel_tol=1e-9)

    # K=2: target 0 ở (2, 0) thẳng mũi, target 1 ở (-2, 0) sau lưng
    res2 = solve_stage2_open_path(start_pose, [(2.0, 0.0), (-2.0, 0.0)])
    assert res2.order == [0, 1]

    rng = random.Random(7)
    targets = [(rng.uniform(-4.0, 6.0), rng.uniform(-4.0, 6.0)) for _ in range(6)]
    r_min = 0.45
    lambda_psi = 1.0
    res6 = solve_stage2_open_path(
        start_pose,
        targets,
        r_min=r_min,
        lambda_psi=lambda_psi,
        params=stage2_default_params(seed=7),
    )
    assert sorted(res6.order) == list(range(6))

    # Dựng lại ma trận C đúng công thức để kiểm tra brute_force_open
    sub_d = euclidean_distance_matrix(targets)
    penalties = heading_penalty_costs(
        (start_pose[0], start_pose[1]),
        start_pose[2],
        targets,
        r_min=r_min,
        lambda_psi=lambda_psi,
    )
    c_mat = [[0.0] * 7 for _ in range(7)]
    for i in range(6):
        c_mat[0][i + 1] = penalties[i]
        c_mat[i + 1][0] = UNREACHABLE_COST
        for j in range(6):
            c_mat[i + 1][j + 1] = sub_d[i][j]

    opt = brute_force_open(c_mat)
    assert res6.length <= opt.length * 1.001 + 1e-9


def test_stage2_heading_penalty_prefers_front_target() -> None:
    start_pose = (0.0, 0.0, 0.0)
    # Mục tiêu sau lưng (-0.85, 0.0) gần hơn mục tiêu trước mũi (+1.00, 0.0)
    # nhưng bị phạt quay đầu 0.45 * pi ~= 1.41 m -> vẫn phải chọn mục tiêu phía trước (+1.00, 0.0).
    targets = [(-0.85, 0.0), (1.00, 0.0)]
    res = solve_stage2_open_path(
        start_pose,
        targets,
        r_min=0.45,
        lambda_psi=1.0,
        params=stage2_default_params(seed=5),
    )
    assert res.order[0] == 1


def test_obstacle_aware_distance_matrix() -> None:
    grid = [[0] * 40 for _ in range(40)]
    # Tường dọc tại ix = 20 từ iy = 0..34 (chừa khe trống ở trên iy = 35..39)
    for iy in range(35):
        grid[iy][20] = 1
    pts = [(1.05, 0.55), (3.05, 0.55), (1.05, 1.55)]
    d_obs = obstacle_aware_distance_matrix(pts, grid, origin_xy=(0.0, 0.0), resolution=0.1)
    d_euc = euclidean_distance_matrix(pts)

    assert d_obs[0][1] > d_euc[0][1] * 1.20
    assert d_obs[0][1] < UNREACHABLE_COST
    assert math.isclose(d_obs[0][1], d_obs[1][0], rel_tol=1e-9)
    assert math.isclose(d_obs[0][2], d_euc[0][2], abs_tol=1e-9)

    # Đóng kín tường hoàn toàn -> UNREACHABLE_COST
    grid_closed = [list(row) for row in grid]
    for iy in range(40):
        grid_closed[iy][20] = 1
    d_blocked = obstacle_aware_distance_matrix(
        pts[:2], grid_closed, origin_xy=(0.0, 0.0), resolution=0.1
    )
    assert d_blocked[0][1] >= UNREACHABLE_COST


def test_weighted_tour_latency_and_stage1_dense_cluster_orientation() -> None:
    # 1. Kiểm tra công thức chính xác của weighted_tour_latency (với entry_cost = 0 và > 0)
    pts_sq = [(0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0)]
    d_sq = euclidean_distance_matrix(pts_sq)
    # Trọng số lệch hẳn về nút 3 (W=30.0) so với nút 1 (W=1.0), nút 2 (W=2.0)
    w_sq = [1.0, 1.0, 2.0, 30.0]

    # Đi theo [0, 1, 2, 3]: khoảng cách cộng dồn lần lượt là 0, 4, 8, 12
    lat_ccw = weighted_tour_latency([0, 1, 2, 3], d_sq, w_sq, entry_cost=0.0)
    assert math.isclose(lat_ccw, 1.0 * 0.0 + 1.0 * 4.0 + 2.0 * 8.0 + 30.0 * 12.0, abs_tol=1e-9)

    # Đi ngược [0, 3, 2, 1]: nút 3 (W=30) được ghé ngay ở khoảng cách 4 thay vì 12!
    lat_cw = weighted_tour_latency([0, 3, 2, 1], d_sq, w_sq, entry_cost=0.0)
    assert math.isclose(lat_cw, 1.0 * 0.0 + 30.0 * 4.0 + 2.0 * 8.0 + 1.0 * 12.0, abs_tol=1e-9)
    assert lat_cw < lat_ccw

    # Có entry_cost = 2.5 -> cộng thêm 2.5 * sum(W) = 2.5 * 34 = 85.0
    lat_cw_entry = weighted_tour_latency([0, 3, 2, 1], d_sq, w_sq, entry_cost=2.5)
    assert math.isclose(lat_cw_entry, lat_cw + 2.5 * sum(w_sq), abs_tol=1e-9)

    # 2. solve_stage1_closed_tour (M=4) phải giữ nguyên chiều dài chu trình ngắn nhất 16.0 m
    # VÀ chọn chiều xoay [0, 3, 2, 1] để vớt ổ rác dày đặc W=30 trước!
    res_sq = solve_stage1_closed_tour(
        pts_sq,
        weights=w_sq,
        start_xy=(0.05, 0.05),
        params=stage1_default_params(seed=11),
    )
    assert math.isclose(res_sq.length, 16.0, abs_tol=1e-6)
    assert res_sq.order == [0, 3, 2, 1]

    # 3. Kiểm tra cả trường hợp biên M=3 (tam giác cân từ đỉnh 0 tới nút 1 và nút 2)
    pts_tri = [(0.0, 0.0), (3.0, 2.0), (3.0, -2.0)]
    res_tri = solve_stage1_closed_tour(
        pts_tri,
        weights=[1.0, 1.0, 25.0],
        start_xy=(0.0, 0.0),
    )
    assert res_tri.order == [0, 2, 1]


def test_determinism_and_finiteness() -> None:
    rng = random.Random(2025)
    pts = [(rng.uniform(0.0, 20.0), rng.uniform(0.0, 20.0)) for _ in range(12)]
    weights = [rng.uniform(1.0, 5.0) for _ in range(12)]

    r1 = solve_stage1_closed_tour(pts, weights=weights, params=stage1_default_params(seed=77))
    r2 = solve_stage1_closed_tour(pts, weights=weights, params=stage1_default_params(seed=77))
    assert r1.order == r2.order
    assert math.isclose(r1.length, r2.length, rel_tol=1e-12)
    assert all(math.isfinite(v) for v in r1.convergence) and math.isfinite(r1.length)

    s1 = solve_stage2_open_path((0.0, 0.0, 0.2), pts[:8], params=stage2_default_params(seed=77))
    s2 = solve_stage2_open_path((0.0, 0.0, 0.2), pts[:8], params=stage2_default_params(seed=77))
    assert s1.order == s2.order
    assert math.isclose(s1.length, s2.length, rel_tol=1e-12)
    assert all(math.isfinite(v) for v in s1.convergence) and math.isfinite(s1.length)
