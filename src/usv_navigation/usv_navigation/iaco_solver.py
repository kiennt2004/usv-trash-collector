"""
Thư viện giải thuật IACO (Improved Ant Colony Optimization) bằng Python thuần.

Không phụ thuộc NumPy hay rclpy/ROS — chỉ sử dụng thư viện chuẩn của Python
(math, random, heapq, itertools, time, dataclasses, typing) để dễ đọc, dễ gỡ lỗi
và dễ nhúng trực tiếp vào báo cáo cũng như mọi node ROS 2.

Tham chiếu học thuật & mã nguồn:
- Yong Li, Changjun Tang et al., "An Unmanned Vessel Path Planning Method for
  Floating-Waste Cleaning Based on an Improved Ant Colony Algorithm",
  Journal of Marine Science and Engineering (JMSE), 2025, 13(8):1579
  (DOI: 10.3390/jmse13081579).
- Toán tử lai ghép OX1 & đột biến đảo ngược theo vrettasm/PyGeneticAlgorithms.
- Cơ chế kẹp biên Pheromone [tau_min, tau_max] theo Max-Min Ant System (MMAS).

Hỗ trợ 2 tầng tối ưu:
- Stage 1 (Vĩ mô): Closed-TSP trên bản đồ điểm nóng rác có trọng số tần suất W_j
  và ma trận khoảng cách tránh xuyên bờ (obstacle_aware_distance_matrix).
- Stage 2 (Vi mô): Open-TSP khóa điểm xuất phát tại mũi tàu P0, cộng phạt góc
  hướng mũi tàu tới mục tiêu đầu tiên (không nối cạnh quay về điểm xuất phát).
"""

from __future__ import annotations

from dataclasses import dataclass
import heapq
import itertools
import math
import random
import time
from typing import Dict, List, Optional, Sequence, Tuple

Point2D = Tuple[float, float]
Matrix2D = List[List[float]]

UNREACHABLE_COST: float = 1.0e9


@dataclass
class IACOParams:
    """Siêu tham số cho bộ giải IACO (ACO + GA OX1 + bay hơi thích ứng + MMAS)."""

    m: int = 50
    t_max: int = 300
    alpha: float = 1.0
    beta: float = 5.0
    rho0: float = 0.1
    k_rho: float = 0.4
    q: float = 1.0
    n_elite: int = 10
    p_mutation: float = 0.2
    best_deposit_weight: float = 2.0
    tau_min_ratio: Optional[float] = None
    patience: int = 80
    eps: float = 1.0e-6
    seed: Optional[int] = None
    local_search: bool = True


def stage1_default_params(seed: Optional[int] = None) -> IACOParams:
    """Cấu hình mặc định cho IACO Stage 1 (vĩ mô toàn bản đồ)."""
    return IACOParams(
        m=50,
        t_max=300,
        alpha=1.0,
        beta=5.0,
        rho0=0.1,
        k_rho=0.4,
        q=1.0,
        n_elite=10,
        p_mutation=0.2,
        best_deposit_weight=2.0,
        tau_min_ratio=None,
        patience=80,
        eps=1.0e-6,
        seed=seed,
        local_search=True,
    )


def stage2_default_params(seed: Optional[int] = None) -> IACOParams:
    """Cấu hình mặc định tốc độ cao cho IACO Stage 2 (vi mô trước camera)."""
    return IACOParams(
        m=25,
        t_max=100,
        alpha=1.0,
        beta=5.0,
        rho0=0.1,
        k_rho=0.4,
        q=1.0,
        n_elite=6,
        p_mutation=0.2,
        best_deposit_weight=2.0,
        tau_min_ratio=None,
        patience=30,
        eps=1.0e-6,
        seed=seed,
        local_search=True,
    )


@dataclass
class IACOResult:
    """Kết quả đầu ra của bộ giải IACO."""

    order: List[int]
    length: float
    convergence: List[float]
    iterations: int
    elapsed_ms: float


def wrap_to_pi(angle: float) -> float:
    """Chuẩn hóa góc (rad) về khoảng [-pi, pi)."""
    return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi


def _to_point_list(points: Sequence[Sequence[float]]) -> List[Point2D]:
    pts: List[Point2D] = []
    for p in points:
        if len(p) != 2:
            raise ValueError("Mỗi điểm 2D phải có đúng 2 tọa độ (x, y)")
        pts.append((float(p[0]), float(p[1])))
    return pts


def euclidean_distance_matrix(points: Sequence[Sequence[float]]) -> Matrix2D:
    """Tính ma trận khoảng cách Euclid đối xứng (N x N) bằng Python thuần."""
    pts = _to_point_list(points)
    n = len(pts)
    dist: Matrix2D = [[0.0] * n for _ in range(n)]
    for i in range(n):
        xi, yi = pts[i]
        for j in range(i + 1, n):
            xj, yj = pts[j]
            d = math.hypot(xi - xj, yi - yj)
            dist[i][j] = d
            dist[j][i] = d
    return dist


def _bresenham_cells(ix0: int, iy0: int, ix1: int, iy1: int) -> List[Tuple[int, int]]:
    """Sinh tất cả ô lưới (ix, iy) dọc đoạn thẳng nối (ix0, iy0) -> (ix1, iy1)."""
    cells: List[Tuple[int, int]] = []
    dx = abs(ix1 - ix0)
    dy = abs(iy1 - iy0)
    sx = 1 if ix0 < ix1 else -1
    sy = 1 if iy0 < iy1 else -1
    err = dx - dy
    x, y = ix0, iy0
    while True:
        cells.append((x, y))
        if x == ix1 and y == iy1:
            break
        e2 = 2 * err
        if e2 > -dy:
            err -= dy
            x += sx
        if e2 < dx:
            err += dx
            y += sy
    return cells


def _dijkstra_grid(
    src_ix: int,
    src_iy: int,
    free_mask: List[List[bool]],
    resolution: float,
) -> Matrix2D:
    """Chạy Dijkstra 8-liên thông từ ô (src_ix, src_iy) trên bản đồ ô trống."""
    height = len(free_mask)
    width = len(free_mask[0]) if height > 0 else 0
    dist_map: Matrix2D = [[math.inf] * width for _ in range(height)]
    dist_map[src_iy][src_ix] = 0.0
    pq: List[Tuple[float, int, int]] = [(0.0, src_ix, src_iy)]
    diag = resolution * math.sqrt(2.0)
    neighbors = (
        (1, 0, resolution),
        (-1, 0, resolution),
        (0, 1, resolution),
        (0, -1, resolution),
        (1, 1, diag),
        (1, -1, diag),
        (-1, 1, diag),
        (-1, -1, diag),
    )

    while pq:
        d_cur, cx, cy = heapq.heappop(pq)
        if d_cur > dist_map[cy][cx]:
            continue
        for dx, dy, step_cost in neighbors:
            nx, ny = cx + dx, cy + dy
            if 0 <= nx < width and 0 <= ny < height and free_mask[ny][nx]:
                # Tránh cắt chéo xuyên khe góc 2 ô tường liền kề
                if dx != 0 and dy != 0:
                    if not (free_mask[cy][nx] and free_mask[ny][cx]):
                        continue
                nd = d_cur + step_cost
                if nd < dist_map[ny][nx]:
                    dist_map[ny][nx] = nd
                    heapq.heappush(pq, (nd, nx, ny))
    return dist_map


def obstacle_aware_distance_matrix(
    points: Sequence[Sequence[float]],
    grid: Sequence[Sequence[float]],
    origin_xy: Point2D,
    resolution: float,
    blocked_value_threshold: float = 1.0,
) -> Matrix2D:
    """
    Tính ma trận khoảng cách tránh xuyên bờ/vật cản trên lưới 2D `grid[iy][ix]`.

    - Ô bị coi là chặn khi `grid[iy][ix] >= blocked_value_threshold`.
    - Nếu đoạn nối hai điểm thông thoáng (Bresenham không chạm ô chặn) -> dùng Euclid.
    - Nếu bị chặn -> dùng độ dài đường đi ngắn nhất Dijkstra 8-liên thông trên vùng trống
      (cộng thêm khoảng lệch từ điểm thực tới tâm ô). Không tới được -> UNREACHABLE_COST.
    - Quy ước biên: điểm nằm ngoài lưới hoặc nằm trên ô chặn sẽ dùng Euclid cho mọi cặp
      liên quan tới điểm đó.
    """
    pts = _to_point_list(points)
    if resolution <= 0.0:
        raise ValueError("resolution must be positive")
    height = len(grid)
    width = len(grid[0]) if height > 0 else 0
    if height == 0 or width == 0:
        raise ValueError("grid must be non-empty 2D sequence (H x W)")

    n = len(pts)
    if n == 0:
        return []

    dist = euclidean_distance_matrix(pts)
    ox, oy = float(origin_xy[0]), float(origin_xy[1])
    free_mask: List[List[bool]] = [
        [float(cell) < blocked_value_threshold for cell in row] for row in grid
    ]

    cells: List[Optional[Tuple[int, int]]] = []
    offsets: List[float] = [0.0] * n
    for idx, (px, py) in enumerate(pts):
        ix = math.floor((px - ox) / resolution)
        iy = math.floor((py - oy) / resolution)
        if 0 <= ix < width and 0 <= iy < height and free_mask[iy][ix]:
            cells.append((ix, iy))
            cx = ox + (ix + 0.5) * resolution
            cy = oy + (iy + 0.5) * resolution
            offsets[idx] = math.hypot(px - cx, py - cy)
        else:
            # Bắt (snap) về ô trống gần nhất trong bán kính 2 ô nếu điểm nằm sát mép bờ bị chặn
            snapped = None
            best_d2 = math.inf
            for dy in range(-2, 3):
                for dx in range(-2, 3):
                    nx, ny = ix + dx, iy + dy
                    if 0 <= nx < width and 0 <= ny < height and free_mask[ny][nx]:
                        cx = ox + (nx + 0.5) * resolution
                        cy = oy + (ny + 0.5) * resolution
                        d2 = (px - cx) ** 2 + (py - cy) ** 2
                        if d2 < best_d2:
                            best_d2 = d2
                            snapped = (nx, ny)
            cells.append(snapped)
            offsets[idx] = math.sqrt(best_d2) if snapped is not None else 0.0

    dijkstra_cache: Dict[int, Matrix2D] = {}
    for i in range(n):
        ci = cells[i]
        if ci is None:
            continue
        for j in range(i + 1, n):
            cj = cells[j]
            if cj is None:
                continue
            los_clear = True
            for bx, by in _bresenham_cells(ci[0], ci[1], cj[0], cj[1]):
                if not free_mask[by][bx]:
                    los_clear = False
                    break
            if los_clear:
                continue

            if i not in dijkstra_cache:
                dijkstra_cache[i] = _dijkstra_grid(ci[0], ci[1], free_mask, resolution)
            path_len = dijkstra_cache[i][cj[1]][cj[0]]
            if math.isfinite(path_len):
                val = max(path_len + offsets[i] + offsets[j], dist[i][j])
            else:
                val = UNREACHABLE_COST
            dist[i][j] = val
            dist[j][i] = val

    return dist


def heading_penalty_costs(
    start_xy: Point2D,
    start_yaw: float,
    targets: Sequence[Sequence[float]],
    r_min: float = 0.28,
    lambda_psi: float = 1.0,
) -> List[float]:
    """
    Tính chi phí hiệu dụng từ mũi tàu (P0, yaw) tới từng mục tiêu Tj:
        C(P0, Tj) = ||P0 - Tj||_2 + lambda_psi * r_min * |wrap_to_pi(atan2(dy, dx) - yaw)|.
    """
    tgt = _to_point_list(targets)
    sx, sy = float(start_xy[0]), float(start_xy[1])
    syaw = float(start_yaw)
    factor = float(lambda_psi) * float(r_min)
    costs: List[float] = []
    for tx, ty in tgt:
        dx = tx - sx
        dy = ty - sy
        euclid = math.hypot(dx, dy)
        d_psi = abs(wrap_to_pi(math.atan2(dy, dx) - syaw))
        costs.append(euclid + factor * d_psi)
    return costs


def closed_tour_length(order: Sequence[int], dist_matrix: Sequence[Sequence[float]]) -> float:
    """Tính tổng độ dài chu trình khép kín theo ma trận chi phí `dist_matrix`."""
    n = len(order)
    if n <= 1:
        return 0.0
    total = 0.0
    for idx in range(n):
        u = order[idx]
        v = order[(idx + 1) % n]
        total += float(dist_matrix[u][v])
    return total


def weighted_tour_latency(
    order: Sequence[int],
    dist_matrix: Sequence[Sequence[float]],
    weights: Sequence[float],
    entry_cost: float = 0.0,
) -> float:
    """
    Tính tổng độ trễ có trọng số tần suất rác dọc chu trình:
        sum_{k=0..M-1} W_{order[k]} * (entry_cost + sum_{r=0..k-1} D[order[r]][order[r+1]]).

    Giá trị nhỏ hơn nghĩa là các cụm điểm nóng có tần suất `W_j` cao được tàu ghé thăm SỚM HƠN.
    """
    n = len(order)
    if n == 0:
        return 0.0
    cum_dist = float(entry_cost)
    total_latency = float(weights[order[0]]) * cum_dist
    for k in range(1, n):
        cum_dist += float(dist_matrix[order[k - 1]][order[k]])
        total_latency += float(weights[order[k]]) * cum_dist
    return total_latency


def open_path_length(
    order_with_start: Sequence[int],
    cost_matrix: Sequence[Sequence[float]],
) -> float:
    """Tính tổng chi phí đường đi mở (không quay về điểm đầu) theo `cost_matrix`."""
    n = len(order_with_start)
    if n <= 1:
        return 0.0
    total = 0.0
    for idx in range(n - 1):
        total += float(cost_matrix[order_with_start[idx]][order_with_start[idx + 1]])
    return total


def brute_force_closed(dist_matrix: Sequence[Sequence[float]]) -> IACOResult:
    """Tìm nghiệm tối ưu tuyệt đối Closed-TSP bằng vét cạn (chỉ dùng cho N <= 9)."""
    n = len(dist_matrix)
    if n > 9:
        raise ValueError("brute_force_closed is intended only for N <= 9")
    t0 = time.perf_counter()
    if n <= 1:
        return IACOResult(list(range(n)), 0.0, [0.0], 0, 0.0)
    best_len = math.inf
    best_order: List[int] = list(range(n))
    for rest in itertools.permutations(range(1, n)):
        cand = [0, *rest]
        length = closed_tour_length(cand, dist_matrix)
        if length < best_len:
            best_len = length
            best_order = cand
    elapsed = (time.perf_counter() - t0) * 1000.0
    return IACOResult(best_order, best_len, [best_len], 1, elapsed)


def brute_force_open(cost_matrix: Sequence[Sequence[float]]) -> IACOResult:
    """Tìm nghiệm tối ưu tuyệt đối Open-TSP cố định nút 0 ở đầu (chỉ dùng cho N <= 9)."""
    n = len(cost_matrix)
    if n > 9:
        raise ValueError("brute_force_open is intended only for N <= 9")
    t0 = time.perf_counter()
    if n <= 1:
        return IACOResult(list(range(n)), 0.0, [0.0], 0, 0.0)
    best_len = math.inf
    best_order: List[int] = list(range(n))
    for rest in itertools.permutations(range(1, n)):
        cand = [0, *rest]
        length = open_path_length(cand, cost_matrix)
        if length < best_len:
            best_len = length
            best_order = cand
    elapsed = (time.perf_counter() - t0) * 1000.0
    return IACOResult(best_order, best_len, [best_len], 1, elapsed)


def _is_symmetric_submatrix(mat: Matrix2D, start_idx: int) -> bool:
    n = len(mat)
    for i in range(start_idx, n):
        for j in range(i + 1, n):
            if abs(mat[i][j] - mat[j][i]) > 1.0e-9 * max(1.0, abs(mat[i][j]), abs(mat[j][i])):
                return False
    return True


def _rotate_list(seq: List[int], shift: int) -> List[int]:
    if not seq:
        return []
    k = shift % len(seq)
    return seq[k:] + seq[:k]


class IACOSolver:
    """Bộ giải IACO bằng Python thuần: ACO từng kiến + GA (OX1, Inversion) + MMAS + 2-Opt."""

    def __init__(self, params: Optional[IACOParams] = None) -> None:
        self.params = params if params is not None else IACOParams()
        self.rng = random.Random(self.params.seed)

    def _nearest_neighbor_length(
        self,
        cost_matrix: Matrix2D,
        closed: bool,
        start_node: int,
    ) -> float:
        n = len(cost_matrix)
        visited = [False] * n
        tour = [start_node]
        visited[start_node] = True
        cur = start_node
        for _ in range(1, n):
            best_nxt = -1
            best_cost = math.inf
            row = cost_matrix[cur]
            for cand in range(n):
                if not visited[cand] and row[cand] < best_cost:
                    best_cost = row[cand]
                    best_nxt = cand
            if best_nxt < 0:
                best_nxt = next(i for i in range(n) if not visited[i])
            tour.append(best_nxt)
            visited[best_nxt] = True
            cur = best_nxt
        return closed_tour_length(tour, cost_matrix) if closed else open_path_length(
            tour, cost_matrix
        )

    def _construct_single_ant_tour(
        self,
        prob_mat: Matrix2D,
        n: int,
        fixed_start: Optional[int],
    ) -> List[int]:
        """Xây dựng lộ trình cho 1 con kiến theo quy tắc roulette từng bước."""
        start = fixed_start if fixed_start is not None else self.rng.randrange(n)
        visited = [False] * n
        tour = [start]
        visited[start] = True
        cur = start

        for _ in range(1, n):
            row = prob_mat[cur]
            candidates: List[int] = []
            weights: List[float] = []
            total_w = 0.0
            for nxt in range(n):
                if not visited[nxt]:
                    candidates.append(nxt)
                    w = row[nxt]
                    if math.isfinite(w) and w > 0.0:
                        weights.append(w)
                        total_w += w
                    else:
                        weights.append(0.0)

            if total_w > 0.0 and math.isfinite(total_w):
                pick_val = self.rng.random() * total_w
                acc = 0.0
                chosen = candidates[-1]
                for cand, w in zip(candidates, weights):
                    acc += w
                    if acc >= pick_val:
                        chosen = cand
                        break
            else:
                chosen = self.rng.choice(candidates)

            tour.append(chosen)
            visited[chosen] = True
            cur = chosen
        return tour

    def _ox1_segment(self, p1: Sequence[int], p2: Sequence[int]) -> List[int]:
        """Toán tử lai ghép thứ tự OX1 vòng tròn (theo vrettasm/PyGeneticAlgorithms)."""
        size = len(p1)
        if size <= 2:
            return list(p1)
        c1, c2 = sorted(self.rng.sample(range(size), 2))
        if c1 == 0 and c2 == size - 1:
            c2 -= 1

        child = [-1] * size
        in_child = set()
        for idx in range(c1, c2 + 1):
            gene = p1[idx]
            child[idx] = gene
            in_child.add(gene)

        fill_pos = (c2 + 1) % size
        for offset in range(size):
            gene = p2[(c2 + 1 + offset) % size]
            if gene not in in_child:
                child[fill_pos] = gene
                in_child.add(gene)
                fill_pos = (fill_pos + 1) % size
        return child

    def _inversion_segment(self, seg: List[int]) -> List[int]:
        """Đột biến đảo ngược một đoạn con ngẫu nhiên trên hoán vị."""
        size = len(seg)
        if size <= 1:
            return seg
        r1, r2 = sorted(self.rng.sample(range(size), 2))
        out = list(seg)
        out[r1 : r2 + 1] = reversed(out[r1 : r2 + 1])
        return out

    @staticmethod
    def _two_opt(
        tour: Sequence[int],
        cost_matrix: Matrix2D,
        closed: bool,
        fixed_start: Optional[int],
        is_symmetric_body: bool,
        max_passes: Optional[int] = None,
    ) -> Tuple[List[int], float]:
        """Tối ưu cục bộ 2-Opt gỡ cạnh cắt chéo với delta O(1) khi ma trận đối xứng."""
        out = list(tour)
        n = len(out)
        if n <= 3:
            length = closed_tour_length(out, cost_matrix) if closed else open_path_length(
                out, cost_matrix
            )
            return out, length

        i_min = 1 if (not closed and fixed_start is not None) else 0
        passes = 0
        improved = True
        while improved and (max_passes is None or passes < max_passes):
            improved = False
            passes += 1
            for i in range(i_min, n - 1):
                j_end = n - 1 if (not closed or i > 0) else n - 2
                for j in range(i + 1, j_end + 1):
                    if is_symmetric_body:
                        a = out[i - 1]
                        b = out[i]
                        c = out[j]
                        if closed:
                            d = out[(j + 1) % n]
                            delta = (
                                cost_matrix[a][c]
                                + cost_matrix[b][d]
                                - cost_matrix[a][b]
                                - cost_matrix[c][d]
                            )
                        elif j < n - 1:
                            d = out[j + 1]
                            delta = (
                                cost_matrix[a][c]
                                + cost_matrix[b][d]
                                - cost_matrix[a][b]
                                - cost_matrix[c][d]
                            )
                        else:
                            delta = cost_matrix[a][c] - cost_matrix[a][b]
                    else:
                        cand = list(out)
                        cand[i : j + 1] = reversed(cand[i : j + 1])
                        old_len = (
                            closed_tour_length(out, cost_matrix)
                            if closed
                            else open_path_length(out, cost_matrix)
                        )
                        new_len = (
                            closed_tour_length(cand, cost_matrix)
                            if closed
                            else open_path_length(cand, cost_matrix)
                        )
                        delta = new_len - old_len

                    if delta < -1.0e-12:
                        out[i : j + 1] = reversed(out[i : j + 1])
                        improved = True

        final_len = (
            closed_tour_length(out, cost_matrix)
            if closed
            else open_path_length(out, cost_matrix)
        )
        return out, final_len

    def _deposit_single_tour(
        self,
        tau: Matrix2D,
        tour: Sequence[int],
        length: float,
        closed: bool,
        q: float,
        weight_scale: float = 1.0,
    ) -> None:
        delta = (weight_scale * q) / max(length, self.params.eps)
        n = len(tour)
        if closed:
            for idx in range(n):
                u = tour[idx]
                v = tour[(idx + 1) % n]
                tau[u][v] += delta
                tau[v][u] += delta
        else:
            for idx in range(n - 1):
                tau[tour[idx]][tour[idx + 1]] += delta

    def _run(
        self,
        cost_matrix: Matrix2D,
        eta: Matrix2D,
        closed: bool,
        fixed_start: Optional[int],
    ) -> IACOResult:
        """Vòng lặp chính IACO dùng chung cho Stage 1 (closed) và Stage 2 (open)."""
        t_start = time.perf_counter()
        n = len(cost_matrix)
        p = self.params

        start_for_nn = 0 if fixed_start is None else fixed_start
        l_nn = max(self._nearest_neighbor_length(cost_matrix, closed, start_for_nn), p.eps)
        tau0 = 1.0 / (max(p.rho0, p.eps) * l_nn)
        tau: Matrix2D = [[0.0 if i == j else tau0 for j in range(n)] for i in range(n)]

        # Tính trước eta^beta một lần ngoài vòng lặp
        eta_beta: Matrix2D = [[0.0] * n for _ in range(n)]
        for i in range(n):
            for j in range(n):
                if i != j and eta[i][j] > 0.0:
                    eta_beta[i][j] = eta[i][j] ** p.beta

        is_symmetric_body = _is_symmetric_submatrix(cost_matrix, 0 if closed else 1)

        best_tour = list(range(n))
        best_len = math.inf
        convergence: List[float] = []
        no_improve = 0
        ratio = p.tau_min_ratio if p.tau_min_ratio is not None else (1.0 / max(2 * n, 2))
        iters_done = 0

        for it in range(p.t_max):
            iters_done = it + 1
            rho = min(0.95, max(p.eps, p.rho0 + p.k_rho * (it / max(p.t_max, 1))))

            # Ma trận trọng số chọn bước tau^alpha * eta^beta cho vòng lặp hiện tại
            prob_mat: Matrix2D = [[0.0] * n for _ in range(n)]
            alpha_is_one = p.alpha == 1.0
            for i in range(n):
                row_tau = tau[i]
                row_eb = eta_beta[i]
                row_p = prob_mat[i]
                for j in range(n):
                    if i != j:
                        t_val = row_tau[j] if alpha_is_one else (row_tau[j] ** p.alpha)
                        row_p[j] = t_val * row_eb[j]

            # 1. Xây dựng lộ trình cho từng con kiến trong đàn m con
            tours: List[List[int]] = []
            lengths: List[float] = []
            for _ in range(p.m):
                ant_tour = self._construct_single_ant_tour(prob_mat, n, fixed_start)
                ant_len = (
                    closed_tour_length(ant_tour, cost_matrix)
                    if closed
                    else open_path_length(ant_tour, cost_matrix)
                )
                tours.append(ant_tour)
                lengths.append(ant_len)

            # 2. Toán tử Di truyền GA (OX1 + Đột biến đảo ngược) trên nhóm kiến ưu tú
            n_elite_eff = min(p.n_elite, p.m)
            ga_seg_len = n - (1 if (not closed and fixed_start is not None) else 0)
            child_tours: List[List[int]] = []
            child_lens: List[float] = []
            if n_elite_eff >= 2 and ga_seg_len >= 3:
                elite_idx = sorted(range(p.m), key=lambda k: lengths[k])[:n_elite_eff]
                shuffled = list(elite_idx)
                self.rng.shuffle(shuffled)
                for k in range(n_elite_eff):
                    p1 = tours[shuffled[k]]
                    p2 = tours[shuffled[(k + 1) % n_elite_eff]]
                    if not closed and fixed_start is not None:
                        seg = self._ox1_segment(p1[1:], p2[1:])
                        if self.rng.random() < p.p_mutation:
                            seg = self._inversion_segment(seg)
                        child = [fixed_start, *seg]
                    else:
                        child = self._ox1_segment(p1, p2)
                        if self.rng.random() < p.p_mutation:
                            child = self._inversion_segment(child)
                    c_len = (
                        closed_tour_length(child, cost_matrix)
                        if closed
                        else open_path_length(child, cost_matrix)
                    )
                    child_tours.append(child)
                    child_lens.append(c_len)

                if p.local_search and child_tours:
                    best_c = min(range(len(child_lens)), key=lambda idx: child_lens[idx])
                    opt_c, opt_len = self._two_opt(
                        child_tours[best_c],
                        cost_matrix,
                        closed,
                        fixed_start,
                        is_symmetric_body,
                        max_passes=1,
                    )
                    child_tours[best_c] = opt_c
                    child_lens[best_c] = opt_len

            # 3. Cập nhật nghiệm tốt nhất toàn cục
            best_ant = min(range(p.m), key=lambda idx: lengths[idx])
            cand_tour = tours[best_ant]
            cand_len = lengths[best_ant]
            if child_lens:
                best_child = min(range(len(child_lens)), key=lambda idx: child_lens[idx])
                if child_lens[best_child] < cand_len:
                    cand_tour = child_tours[best_child]
                    cand_len = child_lens[best_child]

            if cand_len < best_len - 1.0e-12:
                best_len = cand_len
                best_tour = list(cand_tour)
                no_improve = 0
            else:
                no_improve += 1

            # 4. Bay hơi & bồi đắp Pheromone kép (đàn kiến + con GA + global best)
            keep = 1.0 - rho
            for i in range(n):
                row_tau = tau[i]
                for j in range(n):
                    row_tau[j] *= keep

            for ant_tour, ant_len in zip(tours, lengths):
                self._deposit_single_tour(tau, ant_tour, ant_len, closed, p.q, 1.0)
            for c_tour, c_len in zip(child_tours, child_lens):
                self._deposit_single_tour(tau, c_tour, c_len, closed, p.q, 1.0)
            if p.best_deposit_weight > 0.0:
                self._deposit_single_tour(
                    tau, best_tour, best_len, closed, p.q, p.best_deposit_weight
                )

            # 5. Kẹp biên MMAS [tau_min, tau_max]
            tau_max = 1.0 / (rho * max(best_len, p.eps))
            tau_min = tau_max * ratio
            for i in range(n):
                row_tau = tau[i]
                for j in range(n):
                    if i == j:
                        row_tau[j] = 0.0
                    elif row_tau[j] < tau_min:
                        row_tau[j] = tau_min
                    elif row_tau[j] > tau_max:
                        row_tau[j] = tau_max

            convergence.append(best_len)
            if p.patience > 0 and no_improve >= p.patience:
                break

        if p.local_search and n >= 4:
            best_tour, best_len = self._two_opt(
                best_tour,
                cost_matrix,
                closed,
                fixed_start,
                is_symmetric_body,
                max_passes=None,
            )
            if convergence:
                convergence[-1] = min(convergence[-1], best_len)

        elapsed_ms = (time.perf_counter() - t_start) * 1000.0
        return IACOResult(
            order=best_tour,
            length=float(best_len),
            convergence=convergence,
            iterations=iters_done,
            elapsed_ms=elapsed_ms,
        )


def solve_stage1_closed_tour(
    points: Sequence[Sequence[float]],
    weights: Optional[Sequence[float]] = None,
    dist_matrix: Optional[Sequence[Sequence[float]]] = None,
    start_xy: Optional[Point2D] = None,
    params: Optional[IACOParams] = None,
) -> IACOResult:
    """
    IACO Stage 1 (Vĩ mô): Giải Closed-TSP qua M điểm nóng rác toàn bản đồ.

    Trọng số tần suất W_j (`weights`) chỉ dẫn hướng Heuristic eta[i][j] = W_j / (D[i][j] + eps),
    còn hàm mục tiêu tối ưu vẫn là tổng chiều dài chu trình khép kín.
    Nếu truyền `start_xy`, kết quả sẽ xoay vòng để bắt đầu tại điểm nóng gần nhất.
    """
    t0 = time.perf_counter()
    pts = _to_point_list(points)
    m_pts = len(pts)

    if m_pts == 0:
        return IACOResult([], 0.0, [], 0, 0.0)

    if dist_matrix is None:
        d_mat = euclidean_distance_matrix(pts)
    else:
        d_mat = [[float(v) for v in row] for row in dist_matrix]
        if len(d_mat) != m_pts or any(len(r) != m_pts for r in d_mat):
            raise ValueError(f"dist_matrix must have shape ({m_pts}, {m_pts})")

    def _rotate_to_start(seq: List[int]) -> List[int]:
        if start_xy is None or not seq:
            return seq
        sx, sy = float(start_xy[0]), float(start_xy[1])
        nearest = min(range(m_pts), key=lambda k: math.hypot(pts[k][0] - sx, pts[k][1] - sy))
        pos = seq.index(nearest)
        return _rotate_list(seq, pos)

    if weights is None:
        w_list = [1.0] * m_pts
    else:
        w_list = [max(float(w), 1.0e-9) for w in weights]
        if len(w_list) != m_pts:
            raise ValueError(f"weights must have length {m_pts}")

    def _orient_min_weighted_latency(fwd: List[int]) -> Tuple[List[int], float]:
        fwd_len = closed_tour_length(fwd, d_mat)
        if len(fwd) < 3:
            return fwd, fwd_len
        rev = [fwd[0], *reversed(fwd[1:])]
        rev_len = closed_tour_length(rev, d_mat)
        if rev_len <= fwd_len + 1.0e-6 and (
            weighted_tour_latency(rev, d_mat, w_list)
            < weighted_tour_latency(fwd, d_mat, w_list)
        ):
            return rev, rev_len
        return fwd, fwd_len

    if m_pts == 1:
        return IACOResult([0], 0.0, [0.0], 0, 0.0)
    if m_pts == 2:
        order = _rotate_to_start([0, 1])
        length = closed_tour_length(order, d_mat)
        return IACOResult(order, length, [length], 0, 0.0)
    if m_pts == 3:
        order = _rotate_to_start([0, 1, 2])
        order, length = _orient_min_weighted_latency(order)
        elapsed = (time.perf_counter() - t0) * 1000.0
        return IACOResult(order, length, [length], 0, elapsed)

    cfg = params if params is not None else stage1_default_params()

    eta: Matrix2D = [
        [
            0.0 if i == j else (1.0 + math.log1p(w_list[j])) / (d_mat[i][j] + cfg.eps)
            for j in range(m_pts)
        ]
        for i in range(m_pts)
    ]

    solver = IACOSolver(cfg)
    result = solver._run(d_mat, eta, closed=True, fixed_start=None)
    rotated = _rotate_to_start(result.order)
    result.order, result.length = _orient_min_weighted_latency(rotated)
    result.elapsed_ms = (time.perf_counter() - t0) * 1000.0
    return result


def solve_stage2_open_path(
    start_pose: Tuple[float, float, float],
    targets: Sequence[Sequence[float]],
    r_min: float = 0.28,
    lambda_psi: float = 1.0,
    dist_matrix: Optional[Sequence[Sequence[float]]] = None,
    params: Optional[IACOParams] = None,
) -> IACOResult:
    """
    IACO Stage 2 (Vi mô): Giải Open-TSP từ mũi tàu `start_pose = (x, y, yaw)`
    qua K mục tiêu `targets`, không quay về điểm xuất phát.

    - Nếu truyền `dist_matrix`, phải có shape (K+1, K+1) với nút 0 là tàu.
    - Trả về `order` là chỉ số 0-based vào `targets` (đã bỏ nút tàu 0).
    """
    t0 = time.perf_counter()
    tgt = _to_point_list(targets)
    k_pts = len(tgt)
    if k_pts == 0:
        return IACOResult([], 0.0, [], 0, 0.0)

    sx, sy, syaw = float(start_pose[0]), float(start_pose[1]), float(start_pose[2])
    n_total = k_pts + 1
    c_mat: Matrix2D = [[0.0] * n_total for _ in range(n_total)]

    heading_penalties: List[float] = []
    factor = float(lambda_psi) * float(r_min)
    for tx, ty in tgt:
        d_psi = abs(wrap_to_pi(math.atan2(ty - sy, tx - sx) - syaw))
        heading_penalties.append(factor * d_psi)

    if dist_matrix is not None:
        if len(dist_matrix) != n_total or any(len(r) != n_total for r in dist_matrix):
            raise ValueError(f"dist_matrix must have shape ({n_total}, {n_total})")
        for i in range(1, n_total):
            for j in range(1, n_total):
                c_mat[i][j] = float(dist_matrix[i][j])
        for j in range(1, n_total):
            c_mat[0][j] = float(dist_matrix[0][j]) + heading_penalties[j - 1]
    else:
        sub_d = euclidean_distance_matrix(tgt)
        for i in range(k_pts):
            for j in range(k_pts):
                c_mat[i + 1][j + 1] = sub_d[i][j]
        for j, (tx, ty) in enumerate(tgt):
            c_mat[0][j + 1] = math.hypot(tx - sx, ty - sy) + heading_penalties[j]

    for j in range(1, n_total):
        c_mat[j][0] = UNREACHABLE_COST
    for i in range(n_total):
        c_mat[i][i] = 0.0

    if k_pts == 1:
        length = c_mat[0][1]
        elapsed = (time.perf_counter() - t0) * 1000.0
        return IACOResult([0], length, [length], 0, elapsed)

    if k_pts == 2:
        l1 = c_mat[0][1] + c_mat[1][2]
        l2 = c_mat[0][2] + c_mat[2][1]
        order, best_len = ([0, 1], l1) if l1 <= l2 else ([1, 0], l2)
        elapsed = (time.perf_counter() - t0) * 1000.0
        return IACOResult(order, best_len, [best_len], 0, elapsed)

    cfg = params if params is not None else stage2_default_params()
    eta: Matrix2D = [[0.0] * n_total for _ in range(n_total)]
    for i in range(n_total):
        for j in range(1, n_total):
            if i != j:
                eta[i][j] = 1.0 / (c_mat[i][j] + cfg.eps)

    solver = IACOSolver(cfg)
    raw = solver._run(c_mat, eta, closed=False, fixed_start=0)
    target_order = [node - 1 for node in raw.order[1:]]
    elapsed = (time.perf_counter() - t0) * 1000.0
    return IACOResult(
        order=target_order,
        length=raw.length,
        convergence=raw.convergence,
        iterations=raw.iterations,
        elapsed_ms=elapsed,
    )


if __name__ == "__main__":
    rng1 = random.Random(0)
    pts_s1 = [(rng1.uniform(0.0, 30.0), rng1.uniform(-2.0, 2.0)) for _ in range(30)]
    w_s1 = [float(rng1.randint(1, 10)) for _ in range(30)]
    res_s1 = solve_stage1_closed_tour(pts_s1, weights=w_s1, params=stage1_default_params(seed=0))
    print(
        f"[Benchmark Stage 1 - Pure Python] M=30: length={res_s1.length:.3f} m, "
        f"iters={res_s1.iterations}, time={res_s1.elapsed_ms:.2f} ms"
    )

    rng2 = random.Random(1)
    pts_s2 = [(rng2.uniform(0.5, 8.0), rng2.uniform(-1.8, 1.8)) for _ in range(10)]
    res_s2 = solve_stage2_open_path(
        (0.0, 0.0, 0.0),
        pts_s2,
        params=stage2_default_params(seed=1),
    )
    print(
        f"[Benchmark Stage 2 - Pure Python] K=10: length={res_s2.length:.3f} m, "
        f"iters={res_s2.iterations}, time={res_s2.elapsed_ms:.2f} ms"
    )
