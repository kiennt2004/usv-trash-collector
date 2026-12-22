"""
Thuật toán phủ bề mặt trực tuyến C* Coverage và lưới CoverageGrid bằng Python thuần.

Không phụ thuộc NumPy hay rclpy/ROS — chỉ dùng thư viện chuẩn Python để chạy nhẹ
trên Raspberry Pi 5 và dễ dàng kiểm thử độc lập hoặc nhúng vào node ROS 2.

Bám sát thiết kế Mục 3.1 (Báo cáo Tuần 12) & Mục 6 (.agents/rules/usv-ros2.md):
- Lưới phủ mặt nước `CoverageGrid`: lưu 3 trạng thái `UNVISITED (0)`, `COVERED (1)`,
  `BLOCKED (2)` và hỗ trợ đồng bộ bờ kè/vật cản từ camera U-Net hoặc Costmap Nav2.
- Đồ thị phủ nhanh `RapidlyCoveringGraph` (RCG) mở rộng lũy tiến theo bán kính cảm biến
  và hỗ trợ cắt tỉa nút thừa (Pruning -> Essential Nodes, thỏa mãn chuẩn phẳng Euler).
- Quét luống cày Boustrophedon (ưu tiên đi dọc kênh `x` hoặc ngang `y` như sơ đồ
  `Trái -> Lên -> Xuống -> Phải`) nhằm tối thiểu hóa số lần quay đầu.
- Cơ chế 1 — Thoát khỏi ngõ cụt (`Escaping Dead-Ends`): dùng A* tìm đường ngắn nhất tới
  Retreat Node gần nhất trong RCG.
- Cơ chế 2 — Ngăn ngừa lỗ rỗng (`Coverage Holes Prevention`): dùng Flood-Fill phát hiện
  vùng cô lập nhỏ kề cạnh và chạy Local TSP (Nearest Neighbor + 2-Opt) vá ngay tại chỗ.
- Hỗ trợ `pause()` / `resume_from()` để nhường quyền cho IACO Stage 2 + Quét 360° khi
  Camera AI phát hiện rác trong lúc đang quét Pha 1.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import heapq
import math
import time
from typing import Dict, Iterable, List, Optional, Sequence, Set, Tuple

Cell = Tuple[int, int]
Point2D = Tuple[float, float]

CELL_UNVISITED: int = 0
CELL_COVERED: int = 1
CELL_BLOCKED: int = 2

ACTION_BOUSTROPHEDON: str = "BOUSTROPHEDON"
ACTION_HOLE_TSP: str = "HOLE_TSP"
ACTION_DEAD_END_RETREAT: str = "DEAD_END_RETREAT"
ACTION_COMPLETE: str = "COMPLETE"
ACTION_PAUSED: str = "PAUSED"


@dataclass
class CoverageGridConfig:
    """Cấu hình khung nhiệm vụ (Mission Bounding Box) cho CoverageGrid."""

    x_min: float = -2.0
    x_max: float = 28.0
    y_min: float = -2.5
    y_max: float = 2.5
    cell_size_m: float = 0.60


@dataclass
class CStarConfig:
    """Tham số thuật toán C* Coverage."""

    # "x": cày dọc chiều dài kênh (+X/-X), dịch dần theo +Y (tối ưu kênh hẹp dài)
    # "y": cày dọc trục Y theo thứ tự chuẩn báo cáo (Trái -> Lên -> Xuống -> Phải)
    sweep_axis: str = "x"
    sensor_radius_m: float = 3.0
    max_hole_cells: int = 8
    simplify_waypoints: bool = True
    allow_diagonal_astar: bool = False


@dataclass
class CStarStepResult:
    """Kết quả mỗi bước ra quyết định của C* Coverage."""

    action: str
    path_cells: List[Cell]
    waypoints_world: List[Point2D]
    coverage_ratio: float
    target_cell: Optional[Cell] = None


@dataclass
class CStarCoverageSummary:
    """Thống kê tổng hợp sau khi chạy hết toàn bộ một phiên phủ bề mặt C*."""

    completed: bool
    coverage_ratio: float
    total_steps: int
    total_path_length_m: float
    num_turns: int
    dead_end_escapes: int
    hole_tsp_triggers: int
    trajectory_cells: List[Cell]
    trajectory_world: List[Point2D]
    rcg_node_count: int
    rcg_edge_count: int
    essential_node_count: int
    elapsed_ms: float


class CoverageGrid:
    """
    Lưới 2D nhẹ bằng Python thuần lưu trạng thái phủ bề mặt mặt nước (`cells[iy][ix]`).

    Trạng thái từng ô:
      - `CELL_UNVISITED (0)`: vùng nước chưa quét.
      - `CELL_COVERED (1)`: vùng nước đã quét qua.
      - `CELL_BLOCKED (2)`: bờ kè / vật cản tĩnh không thể đi vào.
    """

    def __init__(self, config: Optional[CoverageGridConfig] = None) -> None:
        self.config = config if config is not None else CoverageGridConfig()
        if self.config.cell_size_m <= 0.0:
            raise ValueError("cell_size_m must be positive")
        if self.config.x_max <= self.config.x_min or self.config.y_max <= self.config.y_min:
            raise ValueError("Invalid grid bounds: max must be greater than min")

        self.cell_size: float = float(self.config.cell_size_m)
        self.origin_x: float = float(self.config.x_min)
        self.origin_y: float = float(self.config.y_min)
        self.width: int = max(
            1, int(math.ceil((self.config.x_max - self.origin_x) / self.cell_size))
        )
        self.height: int = max(
            1, int(math.ceil((self.config.y_max - self.origin_y) / self.cell_size))
        )
        self.cells: List[List[int]] = [
            [CELL_UNVISITED] * self.width for _ in range(self.height)
        ]
        self._costmap_blocked_cells: Set[Cell] = set()
        self._skipped_cells: Dict[Cell, float] = {}

    def in_bounds(self, ix: int, iy: int) -> bool:
        return 0 <= ix < self.width and 0 <= iy < self.height

    def world_to_grid(self, x: float, y: float) -> Optional[Cell]:
        ix = math.floor((float(x) - self.origin_x) / self.cell_size)
        iy = math.floor((float(y) - self.origin_y) / self.cell_size)
        if self.in_bounds(ix, iy):
            return (ix, iy)
        return None

    def grid_to_world(self, ix: int, iy: int) -> Point2D:
        wx = self.origin_x + (ix + 0.5) * self.cell_size
        wy = self.origin_y + (iy + 0.5) * self.cell_size
        return (wx, wy)

    def get(self, ix: int, iy: int) -> int:
        if not self.in_bounds(ix, iy):
            return CELL_BLOCKED
        return self.cells[iy][ix]

    def set_cell(self, ix: int, iy: int, state: int) -> None:
        if self.in_bounds(ix, iy):
            self.cells[iy][ix] = state

    def is_blocked(self, cell: Cell) -> bool:
        return self.get(cell[0], cell[1]) == CELL_BLOCKED

    def is_unvisited(self, cell: Cell) -> bool:
        return self.get(cell[0], cell[1]) == CELL_UNVISITED

    def is_covered(self, cell: Cell) -> bool:
        return self.get(cell[0], cell[1]) == CELL_COVERED

    def mark_blocked(self, ix: int, iy: int) -> None:
        if self.in_bounds(ix, iy):
            self.cells[iy][ix] = CELL_BLOCKED

    def mark_blocked_rect_world(
        self,
        x0: float,
        y0: float,
        x1: float,
        y1: float,
    ) -> None:
        """Đánh dấu vùng hình chữ nhật thế giới [x0, x1] x [y0, y1] là bị chặn (bờ/đảo)."""
        lo_x, hi_x = min(x0, x1), max(x0, x1)
        lo_y, hi_y = min(y0, y1), max(y0, y1)
        for iy in range(self.height):
            for ix in range(self.width):
                wx, wy = self.grid_to_world(ix, iy)
                if lo_x <= wx <= hi_x and lo_y <= wy <= hi_y:
                    self.cells[iy][ix] = CELL_BLOCKED

    def mark_blocked_world_points(
        self,
        points_xy: Sequence[Sequence[float]],
        inflate_cells: int = 0,
    ) -> List[Cell]:
        """Khắc danh sách điểm bờ/vật cản (x, y) lên lưới; trả về các ô vừa bị chặn."""
        newly_blocked: List[Cell] = []
        rad = max(0, int(inflate_cells))
        for pt in points_xy:
            cell = self.world_to_grid(float(pt[0]), float(pt[1]))
            if cell is None:
                continue
            cx, cy = cell
            for dy in range(-rad, rad + 1):
                for dx in range(-rad, rad + 1):
                    nx, ny = cx + dx, cy + dy
                    if self.in_bounds(nx, ny) and self.cells[ny][nx] != CELL_BLOCKED:
                        self.cells[ny][nx] = CELL_BLOCKED
                        newly_blocked.append((nx, ny))
        return newly_blocked

    def sync_from_costmap(
        self,
        costmap_2d: Sequence[Sequence[int]],
        origin_xy: Point2D,
        resolution: float,
        lethal_threshold: int = 200,
        unlock_cleared: bool = True,
    ) -> List[Cell]:
        """
        Đồng bộ 2 chiều ô bờ/vật cản từ Nav2 OccupancyGrid/Costmap sang CoverageGrid.

        - Ô có cost >= lethal_threshold -> khóa thành `CELL_BLOCKED`.
        - Nếu `unlock_cleared=True`: ô từng bị khóa bởi costmap nhưng nay mọi ô con
          trong costmap đều `< lethal_threshold` sẽ được mở khóa về `CELL_UNVISITED`.
        """
        if resolution <= 0.0:
            raise ValueError("resolution must be positive")
        ox, oy = float(origin_xy[0]), float(origin_xy[1])
        observed_cells: Set[Cell] = set()
        lethal_cells: Set[Cell] = set()

        for row_i, row in enumerate(costmap_2d):
            wy = oy + (row_i + 0.5) * resolution
            for col_i, cost in enumerate(row):
                wx = ox + (col_i + 0.5) * resolution
                cell = self.world_to_grid(wx, wy)
                if cell is None:
                    continue
                observed_cells.add(cell)
                if int(cost) >= lethal_threshold:
                    lethal_cells.add(cell)

        newly_blocked: List[Cell] = []
        for cell in lethal_cells:
            if self.cells[cell[1]][cell[0]] != CELL_BLOCKED:
                self.cells[cell[1]][cell[0]] = CELL_BLOCKED
                self._costmap_blocked_cells.add(cell)
                newly_blocked.append(cell)

        if unlock_cleared:
            cleared_cells = (observed_cells & self._costmap_blocked_cells) - lethal_cells
            for cell in cleared_cells:
                if cell in self._skipped_cells:
                    continue
                if self.cells[cell[1]][cell[0]] == CELL_BLOCKED:
                    self.cells[cell[1]][cell[0]] = CELL_UNVISITED
                self._costmap_blocked_cells.discard(cell)

        return newly_blocked

    def mark_cell_unreachable(
        self, wx: float, wy: float, duration_sec: float = 60.0, now_sec: float = 0.0
    ) -> Optional[Cell]:
        """Khóa tạm ô chứa `(wx, wy)` trong `duration_sec` giây (không bị sync_costmap mở lại)."""
        cell = self.world_to_grid(float(wx), float(wy))
        if cell is None:
            return None
        self.cells[cell[1]][cell[0]] = CELL_BLOCKED
        self._skipped_cells[cell] = float(now_sec) + max(0.1, float(duration_sec))
        return cell

    def has_active_skipped_cells(self) -> bool:
        """Trả về True nếu vẫn còn ô tạm khóa 60s chưa hết hạn."""
        return bool(self._skipped_cells)

    def has_unvisited_behind_skipped(self, start_cell: Cell) -> bool:
        """
        Kiểm tra BFS xem nếu tạm bỏ qua các ô `_skipped_cells` (giữ nguyên bờ/costmap),
        từ `start_cell` còn đường tới ít nhất một ô `CELL_UNVISITED` khác hay không.
        """
        if not self._skipped_cells:
            return False
        if not self.in_bounds(start_cell[0], start_cell[1]):
            return False
        seen: Set[Cell] = {start_cell}
        q: deque[Cell] = deque([start_cell])
        while q:
            cx, cy = q.popleft()
            if self.cells[cy][cx] == CELL_UNVISITED:
                return True
            for dx, dy in ((-1, 0), (1, 0), (0, 1), (0, -1)):
                nx, ny = cx + dx, cy + dy
                if not self.in_bounds(nx, ny):
                    continue
                nb = (nx, ny)
                if nb in seen:
                    continue
                if self.cells[ny][nx] == CELL_BLOCKED and nb not in self._skipped_cells:
                    continue
                seen.add(nb)
                q.append(nb)
        return False

    def prune_skipped_cells(self, now_sec: float) -> int:
        """Mở khóa lại các ô bị bỏ qua đã hết hạn `60 s` về `CELL_UNVISITED`."""
        expired = [c for c, exp_t in self._skipped_cells.items() if float(now_sec) > exp_t]
        for cell in expired:
            del self._skipped_cells[cell]
            if cell not in self._costmap_blocked_cells and self.cells[cell[1]][cell[0]] == CELL_BLOCKED:
                self.cells[cell[1]][cell[0]] = CELL_UNVISITED
        return len(expired)

    def mark_covered(self, ix: int, iy: int) -> None:
        if self.in_bounds(ix, iy) and self.cells[iy][ix] != CELL_BLOCKED:
            self.cells[iy][ix] = CELL_COVERED

    def mark_covered_at_world(self, x: float, y: float, radius_m: float = 0.0) -> List[Cell]:
        """Đánh dấu ô tại (x, y) và các ô nước trong bán kính quét `radius_m` là đã phủ."""
        center = self.world_to_grid(x, y)
        if center is None:
            return []
        marked: List[Cell] = []
        if radius_m <= 0.0:
            if not self.is_blocked(center):
                self.cells[center[1]][center[0]] = CELL_COVERED
                marked.append(center)
            return marked

        rad_cells = int(math.ceil(radius_m / self.cell_size))
        r2 = radius_m * radius_m
        cx, cy = center
        for dy in range(-rad_cells, rad_cells + 1):
            for dx in range(-rad_cells, rad_cells + 1):
                nx, ny = cx + dx, cy + dy
                if not self.in_bounds(nx, ny) or self.cells[ny][nx] == CELL_BLOCKED:
                    continue
                wx, wy = self.grid_to_world(nx, ny)
                if (wx - x) ** 2 + (wy - y) ** 2 <= r2:
                    self.cells[ny][nx] = CELL_COVERED
                    marked.append((nx, ny))
        return marked

    def neighbors4(self, cell: Cell) -> List[Cell]:
        """Trả về các ô láng giềng 4 hướng hợp lệ (không bị chặn)."""
        ix, iy = cell
        result: List[Cell] = []
        for dx, dy in ((-1, 0), (1, 0), (0, 1), (0, -1)):
            nx, ny = ix + dx, iy + dy
            if self.in_bounds(nx, ny) and self.cells[ny][nx] != CELL_BLOCKED:
                result.append((nx, ny))
        return result

    def reachable_water_cells(self, start_cell: Cell) -> Set[Cell]:
        """Duyệt BFS tìm toàn bộ các ô nước liên thông có thể đi tới từ `start_cell`."""
        if not self.in_bounds(start_cell[0], start_cell[1]) or self.is_blocked(start_cell):
            return set()
        seen: Set[Cell] = {start_cell}
        q: deque[Cell] = deque([start_cell])
        while q:
            cur = q.popleft()
            for nb in self.neighbors4(cur):
                if nb not in seen:
                    seen.add(nb)
                    q.append(nb)
        return seen

    def count_states(self) -> Dict[str, int]:
        unvisited = 0
        covered = 0
        blocked = 0
        for row in self.cells:
            for val in row:
                if val == CELL_UNVISITED:
                    unvisited += 1
                elif val == CELL_COVERED:
                    covered += 1
                else:
                    blocked += 1
        return {"unvisited": unvisited, "covered": covered, "blocked": blocked}

    def coverage_ratio(self, start_cell: Optional[Cell] = None) -> float:
        """Tính tỷ lệ [0.0, 1.0] diện tích mặt nước liên thông đã được phủ."""
        if start_cell is not None:
            water = self.reachable_water_cells(start_cell)
            if not water:
                return 1.0
            done = sum(1 for c in water if self.cells[c[1]][c[0]] == CELL_COVERED)
            return done / len(water)

        counts = self.count_states()
        total_water = counts["unvisited"] + counts["covered"]
        if total_water == 0:
            return 1.0
        return counts["covered"] / total_water

    def to_ascii(self, robot_cell: Optional[Cell] = None) -> str:
        """Xuất bản đồ ASCII (`#`: bờ, `.`: chưa quét, `*`: đã quét, `R`: tàu)."""
        lines: List[str] = []
        for iy in range(self.height - 1, -1, -1):
            chars: List[str] = []
            for ix in range(self.width):
                if robot_cell is not None and (ix, iy) == robot_cell:
                    chars.append("R")
                else:
                    val = self.cells[iy][ix]
                    if val == CELL_BLOCKED:
                        chars.append("#")
                    elif val == CELL_COVERED:
                        chars.append("*")
                    else:
                        chars.append(".")
            lines.append("".join(chars))
        return "\n".join(lines)


class RapidlyCoveringGraph:
    """
    Đồ thị RCG (Rapidly Covering Graph) phẳng, xây dựng lũy tiến khi tàu khám phá mặt nước.

    - Lưu tập nút đã phát hiện (`nodes`) và cạnh 4-liên thông an toàn (`adj`).
    - Hỗ trợ cắt tỉa giữ lại Essential Nodes (nút biên vật cản, biên vùng chưa biết,
      đầu/cuối dải cày) thỏa mãn bất đẳng thức đồ thị phẳng Euler |E| <= 3|N| - 6.
    """

    def __init__(self) -> None:
        self.nodes: Set[Cell] = set()
        self.adj: Dict[Cell, Set[Cell]] = {}
        self.essential_nodes: Set[Cell] = set()

    def remove_blocked_cells(self, blocked_cells: Iterable[Cell]) -> None:
        """Loại bỏ các nút/cạnh khi cảm biến mới phát hiện ô đó là bờ/vật cản."""
        for cell in blocked_cells:
            if cell in self.nodes:
                self.nodes.remove(cell)
                for nb in list(self.adj.get(cell, ())):
                    self.adj[nb].discard(cell)
                self.adj.pop(cell, None)
                self.essential_nodes.discard(cell)

    def expand_from(
        self,
        center_cell: Cell,
        grid: CoverageGrid,
        radius_cells: int,
    ) -> int:
        """
        Mở rộng đồ thị RCG theo BFS giới hạn trong tầm cảm biến `radius_cells`.

        Chỉ khám phá các ô thông suốt với `center_cell` (không xuyên tường chắn).
        Trả về số lượng nút mới được bổ sung vào RCG.
        """
        if grid.is_blocked(center_cell):
            return 0

        rad = max(1, int(radius_cells))
        r2 = rad * rad
        cx, cy = center_cell
        visited_bfs: Set[Cell] = {center_cell}
        q: deque[Cell] = deque([center_cell])
        added = 0

        while q:
            cur = q.popleft()
            if cur not in self.nodes:
                self.nodes.add(cur)
                self.adj[cur] = set()
                added += 1

            for nb in grid.neighbors4(cur):
                dx = nb[0] - cx
                dy = nb[1] - cy
                if dx * dx + dy * dy <= r2:
                    if nb not in self.nodes:
                        self.nodes.add(nb)
                        self.adj[nb] = set()
                        added += 1
                    self.adj[cur].add(nb)
                    self.adj[nb].add(cur)
                    if nb not in visited_bfs:
                        visited_bfs.add(nb)
                        q.append(nb)
                elif nb in self.nodes:
                    self.adj[cur].add(nb)
                    self.adj[nb].add(cur)

        return added

    def edge_count(self) -> int:
        return sum(len(nbs) for nbs in self.adj.values()) // 2

    def is_planar_euler_bound_satisfied(self) -> bool:
        """Kiểm tra điều kiện đồ thị phẳng Euler: |E| <= 3|N| - 6 (với |N| >= 3)."""
        n = len(self.nodes)
        if n < 3:
            return True
        return self.edge_count() <= 3 * n - 6

    def prune_essential_nodes(self, grid: CoverageGrid) -> Set[Cell]:
        """
        Cắt tỉa nút nội thất thừa, giữ lại Essential Nodes:
        - Nút nằm sát ô bị chặn hoặc sát biên bản đồ.
        - Nút biên vùng chưa khám phá (Frontier: có láng giềng tự do chưa nằm trong RCG).
        - Nút rút lui (Retreat boundary: ô UNVISITED kề ô COVERED).
        """
        essentials: Set[Cell] = set()
        for cell in self.nodes:
            ix, iy = cell
            is_essential = False
            for dx, dy in ((-1, 0), (1, 0), (0, 1), (0, -1)):
                nx, ny = ix + dx, iy + dy
                if not grid.in_bounds(nx, ny) or grid.cells[ny][nx] == CELL_BLOCKED:
                    is_essential = True
                    break
                nb = (nx, ny)
                if nb not in self.nodes:
                    is_essential = True
                    break
                if grid.is_unvisited(cell) and grid.is_covered(nb):
                    is_essential = True
                    break
            if is_essential:
                essentials.add(cell)

        self.essential_nodes = essentials
        return essentials

    def retreat_nodes(self, grid: CoverageGrid) -> List[Cell]:
        """
        Liệt kê các Retreat Nodes: ô UNVISITED trong RCG nằm kề ngay cạnh quỹ đạo đã phủ.
        Nếu ranh giới bị vật cản mới cắt đứt, dự phòng lấy mọi ô UNVISITED còn trong RCG.
        """
        boundary: List[Cell] = []
        fallback: List[Cell] = []
        for cell in self.nodes:
            if not grid.is_unvisited(cell):
                continue
            fallback.append(cell)
            if any(grid.is_covered(nb) for nb in self.adj.get(cell, ())):
                boundary.append(cell)
        return boundary if boundary else fallback


def astar_grid_path(
    start: Cell,
    goal: Cell,
    grid: CoverageGrid,
    allow_diagonal: bool = False,
) -> Optional[List[Cell]]:
    """
    Thuật toán A* bằng Python thuần tìm đường ngắn nhất tránh ô `CELL_BLOCKED`.
    Trả về chuỗi ô `[start, ..., goal]` hoặc `None` nếu không có đường.
    """
    if start == goal:
        return [start]
    if grid.is_blocked(start) or grid.is_blocked(goal):
        return None

    moves: List[Tuple[int, int, float]] = [
        (1, 0, 1.0),
        (-1, 0, 1.0),
        (0, 1, 1.0),
        (0, -1, 1.0),
    ]
    if allow_diagonal:
        s2 = math.sqrt(2.0)
        moves.extend([(1, 1, s2), (1, -1, s2), (-1, 1, s2), (-1, -1, s2)])

    def heuristic(a: Cell, b: Cell) -> float:
        if allow_diagonal:
            return math.hypot(a[0] - b[0], a[1] - b[1])
        return float(abs(a[0] - b[0]) + abs(a[1] - b[1]))

    g_score: Dict[Cell, float] = {start: 0.0}
    came_from: Dict[Cell, Cell] = {}
    pq: List[Tuple[float, float, Cell]] = [(heuristic(start, goal), 0.0, start)]
    closed_set: Set[Cell] = set()

    while pq:
        _, g_cur, cur = heapq.heappop(pq)
        if cur in closed_set:
            continue
        if cur == goal:
            path = [cur]
            while cur in came_from:
                cur = came_from[cur]
                path.append(cur)
            path.reverse()
            return path
        closed_set.add(cur)

        cx, cy = cur
        for dx, dy, step_cost in moves:
            nx, ny = cx + dx, cy + dy
            if not grid.in_bounds(nx, ny) or grid.cells[ny][nx] == CELL_BLOCKED:
                continue
            if dx != 0 and dy != 0:
                if grid.cells[cy][nx] == CELL_BLOCKED or grid.cells[ny][cx] == CELL_BLOCKED:
                    continue
            nb = (nx, ny)
            if nb in closed_set:
                continue
            ng = g_cur + step_cost
            if ng < g_score.get(nb, math.inf):
                g_score[nb] = ng
                came_from[nb] = cur
                heapq.heappush(pq, (ng + heuristic(nb, goal), ng, nb))

    return None


def _solve_local_tsp_nn_2opt(start_cell: Cell, hole_cells: Sequence[Cell]) -> List[Cell]:
    """
    Giải nhanh Local TSP (Nearest Neighbor + 2-Opt tham lam) cho lỗ rỗng nhỏ `hole_cells`,
    cố định xuất phát tại `start_cell` (không quay về đầu). Trả về danh sách các ô cần đi.
    """
    targets = list(hole_cells)
    if len(targets) <= 1:
        return targets

    # Bước 1: Khởi tạo bằng Nearest Neighbor từ start_cell
    remaining = list(targets)
    order: List[Cell] = []
    cur = start_cell
    while remaining:
        nxt_idx = min(
            range(len(remaining)),
            key=lambda i: math.hypot(remaining[i][0] - cur[0], remaining[i][1] - cur[1]),
        )
        cur = remaining.pop(nxt_idx)
        order.append(cur)

    # Bước 2: Cải thiện bằng 2-Opt gỡ đoạn cắt chéo trên đường mở [start_cell, *order]
    route = [start_cell, *order]
    n = len(route)

    def dist(a: Cell, b: Cell) -> float:
        return math.hypot(a[0] - b[0], a[1] - b[1])

    improved = True
    while improved:
        improved = False
        for i in range(1, n - 1):
            for j in range(i + 1, n):
                a = route[i - 1]
                b = route[i]
                c = route[j]
                if j < n - 1:
                    d = route[j + 1]
                    delta = dist(a, c) + dist(b, d) - dist(a, b) - dist(c, d)
                else:
                    delta = dist(a, c) - dist(a, b)
                if delta < -1.0e-9:
                    route[i : j + 1] = reversed(route[i : j + 1])
                    improved = True

    return route[1:]


def simplify_collinear_cells(cells: Sequence[Cell]) -> List[Cell]:
    """Rút gọn các ô thẳng hàng liên tiếp, chỉ giữ điểm đầu, điểm rẽ và điểm cuối."""
    if len(cells) <= 2:
        return list(cells)
    simplified: List[Cell] = [cells[0]]
    for idx in range(1, len(cells) - 1):
        prev_c = simplified[-1]
        cur_c = cells[idx]
        next_c = cells[idx + 1]
        dx1, dy1 = cur_c[0] - prev_c[0], cur_c[1] - prev_c[1]
        dx2, dy2 = next_c[0] - cur_c[0], next_c[1] - cur_c[1]
        if dx1 * dy2 != dy1 * dx2 or (dx1 * dx2 + dy1 * dy2) < 0:
            simplified.append(cur_c)
    if simplified[-1] != cells[-1]:
        simplified.append(cells[-1])
    return simplified


class CStarCoveragePlanner:
    """
    Bộ lập lộ trình phủ bề mặt trực tuyến C* Coverage cho tàu USV.

    Quy trình mỗi bước (`next_step()`):
      1. Cập nhật đồ thị RCG theo bán kính cảm biến quanh ô hiện tại.
      2. Kiểm tra ngăn ngừa Lỗ rỗng (`Coverage Holes Prevention`): nếu ngay kề tàu có
         cụm ô `UNVISITED` cô lập kích thước `1..max_hole_cells` trong khi phần còn lại
         của bản đồ vẫn còn nước chưa quét -> gọi Local TSP (NN + 2-Opt) vá ngay tại chỗ.
      3. Nếu không có lỗ rỗng ưu tiên -> chọn ô tiếp theo theo thứ tự Boustrophedon.
      4. Nếu gặp Ngõ cụt (4 hướng quanh tàu đều đã phủ/bị chặn) -> dùng A* thoát tới
         Retreat Node gần nhất trong RCG (`Escaping Dead-Ends`).
      5. Nếu không còn Retreat Node nào -> báo `ACTION_COMPLETE` (chuyển sang IACO Stage 1).
    """

    def __init__(
        self,
        grid: CoverageGrid,
        config: Optional[CStarConfig] = None,
    ) -> None:
        self.grid = grid
        self.config = config if config is not None else CStarConfig()
        self.rcg = RapidlyCoveringGraph()

        if self.config.sweep_axis == "y":
            # Thứ tự ưu tiên chuẩn báo cáo: Trái -> Lên -> Xuống -> Phải
            self.priority_dirs: Tuple[Tuple[int, int], ...] = (
                (-1, 0),
                (0, 1),
                (0, -1),
                (1, 0),
            )
        elif self.config.sweep_axis == "x":
            # Cày dọc chiều dài kênh X (tối thiểu số lần quay đầu trên kênh hẹp)
            self.priority_dirs = (
                (0, -1),
                (1, 0),
                (-1, 0),
                (0, 1),
            )
        else:
            raise ValueError("sweep_axis must be 'x' or 'y'")

        self.sensor_radius_cells: int = max(
            1, int(math.ceil(self.config.sensor_radius_m / self.grid.cell_size))
        )
        self.start_cell: Optional[Cell] = None
        self.current_cell: Optional[Cell] = None
        self.paused: bool = False
        self._pending_cells: deque[Cell] = deque()

    def find_nearest_free_cell(self, xy: Point2D) -> Optional[Cell]:
        """
        Tìm ô không bị chặn (`!= CELL_BLOCKED`) gần tọa độ `xy` nhất bằng BFS 4 hướng.

        Nếu `xy` nằm hơi lệch ngoài biên lưới, điểm hạt giống BFS được kẹp vào ô biên gần nhất.
        Trả về `None` chỉ khi toàn bộ lưới đều bị chặn 100%.
        """
        px, py = float(xy[0]), float(xy[1])
        seed = self.grid.world_to_grid(px, py)
        if seed is None:
            ix = math.floor((px - self.grid.origin_x) / self.grid.cell_size)
            iy = math.floor((py - self.grid.origin_y) / self.grid.cell_size)
            seed = (
                max(0, min(self.grid.width - 1, ix)),
                max(0, min(self.grid.height - 1, iy)),
            )

        if not self.grid.is_blocked(seed):
            return seed

        visited: Set[Cell] = {seed}
        queue: deque[Tuple[Cell, int]] = deque([(seed, 0)])
        found_depth: Optional[int] = None
        candidates: List[Cell] = []

        while queue:
            cur, depth = queue.popleft()
            if found_depth is not None and depth > found_depth:
                break
            if not self.grid.is_blocked(cur):
                found_depth = depth
                candidates.append(cur)
                continue

            cx, cy = cur
            for dx, dy in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                nx, ny = cx + dx, cy + dy
                if self.grid.in_bounds(nx, ny):
                    nb = (nx, ny)
                    if nb not in visited:
                        visited.add(nb)
                        queue.append((nb, depth + 1))

        if not candidates:
            return None

        return min(
            candidates,
            key=lambda c: math.hypot(
                self.grid.grid_to_world(c[0], c[1])[0] - px,
                self.grid.grid_to_world(c[0], c[1])[1] - py,
            ),
        )

    def initialize(self, start_xy: Point2D, snap_to_free: bool = False) -> Cell:
        """
        Khởi tạo điểm xuất phát của tàu trên CoverageGrid và mở rộng RCG ban đầu.

        - Mặc định `snap_to_free=False`: ném `ValueError` nếu `start_xy` nằm ngoài biên
          hoặc rơi vào ô `CELL_BLOCKED`.
        - Khi `snap_to_free=True`: nếu ô tại `start_xy` bị chặn bởi bờ Costmap, tự động
          dịch sang ô nước trống gần nhất qua `find_nearest_free_cell`.
        """
        cell = self.grid.world_to_grid(start_xy[0], start_xy[1])
        if cell is None:
            raise ValueError(f"start_xy {start_xy} lies outside CoverageGrid bounds")
        if self.grid.is_blocked(cell):
            if not snap_to_free:
                raise ValueError(f"start_xy {start_xy} falls on a blocked cell {cell}")
            snapped = self.find_nearest_free_cell(start_xy)
            if snapped is None:
                raise ValueError(
                    f"start_xy {start_xy} falls on a blocked cell {cell} and no free cell exists"
                )
            cell = snapped

        self.start_cell = cell
        self.current_cell = cell
        self.paused = False
        self._pending_cells.clear()
        self.grid.mark_covered(cell[0], cell[1])
        self.rcg.expand_from(cell, self.grid, self.sensor_radius_cells)
        return cell

    def pause(self) -> None:
        """Tạm dừng C* để nhường quyền cho IACO Stage 2 + Dừng quét 360° khi gặp rác."""
        self.paused = True
        self._pending_cells.clear()

    def resume_from(self, robot_xy: Point2D) -> Optional[Cell]:
        """
        Khôi phục C* tại vị trí hiện tại của tàu sau khi đã vớt xong và quét 360° sạch.

        Nếu ô tại `robot_xy` vừa bị đánh dấu chặn bởi đồng bộ Costmap thì tự động bắt
        về ô nước trống gần nhất (`find_nearest_free_cell`) để tàu không bị kẹt.
        """
        self.paused = False
        self._pending_cells.clear()
        cell = self.grid.world_to_grid(robot_xy[0], robot_xy[1])
        if cell is None or self.grid.is_blocked(cell):
            cell = self.find_nearest_free_cell(robot_xy)
        if cell is not None and not self.grid.is_blocked(cell):
            self.current_cell = cell
            if self.start_cell is None or self.grid.is_blocked(self.start_cell):
                self.start_cell = cell
            self.grid.mark_covered(cell[0], cell[1])
            self.rcg.expand_from(cell, self.grid, self.sensor_radius_cells)
        return self.current_cell

    def sync_costmap(
        self,
        costmap_2d: Sequence[Sequence[int]],
        origin_xy: Point2D,
        resolution: float,
        lethal_threshold: int = 200,
        protect_xy: Optional[Point2D] = None,
    ) -> List[Cell]:
        """
        Đồng bộ trực tuyến ô vật cản / bờ từ Nav2 Costmap vào `CoverageGrid` và `RCG`.

        Bảo vệ ô đang chứa thân tàu (`protect_xy`, hoặc `self.current_cell` nếu
        `protect_xy is None`) không bị khóa thành `CELL_BLOCKED`, tránh nhốt kín tàu.
        """
        protected_cell: Optional[Cell] = None
        if protect_xy is not None:
            protected_cell = self.grid.world_to_grid(float(protect_xy[0]), float(protect_xy[1]))
        elif self.current_cell is not None:
            protected_cell = self.current_cell

        prev_protected_state: Optional[int] = None
        if protected_cell is not None:
            prev_protected_state = self.grid.get(protected_cell[0], protected_cell[1])

        raw_blocked = self.grid.sync_from_costmap(
            costmap_2d,
            origin_xy=origin_xy,
            resolution=resolution,
            lethal_threshold=lethal_threshold,
        )

        newly_blocked: List[Cell] = []
        for cell in raw_blocked:
            if protected_cell is not None and cell == protected_cell:
                restore_state = (
                    prev_protected_state
                    if (prev_protected_state is not None and prev_protected_state != CELL_BLOCKED)
                    else (
                        CELL_COVERED
                        if protected_cell == self.current_cell
                        else CELL_UNVISITED
                    )
                )
                self.grid.set_cell(protected_cell[0], protected_cell[1], restore_state)
                continue
            newly_blocked.append(cell)

        if protected_cell is not None and self.grid.is_blocked(protected_cell):
            restore_state = (
                CELL_COVERED if protected_cell == self.current_cell else CELL_UNVISITED
            )
            self.grid.set_cell(protected_cell[0], protected_cell[1], restore_state)

        if newly_blocked:
            self.rcg.remove_blocked_cells(newly_blocked)
            if self._pending_cells and any(c in newly_blocked for c in self._pending_cells):
                self._pending_cells.clear()

        if self.start_cell is not None and self.grid.is_blocked(self.start_cell):
            if self.current_cell is not None and not self.grid.is_blocked(self.current_cell):
                self.start_cell = self.current_cell
            elif protected_cell is not None and not self.grid.is_blocked(protected_cell):
                self.start_cell = protected_cell
            else:
                start_xy_world = self.grid.grid_to_world(
                    self.start_cell[0], self.start_cell[1]
                )
                snapped_start = self.find_nearest_free_cell(start_xy_world)
                if snapped_start is not None:
                    self.start_cell = snapped_start

        return newly_blocked

    def update_observation(
        self,
        robot_xy: Point2D,
        blocked_points_xy: Optional[Sequence[Sequence[float]]] = None,
        inflate_blocked_cells: int = 0,
        mark_covered_radius_m: float = 0.0,
    ) -> None:
        """
        Cập nhật vị trí tàu và bờ/vật cản mới thấy (gọi được cả khi đang chạy lẫn đang pause).
        """
        if blocked_points_xy:
            newly_blocked = self.grid.mark_blocked_world_points(
                blocked_points_xy, inflate_cells=inflate_blocked_cells
            )
            if newly_blocked:
                self.rcg.remove_blocked_cells(newly_blocked)

        cell = self.grid.world_to_grid(robot_xy[0], robot_xy[1])
        if cell is not None and not self.grid.is_blocked(cell):
            self.current_cell = cell
            self.grid.mark_covered_at_world(
                robot_xy[0], robot_xy[1], radius_m=mark_covered_radius_m
            )
            self.rcg.expand_from(cell, self.grid, self.sensor_radius_cells)

    def _detect_isolated_hole_near(self, current: Cell) -> Optional[List[Cell]]:
        """
        Kiểm tra bằng Flood-Fill giới hạn xem ngay kề `current` có lỗ rỗng cô lập
        (kích thước <= max_hole_cells) hay không.
        """
        max_sz = self.config.max_hole_cells
        if max_sz <= 0:
            return None

        unvisited_nbs = [
            (current[0] + dx, current[1] + dy)
            for dx, dy in self.priority_dirs
            if self.grid.is_unvisited((current[0] + dx, current[1] + dy))
        ]
        # Chỉ có nguy cơ bỏ sót lỗ rỗng khi có từ 2 hướng chưa quét trở lên
        # (chọn hướng chính sẽ bỏ lại nhánh nhỏ cô lập kia phía sau)
        if len(unvisited_nbs) < 2:
            return None

        best_hole: Optional[List[Cell]] = None
        seen_seeds: Set[Cell] = set()
        for seed in unvisited_nbs:
            if seed in seen_seeds:
                continue
            comp: List[Cell] = []
            visited_local: Set[Cell] = {seed}
            q: deque[Cell] = deque([seed])
            exceeded = False

            while q:
                c = q.popleft()
                comp.append(c)
                if len(comp) > max_sz:
                    exceeded = True
                    break
                for nb in self.grid.neighbors4(c):
                    if nb not in visited_local and self.grid.is_unvisited(nb):
                        visited_local.add(nb)
                        q.append(nb)

            seen_seeds.update(visited_local)
            if not exceeded and 1 <= len(comp) <= max_sz:
                if best_hole is None or len(comp) < len(best_hole):
                    best_hole = comp

        return best_hole

    def _connect_cell_sequence(self, start: Cell, targets: Sequence[Cell]) -> List[Cell]:
        """Nối chuỗi ô mục tiêu thành đường đi liền mạch không xuyên vật cản bằng A*."""
        full_path: List[Cell] = [start]
        cur = start
        for tgt in targets:
            if tgt == cur:
                continue
            seg = astar_grid_path(cur, tgt, self.grid, allow_diagonal=self.config.allow_diagonal_astar)
            if seg is None:
                continue
            full_path.extend(seg[1:])
            cur = tgt
        return full_path

    def _cells_to_world_waypoints(self, cells: Sequence[Cell]) -> List[Point2D]:
        chosen = simplify_collinear_cells(cells) if self.config.simplify_waypoints else list(cells)
        return [self.grid.grid_to_world(ix, iy) for ix, iy in chosen]

    def _apply_path_traversal(self, path_cells: Sequence[Cell]) -> None:
        """Cập nhật trạng thái đã phủ & RCG dọc theo đường đi vừa được quyết định."""
        for cell in path_cells:
            if not self.grid.is_blocked(cell):
                self.grid.mark_covered(cell[0], cell[1])
                self.rcg.expand_from(cell, self.grid, self.sensor_radius_cells)
                self.current_cell = cell

    def next_step(self, auto_advance: bool = True) -> CStarStepResult:
        """
        Tính bước di chuyển tiếp theo của thuật toán C* Coverage.

        - Nếu `auto_advance=True` (tiện cho mô phỏng / lập toàn bộ quỹ đạo): tự đánh dấu
          các ô trong `path_cells` là đã phủ và di chuyển `current_cell` tới cuối đoạn.
        - Nếu `auto_advance=False` (dùng trên tàu thật chạy Nav2): trả về waypoint mục tiêu
          nhưng để `update_observation(robot_xy)` thực sự đánh dấu đã phủ khi tàu đi tới.
        """
        if self.current_cell is None:
            raise RuntimeError("CStarCoveragePlanner must be initialized via initialize() first")
        if self.paused:
            return CStarStepResult(
                action=ACTION_PAUSED,
                path_cells=[],
                waypoints_world=[],
                coverage_ratio=self.grid.coverage_ratio(self.start_cell),
            )

        cur = self.current_cell
        self.rcg.expand_from(cur, self.grid, self.sensor_radius_cells)

        # Ưu tiên 1: Phát hiện và vá Lỗ rỗng cô lập ngay tại chỗ bằng Local TSP (NN + 2-Opt)
        hole = self._detect_isolated_hole_near(cur)
        if hole is not None:
            tsp_order = _solve_local_tsp_nn_2opt(cur, hole)
            path_cells = self._connect_cell_sequence(cur, tsp_order)
            if len(path_cells) > 1:
                if auto_advance:
                    self._apply_path_traversal(path_cells)
                return CStarStepResult(
                    action=ACTION_HOLE_TSP,
                    path_cells=path_cells,
                    waypoints_world=self._cells_to_world_waypoints(path_cells),
                    coverage_ratio=self.grid.coverage_ratio(self.start_cell),
                    target_cell=path_cells[-1],
                )

        # Ưu tiên 2: Di chuyển theo luống cày Boustrophedon
        for dx, dy in self.priority_dirs:
            cand = (cur[0] + dx, cur[1] + dy)
            if self.grid.is_unvisited(cand):
                path_cells = [cur, cand]
                if auto_advance:
                    self._apply_path_traversal(path_cells)
                return CStarStepResult(
                    action=ACTION_BOUSTROPHEDON,
                    path_cells=path_cells,
                    waypoints_world=self._cells_to_world_waypoints(path_cells),
                    coverage_ratio=self.grid.coverage_ratio(self.start_cell),
                    target_cell=cand,
                )

        # Ưu tiên 3: Thoát khỏi Ngõ cụt (Escaping Dead-Ends) bằng A* tới Retreat Node gần nhất
        retreats = self.rcg.retreat_nodes(self.grid)
        best_path: Optional[List[Cell]] = None
        if retreats:
            # Sắp xếp sơ bộ theo khoảng cách Euclid rồi tìm đường A* ngắn nhất thực sự
            retreats_sorted = sorted(
                retreats,
                key=lambda c: math.hypot(c[0] - cur[0], c[1] - cur[1]),
            )
            best_len = math.inf
            for r_node in retreats_sorted:
                lower_bound = abs(r_node[0] - cur[0]) + abs(r_node[1] - cur[1])
                if lower_bound >= best_len:
                    continue
                cand_path = astar_grid_path(
                    cur, r_node, self.grid, allow_diagonal=self.config.allow_diagonal_astar
                )
                if cand_path is not None and len(cand_path) < best_len:
                    best_len = len(cand_path)
                    best_path = cand_path

        if best_path is not None and len(best_path) > 1:
            if auto_advance:
                self._apply_path_traversal(best_path)
            return CStarStepResult(
                action=ACTION_DEAD_END_RETREAT,
                path_cells=best_path,
                waypoints_world=self._cells_to_world_waypoints(best_path),
                coverage_ratio=self.grid.coverage_ratio(self.start_cell),
                target_cell=best_path[-1],
            )

        # Nếu vẫn còn ô chưa phủ nằm phía sau các ô tạm khóa 60s thì tạm chờ hết hạn khóa
        # thay vì kết thúc sớm Pha 1 C*.
        if self.grid.has_unvisited_behind_skipped(cur):
            return CStarStepResult(
                action=ACTION_PAUSED,
                path_cells=[],
                waypoints_world=[],
                coverage_ratio=self.grid.coverage_ratio(self.start_cell),
                target_cell=None,
            )

        # Không còn nút chưa phủ nào có thể tiếp cận -> Hoàn thành 100% Pha 1!
        self.rcg.prune_essential_nodes(self.grid)
        return CStarStepResult(
            action=ACTION_COMPLETE,
            path_cells=[cur],
            waypoints_world=[self.grid.grid_to_world(cur[0], cur[1])],
            coverage_ratio=self.grid.coverage_ratio(self.start_cell),
            target_cell=None,
        )

    def next_leg(self, max_leg_cells: int = 12, auto_advance: bool = True) -> CStarStepResult:
        """
        Gộp các bước Boustrophedon liên tiếp CÙNG HƯỚNG thành một chặng thẳng (leg).

        - `auto_advance=False` (khuyên dùng với Nav2): chỉ sinh waypoint mục tiêu,
          KHÔNG tô sẵn các ô phía trước thành `CELL_COVERED` trước khi tàu đi tới.
        """
        first = self.next_step(auto_advance=auto_advance)
        if first.action != ACTION_BOUSTROPHEDON or len(first.path_cells) < 2:
            return first

        path = list(first.path_cells)
        d = (path[1][0] - path[0][0], path[1][1] - path[0][1])
        limit = max(1, int(max_leg_cells))
        visited_in_leg: Set[Cell] = set(path)

        while len(path) - 1 < limit:
            cur = self.current_cell if auto_advance else path[-1]
            if cur is None:
                break
            if auto_advance and self._detect_isolated_hole_near(cur) is not None:
                break
            chosen: Optional[Tuple[int, int]] = None
            for dx, dy in self.priority_dirs:
                cand = (cur[0] + dx, cur[1] + dy)
                if cand not in visited_in_leg and self.grid.is_unvisited(cand):
                    chosen = (dx, dy)
                    break
            if chosen != d:
                break
            nxt = (cur[0] + d[0], cur[1] + d[1])
            if auto_advance:
                self._apply_path_traversal([cur, nxt])
            path.append(nxt)
            visited_in_leg.add(nxt)

        return CStarStepResult(
            action=ACTION_BOUSTROPHEDON,
            path_cells=path,
            waypoints_world=self._cells_to_world_waypoints(path),
            coverage_ratio=self.grid.coverage_ratio(self.start_cell),
            target_cell=path[-1],
        )

    def is_complete(self) -> bool:
        """Kiểm tra nhanh toàn bộ vùng nước liên thông đã phủ 100% hay chưa."""
        if self.start_cell is None:
            return False
        return self.grid.coverage_ratio(self.start_cell) >= 1.0 - 1.0e-9

    def plan_full_coverage(
        self,
        start_xy: Point2D,
        max_steps: int = 20000,
    ) -> CStarCoverageSummary:
        """Chạy trọn vẹn chu trình C* Coverage từ `start_xy` tới khi phủ kín 100%."""
        t0 = time.perf_counter()
        start_c = self.initialize(start_xy)
        traj_cells: List[Cell] = [start_c]
        dead_end_escapes = 0
        hole_tsp_triggers = 0
        steps = 0
        completed = False

        while steps < max_steps:
            res = self.next_step(auto_advance=True)
            if res.action == ACTION_COMPLETE:
                completed = True
                break
            steps += 1
            if res.action == ACTION_DEAD_END_RETREAT:
                dead_end_escapes += 1
            elif res.action == ACTION_HOLE_TSP:
                hole_tsp_triggers += 1
            if len(res.path_cells) > 1:
                traj_cells.extend(res.path_cells[1:])

        # Tính tổng chiều dài đường đi và số lần đổi hướng (turns)
        traj_world = [self.grid.grid_to_world(ix, iy) for ix, iy in traj_cells]
        total_len = 0.0
        for idx in range(len(traj_world) - 1):
            x0, y0 = traj_world[idx]
            x1, y1 = traj_world[idx + 1]
            total_len += math.hypot(x1 - x0, y1 - y0)

        num_turns = 0
        prev_dir: Optional[Tuple[int, int]] = None
        for idx in range(len(traj_cells) - 1):
            dx = traj_cells[idx + 1][0] - traj_cells[idx][0]
            dy = traj_cells[idx + 1][1] - traj_cells[idx][1]
            cur_dir = (dx, dy)
            if prev_dir is not None and cur_dir != prev_dir:
                num_turns += 1
            prev_dir = cur_dir

        essentials = self.rcg.prune_essential_nodes(self.grid)
        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        return CStarCoverageSummary(
            completed=completed,
            coverage_ratio=self.grid.coverage_ratio(self.start_cell),
            total_steps=steps,
            total_path_length_m=total_len,
            num_turns=num_turns,
            dead_end_escapes=dead_end_escapes,
            hole_tsp_triggers=hole_tsp_triggers,
            trajectory_cells=traj_cells,
            trajectory_world=traj_world,
            rcg_node_count=len(self.rcg.nodes),
            rcg_edge_count=self.rcg.edge_count(),
            essential_node_count=len(essentials),
            elapsed_ms=elapsed_ms,
        )


if __name__ == "__main__":
    # Kịch bản 1: Kênh rạch hẹp 30m x 4m (giống canal_usv.sdf) có 2 vật cản phao/cọc
    canal_grid = CoverageGrid(
        CoverageGridConfig(x_min=0.0, x_max=30.0, y_min=-2.0, y_max=2.0, cell_size_m=0.60)
    )
    canal_grid.mark_blocked_world_points([(4.5, 0.55), (9.0, -0.65)], inflate_cells=0)
    planner_canal = CStarCoveragePlanner(
        canal_grid, CStarConfig(sweep_axis="x", sensor_radius_m=3.0)
    )
    sum_canal = planner_canal.plan_full_coverage((0.5, -1.5))
    print(
        f"[C* Benchmark - Kênh 30x4m] completed={sum_canal.completed}, "
        f"coverage={sum_canal.coverage_ratio * 100:.1f}%, "
        f"length={sum_canal.total_path_length_m:.1f} m, turns={sum_canal.num_turns}, "
        f"dead_ends={sum_canal.dead_end_escapes}, holes_tsp={sum_canal.hole_tsp_triggers}, "
        f"time={sum_canal.elapsed_ms:.2f} ms"
    )

    # Kịch bản 2: Mặt hồ 15m x 16.5m (theo báo cáo) có đảo giữa + vách chữ U tạo ngõ cụt
    lake_grid = CoverageGrid(
        CoverageGridConfig(x_min=0.0, x_max=15.0, y_min=0.0, y_max=16.5, cell_size_m=0.75)
    )
    lake_grid.mark_blocked_rect_world(6.0, 6.0, 9.0, 10.5)  # Đảo đá giữa hồ
    lake_grid.mark_blocked_rect_world(2.0, 11.0, 5.5, 12.0)  # Bờ chắn ngang tạo ngõ cụt
    planner_lake = CStarCoveragePlanner(
        lake_grid, CStarConfig(sweep_axis="y", sensor_radius_m=3.5)
    )
    sum_lake = planner_lake.plan_full_coverage((0.5, 0.5))
    print(
        f"[C* Benchmark - Hồ 15x16.5m] completed={sum_lake.completed}, "
        f"coverage={sum_lake.coverage_ratio * 100:.1f}%, "
        f"length={sum_lake.total_path_length_m:.1f} m, turns={sum_lake.num_turns}, "
        f"dead_ends={sum_lake.dead_end_escapes}, holes_tsp={sum_lake.hole_tsp_triggers}, "
        f"RCG(|N|={sum_lake.rcg_node_count}, |E|={sum_lake.rcg_edge_count}, "
        f"essential={sum_lake.essential_node_count}), time={sum_lake.elapsed_ms:.2f} ms"
    )
