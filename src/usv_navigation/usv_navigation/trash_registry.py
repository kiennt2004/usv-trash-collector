"""
Kho dữ liệu Thông tin Rác 2 tầng bằng Python thuần (Sổ 1 & Sổ 2).

Không phụ thuộc NumPy hay rclpy/ROS — chỉ sử dụng thư viện chuẩn Python
(dataclasses, json, math, pathlib, typing) đồng bộ phong cách với
`iaco_solver.py` và `cstar_coverage.py`.

Gồm 2 sổ tách biệt chức năng chống "rác ma" và chống đếm lặp tần suất:
1. Sổ 1 — `ActiveTrashRegistry` (Ngắn hạn thực thời):
   - Khử trùng lặp theo `track_id` kết hợp bán kính gộp không gian `merge_radius_m`
     và làm mượt tọa độ bằng bộ lọc EMA.
   - Phân loại an toàn theo giá trị Costmap (`cost >= 253` kẹt sát bờ -> bỏ qua;
     `128 <= cost < 253` -> vùng thận trọng) và kích thước miệng rổ vớt
     (`width_m > max_collectible_width_m` -> chuyển thành vật cản quá khổ).
   - Xuất trực tiếp danh sách mục tiêu cho `IACO Stage 2` và đối soát sau bước
     `Dừng & Quét kiểm tra 360°` (`reconcile_after_360_scan`).
2. Sổ 2 — `TrashHotspotHeatmap` (Dài hạn thống kê toàn bản đồ):
   - Mỗi mảnh rác độc lập (`trash_uid` mới) chỉ cộng tần suất `W_j += 1` đúng 1 lần,
     cập nhật tâm trọng số `(hotspot_x, hotspot_y)` và lịch sử mốc thời gian `timestamps`.
   - Xuất trực tiếp `(points, weights)` cho `IACO Stage 1` và lưu/đọc bền vững `.json`.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

Point2D = Tuple[float, float]

# Trạng thái vòng đời của một mảnh rác trong Sổ 1 (ActiveTrashRegistry)
TRASH_PENDING: str = "PENDING"
TRASH_TARGETED: str = "TARGETED"
TRASH_COLLECTED: str = "COLLECTED"
TRASH_IGNORED_NEAR_BANK: str = "IGNORED_NEAR_BANK"
TRASH_OVERSIZED_OBSTACLE: str = "OVERSIZED_OBSTACLE"
TRASH_IGNORED_UNREACHABLE: str = "IGNORED_UNREACHABLE"

# Phân vùng an toàn tiếp cận theo giá trị ô Costmap (0..254)
APPROACH_OPEN_WATER: str = "OPEN_WATER"
APPROACH_CAUTION_NEAR_BANK: str = "CAUTION_NEAR_BANK"
APPROACH_LETHAL_BANK: str = "LETHAL_BANK"


def camera_flu_to_base(
    x_cam_m: float,
    y_cam_m: float,
    pan_angle_rad: float,
    cam_x_mount_m: float = 0.14,
    cam_y_mount_m: float = 0.0,
) -> Point2D:
    """
    Biến đổi tọa độ phẳng (x_m, y_m) từ khung `camera_link` sang `base_link` (chuẩn FLU).
    `pan_angle_rad > 0` khi cổ servo ST3215 quay sang TRÁI.
    """
    c_pan = math.cos(float(pan_angle_rad))
    s_pan = math.sin(float(pan_angle_rad))
    x_base = float(cam_x_mount_m) + float(x_cam_m) * c_pan - float(y_cam_m) * s_pan
    y_base = float(cam_y_mount_m) + float(x_cam_m) * s_pan + float(y_cam_m) * c_pan
    return (x_base, y_base)


def base_to_map(
    x_base_m: float,
    y_base_m: float,
    robot_pose_map: Tuple[float, float, float],
) -> Point2D:
    """Biến đổi tọa độ phẳng từ `base_link` sang `map` theo `robot_pose_map = (x, y, yaw)`."""
    rx, ry, ryaw = (
        float(robot_pose_map[0]),
        float(robot_pose_map[1]),
        float(robot_pose_map[2]),
    )
    c_yaw = math.cos(ryaw)
    s_yaw = math.sin(ryaw)
    x_map = rx + float(x_base_m) * c_yaw - float(y_base_m) * s_yaw
    y_map = ry + float(x_base_m) * s_yaw + float(y_base_m) * c_yaw
    return (x_map, y_map)


def map_to_base(
    x_map_m: float,
    y_map_m: float,
    robot_pose_map: Tuple[float, float, float],
) -> Point2D:
    """Biến đổi ngược tọa độ từ `map` về `base_link` của tàu."""
    rx, ry, ryaw = (
        float(robot_pose_map[0]),
        float(robot_pose_map[1]),
        float(robot_pose_map[2]),
    )
    dx = float(x_map_m) - rx
    dy = float(y_map_m) - ry
    c_yaw = math.cos(ryaw)
    s_yaw = math.sin(ryaw)
    x_base = dx * c_yaw + dy * s_yaw
    y_base = -dx * s_yaw + dy * c_yaw
    return (x_base, y_base)


def camera_flu_to_map(
    x_cam_m: float,
    y_cam_m: float,
    pan_angle_rad: float,
    robot_pose_map: Tuple[float, float, float],
    cam_x_mount_m: float = 0.14,
    cam_y_mount_m: float = 0.0,
) -> Point2D:
    """Biến đổi trực tiếp tọa độ vật thể từ `camera_link` (FLU) sang `map`."""
    xb, yb = camera_flu_to_base(
        x_cam_m, y_cam_m, pan_angle_rad, cam_x_mount_m=cam_x_mount_m, cam_y_mount_m=cam_y_mount_m
    )
    return base_to_map(xb, yb, robot_pose_map)


def classify_costmap_safety(
    costmap_val: int,
    caution_threshold: int = 128,
    lethal_threshold: int = 253,
) -> str:
    """Phân loại mức an toàn tiếp cận mảnh rác dựa trên giá trị ô Costmap."""
    c = int(costmap_val)
    if c >= lethal_threshold:
        return APPROACH_LETHAL_BANK
    if c >= caution_threshold:
        return APPROACH_CAUTION_NEAR_BANK
    return APPROACH_OPEN_WATER


# ============================================================================
# SỔ 2: BẢN ĐỒ NHIỆT LỊCH SỬ ĐIỂM NÓNG RÁC (TrashHotspotHeatmap -> IACO Stage 1)
# ============================================================================


@dataclass
class HotspotCell:
    """Thông tin tích lũy của một ô điểm nóng rác trên khung `map`."""

    cell_ix: int
    cell_iy: int
    hotspot_x: float
    hotspot_y: float
    frequency_w: int = 0
    first_seen_sec: float = 0.0
    last_seen_sec: float = 0.0
    timestamps: List[float] = field(default_factory=list)


class TrashHotspotHeatmap:
    """
    Sổ 2 — Bản đồ nhiệt thống kê vị trí, thời gian xuất hiện và tần suất rác W_j.

    Mỗi ô có kích thước `cell_size_m x cell_size_m` trên khung `map`.
    Chỉ gọi `record_unique_trash(...)` khi Sổ 1 xác nhận một `trash_uid` mới để
    đảm bảo 1 mảnh rác nhìn thấy trong 100 frame liên tiếp vẫn chỉ tính `W_j += 1`.
    """

    def __init__(
        self,
        cell_size_m: float = 1.0,
        origin_xy: Point2D = (0.0, 0.0),
        max_timestamps_per_cell: int = 200,
    ) -> None:
        if cell_size_m <= 0.0:
            raise ValueError("cell_size_m must be positive")
        self.cell_size_m: float = float(cell_size_m)
        self.origin_x: float = float(origin_xy[0])
        self.origin_y: float = float(origin_xy[1])
        self.max_timestamps_per_cell: int = max(1, int(max_timestamps_per_cell))
        self.cells: Dict[Tuple[int, int], HotspotCell] = {}

    def world_to_cell_key(self, x_map: float, y_map: float) -> Tuple[int, int]:
        ix = math.floor((float(x_map) - self.origin_x) / self.cell_size_m)
        iy = math.floor((float(y_map) - self.origin_y) / self.cell_size_m)
        return (ix, iy)

    def record_unique_trash(
        self,
        x_map: float,
        y_map: float,
        timestamp_sec: float,
    ) -> HotspotCell:
        """Ghi nhận thêm 1 mảnh rác độc lập mới vào ô điểm nóng tương ứng."""
        px, py = float(x_map), float(y_map)
        ts = float(timestamp_sec)
        key = self.world_to_cell_key(px, py)

        if key not in self.cells:
            entry = HotspotCell(
                cell_ix=key[0],
                cell_iy=key[1],
                hotspot_x=px,
                hotspot_y=py,
                frequency_w=1,
                first_seen_sec=ts,
                last_seen_sec=ts,
                timestamps=[ts],
            )
            self.cells[key] = entry
            return entry

        entry = self.cells[key]
        prev_w = entry.frequency_w
        new_w = prev_w + 1
        # Cập nhật tâm trọng số thực tế của các mảnh rác rơi vào ô
        entry.hotspot_x = (entry.hotspot_x * prev_w + px) / new_w
        entry.hotspot_y = (entry.hotspot_y * prev_w + py) / new_w
        entry.frequency_w = new_w
        entry.first_seen_sec = min(entry.first_seen_sec, ts)
        entry.last_seen_sec = max(entry.last_seen_sec, ts)
        entry.timestamps.append(ts)
        if len(entry.timestamps) > self.max_timestamps_per_cell:
            entry.timestamps = entry.timestamps[-self.max_timestamps_per_cell :]
        return entry

    def total_unique_trash_logged(self) -> int:
        return sum(c.frequency_w for c in self.cells.values())

    def merge_from(self, other: "TrashHotspotHeatmap") -> int:
        """
        Gộp toàn bộ các ô điểm nóng `HotspotCell` từ bản đồ nhiệt `other` vào `self`.

        - Ánh xạ từng tâm `(hs.hotspot_x, hs.hotspot_y)` qua `self.world_to_cell_key`
          (an toàn ngay cả khi `other` có `origin_xy` hoặc `cell_size_m` khác).
        - Tổ hợp tâm trọng số `(w1 * x1 + w2 * x2) / (w1 + w2)`, cộng dồn `frequency_w`,
          lấy `min(first_seen_sec)`, `max(last_seen_sec)` và trộn sắp xếp `timestamps`
          giới hạn tối đa `self.max_timestamps_per_cell`.
        - Trả về tổng tần suất `frequency_w` đã được gộp từ `other`.
        """
        snapshot = [
            HotspotCell(
                cell_ix=c.cell_ix,
                cell_iy=c.cell_iy,
                hotspot_x=float(c.hotspot_x),
                hotspot_y=float(c.hotspot_y),
                frequency_w=int(c.frequency_w),
                first_seen_sec=float(c.first_seen_sec),
                last_seen_sec=float(c.last_seen_sec),
                timestamps=[float(t) for t in c.timestamps],
            )
            for c in other.cells.values()
            if int(c.frequency_w) > 0
        ]

        merged_w = 0
        for hs in snapshot:
            w2 = hs.frequency_w
            x2 = hs.hotspot_x
            y2 = hs.hotspot_y
            key = self.world_to_cell_key(x2, y2)
            ts_other = sorted(hs.timestamps)

            if key not in self.cells:
                kept_ts = ts_other[-self.max_timestamps_per_cell :]
                self.cells[key] = HotspotCell(
                    cell_ix=key[0],
                    cell_iy=key[1],
                    hotspot_x=x2,
                    hotspot_y=y2,
                    frequency_w=w2,
                    first_seen_sec=hs.first_seen_sec,
                    last_seen_sec=hs.last_seen_sec,
                    timestamps=kept_ts,
                )
            else:
                dst = self.cells[key]
                w1 = int(dst.frequency_w)
                w_sum = w1 + w2
                dst.hotspot_x = (dst.hotspot_x * w1 + x2 * w2) / w_sum
                dst.hotspot_y = (dst.hotspot_y * w1 + y2 * w2) / w_sum
                dst.frequency_w = w_sum
                dst.first_seen_sec = min(dst.first_seen_sec, hs.first_seen_sec)
                dst.last_seen_sec = max(dst.last_seen_sec, hs.last_seen_sec)
                combined_ts = sorted([*dst.timestamps, *ts_other])
                if len(combined_ts) > self.max_timestamps_per_cell:
                    combined_ts = combined_ts[-self.max_timestamps_per_cell :]
                dst.timestamps = combined_ts

            merged_w += w2

        return merged_w

    def get_hotspots(self, min_frequency: int = 1) -> List[HotspotCell]:
        """Lấy danh sách các ô điểm nóng có tần suất `W_j >= min_frequency`."""
        min_w = max(1, int(min_frequency))
        items = [c for c in self.cells.values() if c.frequency_w >= min_w]
        items.sort(key=lambda c: (c.cell_ix, c.cell_iy))
        return items

    def export_for_stage1(
        self,
        min_frequency: int = 1,
        now_sec: Optional[float] = None,
        recency_gain: float = 0.0,
        recency_horizon_sec: float = 600.0,
    ) -> Tuple[List[Point2D], List[float]]:
        """
        Xuất `(points, weights)` khớp trực tiếp đầu vào `solve_stage1_closed_tour(...)`.

        - Mặc định (`recency_gain = 0.0`): `weight = float(frequency_w)` đúng công thức
          Heuristic `eta_ij = W_j / D_ij`.
        - Nếu bật `recency_gain > 0` và truyền `now_sec`: ưu tiên nhẹ thêm các điểm nóng
          vừa mới xuất hiện rác gần đây.
        """
        hotspots = self.get_hotspots(min_frequency=min_frequency)
        points: List[Point2D] = []
        weights: List[float] = []
        horizon = max(float(recency_horizon_sec), 1.0e-3)

        for hs in hotspots:
            points.append((hs.hotspot_x, hs.hotspot_y))
            w = float(hs.frequency_w)
            if now_sec is not None and recency_gain > 0.0:
                age = max(0.0, float(now_sec) - hs.last_seen_sec)
                freshness = max(0.0, 1.0 - min(age / horizon, 1.0))
                w *= 1.0 + float(recency_gain) * freshness
            weights.append(w)
        return (points, weights)

    def to_dict(self) -> dict:
        return {
            "cell_size_m": self.cell_size_m,
            "origin_xy": [self.origin_x, self.origin_y],
            "max_timestamps_per_cell": self.max_timestamps_per_cell,
            "hotspots": [
                {
                    "cell_ix": c.cell_ix,
                    "cell_iy": c.cell_iy,
                    "hotspot_x": c.hotspot_x,
                    "hotspot_y": c.hotspot_y,
                    "frequency_w": c.frequency_w,
                    "first_seen_sec": c.first_seen_sec,
                    "last_seen_sec": c.last_seen_sec,
                    "timestamps": list(c.timestamps),
                }
                for c in self.get_hotspots(min_frequency=1)
            ],
        }

    def save_json(self, filepath: str | Path) -> None:
        """Lưu bản đồ nhiệt rác bền vững ra đĩa (.json) để ca chạy sau nạp lại."""
        path = Path(filepath)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(
            json.dumps(self.to_dict(), indent=2, ensure_ascii=False),
            encoding="utf-8",
        )

    @classmethod
    def load_json(cls, filepath: str | Path) -> "TrashHotspotHeatmap":
        """Đọc bản đồ nhiệt rác từ file .json đã lưu."""
        data = json.loads(Path(filepath).read_text(encoding="utf-8"))
        origin = data.get("origin_xy", [0.0, 0.0])
        heatmap = cls(
            cell_size_m=float(data.get("cell_size_m", 1.0)),
            origin_xy=(float(origin[0]), float(origin[1])),
            max_timestamps_per_cell=int(data.get("max_timestamps_per_cell", 200)),
        )
        for item in data.get("hotspots", []):
            key = (int(item["cell_ix"]), int(item["cell_iy"]))
            heatmap.cells[key] = HotspotCell(
                cell_ix=key[0],
                cell_iy=key[1],
                hotspot_x=float(item["hotspot_x"]),
                hotspot_y=float(item["hotspot_y"]),
                frequency_w=int(item["frequency_w"]),
                first_seen_sec=float(item["first_seen_sec"]),
                last_seen_sec=float(item["last_seen_sec"]),
                timestamps=[float(t) for t in item.get("timestamps", [])],
            )
        return heatmap


# ============================================================================
# SỔ 1: SỔ RÁC THỰC THỜI NGẮN HẠN (ActiveTrashRegistry -> IACO Stage 2 & 360°)
# ============================================================================


@dataclass
class ActiveTrashConfig:
    """Tham số lọc trùng, phân loại kích thước/bờ và xác nhận thu gom của Sổ 1."""

    min_confidence: float = 0.45
    merge_radius_m: float = 0.30
    track_drift_radius_m: float = 0.75
    ema_alpha: float = 0.35
    # Bề rộng miệng khoang thu gom của thuyền 0.55 x 0.32 m (~18 cm)
    max_collectible_width_m: float = 0.18
    caution_cost_threshold: int = 128
    lethal_cost_threshold: int = 253
    # Vùng miệng rổ vớt trước mũi tàu trong khung base_link (FLU)
    capture_x_min_m: float = 0.05
    capture_x_max_m: float = 0.38
    capture_y_half_width_m: float = 0.14
    collected_cooldown_sec: float = 1.0
    stale_timeout_sec: float = 90.0


@dataclass
class TrashRecord:
    """Bản ghi một đối tượng rác thực thời trong Sổ 1."""

    trash_uid: int
    track_id: int
    x_map: float
    y_map: float
    width_m: float
    size_valid: bool
    confidence: float
    costmap_val: int
    first_seen_sec: float
    last_seen_sec: float
    observation_count: int = 1
    state: str = TRASH_PENDING
    logged_to_heatmap: bool = False

    def approach_zone(
        self,
        caution_threshold: int = 128,
        lethal_threshold: int = 253,
    ) -> str:
        return classify_costmap_safety(self.costmap_val, caution_threshold, lethal_threshold)


class ActiveTrashRegistry:
    """
    Sổ 1 — Quản lý danh sách rác đang nổi thực tế quanh thuyền.

    - Chống đếm trùng 1 mảnh rác ở nhiều frame bằng `track_id` + `merge_radius_m`.
    - Tự phân loại: rác vớt được (`PENDING`/`TARGETED`), rác kẹt sát bờ (`IGNORED_NEAR_BANK`),
      và rác quá khổ lớn hơn miệng vớt (`OVERSIZED_OBSTACLE`).
    - Tự động cộng tần suất `W_j += 1` vào Sổ 2 (`TrashHotspotHeatmap`) đúng 1 lần cho
      mỗi `trash_uid` mới.
    """

    def __init__(self, config: Optional[ActiveTrashConfig] = None) -> None:
        self.config = config if config is not None else ActiveTrashConfig()
        self.records: Dict[int, TrashRecord] = {}
        self._next_uid: int = 1
        # Vùng cấm không gian (x, y, radius_m, expire_sec) chống livelock khi đổi track_id
        self._unreachable_zones: List[Tuple[float, float, float, float]] = []

    def _is_in_unreachable_zone(self, x_map: float, y_map: float, now_sec: float) -> bool:
        active_zones: List[Tuple[float, float, float, float]] = []
        blocked = False
        for zx, zy, zr, exp_t in self._unreachable_zones:
            if float(now_sec) <= exp_t:
                active_zones.append((zx, zy, zr, exp_t))
                if math.hypot(x_map - zx, y_map - zy) <= zr:
                    blocked = True
        self._unreachable_zones = active_zones
        return blocked

    def _evaluate_state(
        self,
        current_state: Optional[str],
        width_m: float,
        size_valid: bool,
        costmap_val: int,
    ) -> str:
        if current_state == TRASH_COLLECTED:
            return TRASH_COLLECTED
        if current_state == TRASH_IGNORED_UNREACHABLE:
            return TRASH_IGNORED_UNREACHABLE
        if size_valid and width_m > self.config.max_collectible_width_m:
            return TRASH_OVERSIZED_OBSTACLE
        if int(costmap_val) >= self.config.lethal_cost_threshold:
            return TRASH_IGNORED_NEAR_BANK
        if current_state == TRASH_TARGETED:
            return TRASH_TARGETED
        return TRASH_PENDING

    def _find_matching_record(
        self,
        x_map: float,
        y_map: float,
        track_id: int,
        timestamp_sec: float,
    ) -> Optional[TrashRecord]:
        # 1. Ưu tiên khớp theo track_id >= 0 (cho phép rác trôi nhẹ trong track_drift_radius_m)
        if track_id >= 0:
            for rec in self.records.values():
                if rec.state == TRASH_COLLECTED:
                    continue
                if rec.track_id == track_id:
                    dist = math.hypot(rec.x_map - x_map, rec.y_map - y_map)
                    if dist <= self.config.track_drift_radius_m:
                        return rec

        # 2. Khớp theo khoảng cách không gian merge_radius_m (khi đổi/mất track_id do sóng)
        best_rec: Optional[TrashRecord] = None
        best_dist = self.config.merge_radius_m
        for rec in self.records.values():
            dist = math.hypot(rec.x_map - x_map, rec.y_map - y_map)
            if rec.state == TRASH_COLLECTED:
                # Ngăn frame trễ tái sinh mảnh rác vừa mới vớt xong tại đúng chỗ đó
                if (
                    timestamp_sec - rec.last_seen_sec <= self.config.collected_cooldown_sec
                    and dist <= self.config.merge_radius_m
                ):
                    return rec
                continue
            if dist <= best_dist:
                best_dist = dist
                best_rec = rec
        return best_rec

    def observe_trash(
        self,
        x_map: float,
        y_map: float,
        timestamp_sec: float,
        track_id: int = -1,
        confidence: float = 1.0,
        width_m: float = 0.0,
        size_valid: bool = False,
        costmap_val: int = 0,
        range_valid: bool = True,
        heatmap: Optional[TrashHotspotHeatmap] = None,
    ) -> Optional[Tuple[TrashRecord, bool]]:
        """
        Cập nhật 1 quan sát `CLASS_TRASH` (đã quy đổi sang khung `map`) vào Sổ 1.

        Trả về `(record, is_new)` hoặc `None` nếu quan sát không hợp lệ / độ tin cậy thấp.
        """
        if not range_valid or float(confidence) < self.config.min_confidence:
            return None
        px, py = float(x_map), float(y_map)
        if not (math.isfinite(px) and math.isfinite(py)):
            return None

        ts = float(timestamp_sec)
        if self._is_in_unreachable_zone(px, py, ts):
            return None
        tid = int(track_id)
        w_m = max(0.0, float(width_m))
        c_val = int(costmap_val)

        matched = self._find_matching_record(px, py, tid, ts)
        if matched is not None:
            if matched.state == TRASH_COLLECTED:
                return (matched, False)

            alpha = self.config.ema_alpha
            matched.x_map = alpha * px + (1.0 - alpha) * matched.x_map
            matched.y_map = alpha * py + (1.0 - alpha) * matched.y_map
            if tid >= 0:
                matched.track_id = tid
            if size_valid:
                matched.width_m = alpha * w_m + (1.0 - alpha) * matched.width_m
                matched.size_valid = True
            matched.confidence = max(matched.confidence, float(confidence))
            matched.costmap_val = c_val
            matched.last_seen_sec = max(matched.last_seen_sec, ts)
            matched.observation_count += 1
            matched.state = self._evaluate_state(
                matched.state, matched.width_m, matched.size_valid, matched.costmap_val
            )
            return (matched, False)

        # Tạo bản ghi mảnh rác mới hoàn toàn
        uid = self._next_uid
        self._next_uid += 1
        init_state = self._evaluate_state(None, w_m, bool(size_valid), c_val)
        new_rec = TrashRecord(
            trash_uid=uid,
            track_id=tid,
            x_map=px,
            y_map=py,
            width_m=w_m,
            size_valid=bool(size_valid),
            confidence=float(confidence),
            costmap_val=c_val,
            first_seen_sec=ts,
            last_seen_sec=ts,
            observation_count=1,
            state=init_state,
            logged_to_heatmap=False,
        )

        # Ghi nhận đúng 1 lần vào Sổ 2 (nếu không phải vật cản quá khổ)
        if heatmap is not None and init_state != TRASH_OVERSIZED_OBSTACLE:
            heatmap.record_unique_trash(px, py, ts)
            new_rec.logged_to_heatmap = True

        self.records[uid] = new_rec
        return (new_rec, True)

    def get_collectible_records(self) -> List[TrashRecord]:
        """Danh sách các mảnh rác hợp lệ đang chờ/đang được thu gom (`PENDING`, `TARGETED`)."""
        out = [
            r
            for r in self.records.values()
            if r.state in (TRASH_PENDING, TRASH_TARGETED)
        ]
        out.sort(key=lambda r: r.trash_uid)
        return out

    def get_stage2_targets(self) -> Tuple[List[int], List[Point2D]]:
        """
        Trả về `(trash_uids, targets_xy)` dùng trực tiếp cho `solve_stage2_open_path(...)`.
        """
        collectible = self.get_collectible_records()
        uids = [r.trash_uid for r in collectible]
        pts = [(r.x_map, r.y_map) for r in collectible]
        return (uids, pts)

    def get_oversized_obstacles(self) -> List[TrashRecord]:
        """Danh sách các mảnh rác quá khổ (`width_m > max_collectible_width_m`) cần né."""
        return [r for r in self.records.values() if r.state == TRASH_OVERSIZED_OBSTACLE]

    def mark_targeted(self, trash_uid: int) -> bool:
        rec = self.records.get(int(trash_uid))
        if rec is None or rec.state not in (TRASH_PENDING, TRASH_TARGETED):
            return False
        rec.state = TRASH_TARGETED
        return True

    def mark_ignored(self, trash_uid: int) -> bool:
        """
        Đánh dấu mảnh rác không tiếp cận được (Nav2 thất bại nhiều lần) -> IGNORED_UNREACHABLE.
        Trạng thái này được giữ nguyên dù camera tiếp tục nhìn thấy mảnh rác đó.
        """
        rec = self.records.get(int(trash_uid))
        if rec is None or rec.state == TRASH_COLLECTED:
            return False
        rec.state = TRASH_IGNORED_UNREACHABLE
        return True

    def mark_collected(self, trash_uid: int, timestamp_sec: Optional[float] = None) -> bool:
        rec = self.records.get(int(trash_uid))
        if rec is None:
            return False
        rec.state = TRASH_COLLECTED
        if timestamp_sec is not None:
            rec.last_seen_sec = max(rec.last_seen_sec, float(timestamp_sec))
        return True

    def mark_unreachable_around(
        self,
        xy: Point2D,
        radius_m: float = 0.60,
        duration_sec: float = 60.0,
        now_sec: float = 0.0,
    ) -> int:
        """Gắn vùng cấm không gian `60 s` quanh điểm kẹt (chống livelock kể cả khi đổi track_id)."""
        cx, cy = float(xy[0]), float(xy[1])
        r = max(0.05, float(radius_m))
        exp_t = float(now_sec) + max(0.1, float(duration_sec))
        self._unreachable_zones.append((cx, cy, r, exp_t))

        rm_uids = [
            uid
            for uid, rec in self.records.items()
            if rec.state in (TRASH_PENDING, TRASH_TARGETED)
            and math.hypot(rec.x_map - cx, rec.y_map - cy) <= r
        ]
        for uid in rm_uids:
            self.records.pop(uid, None)
        return len(rm_uids)

    def force_remove_after_scoop(
        self,
        trash_uid: int,
        xy: Optional[Point2D] = None,
        radius_m: float = 0.25,
    ) -> int:
        """Xóa cứng mục tiêu vừa vớt + mọi bản ghi trùng trong bán kính `0.25 m`."""
        removed = 0
        ref_xy = xy
        target = self.records.pop(int(trash_uid), None)
        if target is not None:
            removed += 1
            if ref_xy is None:
                ref_xy = (target.x_map, target.y_map)

        if ref_xy is not None:
            rx, ry = float(ref_xy[0]), float(ref_xy[1])
            r = max(0.0, float(radius_m))
            dup_uids = [
                uid
                for uid, rec in self.records.items()
                if rec.state in (TRASH_PENDING, TRASH_TARGETED)
                and math.hypot(rec.x_map - rx, rec.y_map - ry) <= r
            ]
            for uid in dup_uids:
                self.records.pop(uid, None)
                removed += 1
        return removed

    def check_bow_capture(
        self,
        robot_pose_map: Tuple[float, float, float],
        timestamp_sec: float,
    ) -> List[int]:
        """
        Kiểm tra các mảnh rác vừa lọt vào miệng rổ thu gom ở mũi tàu (`base_link`)
        và tự động đánh dấu `TRASH_COLLECTED`.
        """
        captured_uids: List[int] = []
        cfg = self.config
        for rec in self.get_collectible_records():
            xb, yb = map_to_base(rec.x_map, rec.y_map, robot_pose_map)
            if cfg.capture_x_min_m <= xb <= cfg.capture_x_max_m and abs(yb) <= cfg.capture_y_half_width_m:
                rec.state = TRASH_COLLECTED
                rec.last_seen_sec = max(rec.last_seen_sec, float(timestamp_sec))
                captured_uids.append(rec.trash_uid)
        return captured_uids

    def reconcile_after_360_scan(
        self,
        scan_start_sec: float,
        robot_xy: Point2D,
        scan_radius_m: float = 4.0,
    ) -> List[int]:
        """
        Đối soát Sổ 1 sau khi thuyền dừng tại chỗ và quét xong đủ 360° quanh thuyền:
        - Mảnh rác nào nằm trong tầm nhìn `scan_radius_m` nhưng KHÔNG được nhìn thấy lại
          kể từ `scan_start_sec` (tức đã vào rổ hoặc biến mất) -> đóng thành `COLLECTED`
          để tránh bám đuổi "rác ma".
        - Mảnh rác nào vẫn xuất hiện trong lúc quét (`last_seen_sec >= scan_start_sec`)
          -> giữ nguyên `PENDING` để tàu vớt tiếp ngay tại chỗ!
        Trả về danh sách `trash_uid` vừa được đóng trạng thái.
        """
        closed_uids: List[int] = []
        rx, ry = float(robot_xy[0]), float(robot_xy[1])
        r_lim = float(scan_radius_m)
        t_scan = float(scan_start_sec)

        for rec in self.get_collectible_records():
            dist = math.hypot(rec.x_map - rx, rec.y_map - ry)
            if dist <= r_lim and rec.last_seen_sec < t_scan:
                rec.state = TRASH_COLLECTED
                closed_uids.append(rec.trash_uid)
        return closed_uids

    def prune_stale(self, now_sec: float) -> List[int]:
        """Xóa các bản ghi quá hạn `stale_timeout_sec` khỏi bộ nhớ ngắn hạn."""
        removed: List[int] = []
        now = float(now_sec)
        for uid in list(self.records.keys()):
            if now - self.records[uid].last_seen_sec > self.config.stale_timeout_sec:
                removed.append(uid)
                del self.records[uid]
        return removed
