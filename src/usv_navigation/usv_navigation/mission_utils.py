"""
Hàm tiện ích thuần Python cho mission_manager_node (không phụ thuộc NumPy hay rclpy).

- Chuyển đổi 2 chiều GPS (lat, lon) <-> mét ENU cục bộ (x, y) quanh điểm gốc hạ thủy.
- Chuyển đổi góc yaw <-> quaternion.
- Quy đổi giá trị OccupancyGrid (0..100, -1) mà Nav2 costmap công bố về thang cost 0..254.
- Tính tư thế mục tiêu tiếp cận rác (đưa rác vào đúng miệng rổ ở mũi tàu).
- Phép biến đổi điểm 2D theo một tư thế (x, y, yaw).
"""

from __future__ import annotations

import math
from typing import Optional, Sequence, Tuple

Point2D = Tuple[float, float]

EARTH_RADIUS_M: float = 6371000.0


def latlon_to_enu(lat_deg: float, lon_deg: float, lat0_deg: float, lon0_deg: float) -> Point2D:
    """
    GPS (lat, lon) độ -> mét ENU (x = Đông, y = Bắc) quanh gốc (lat0, lon0).

    Xấp xỉ phẳng cục bộ (equirectangular), sai số < 1 cm trên đoạn kênh vài trăm mét.
    """
    lat0_rad = math.radians(float(lat0_deg))
    x = EARTH_RADIUS_M * math.radians(float(lon_deg) - float(lon0_deg)) * math.cos(lat0_rad)
    y = EARTH_RADIUS_M * math.radians(float(lat_deg) - float(lat0_deg))
    return (x, y)


def enu_to_latlon(x_m: float, y_m: float, lat0_deg: float, lon0_deg: float) -> Point2D:
    """Mét ENU (x = Đông, y = Bắc) quanh gốc (lat0, lon0) -> GPS (lat, lon) độ."""
    lat0_rad = math.radians(float(lat0_deg))
    lat = float(lat0_deg) + math.degrees(float(y_m) / EARTH_RADIUS_M)
    lon = float(lon0_deg) + math.degrees(float(x_m) / (EARTH_RADIUS_M * math.cos(lat0_rad)))
    return (lat, lon)


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """Trích góc yaw (rad) từ quaternion (x, y, z, w)."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def quaternion_from_yaw(yaw: float) -> Tuple[float, float, float, float]:
    """Quaternion (x, y, z, w) của phép quay quanh trục Z một góc yaw (rad)."""
    half = 0.5 * float(yaw)
    return (0.0, 0.0, math.sin(half), math.cos(half))


def occupancy_to_cost(value: int, unknown_cost: int = 0) -> int:
    """
    Quy đổi ô OccupancyGrid do Nav2 costmap công bố (-1, 0..100) về cost 0..254.

    Nav2 ánh xạ: 0 -> 0, 1..252 -> 1..98, 253 (INSCRIBED) -> 99, 254 (LETHAL) -> 100,
    255 (NO_INFORMATION) -> -1. Hàm này thực hiện phép ngược gần đúng.
    """
    v = int(value)
    if v < 0:
        return int(unknown_cost)
    if v == 0:
        return 0
    if v >= 100:
        return 254
    if v == 99:
        return 253
    return int(round(1.0 + (v - 1) * 251.0 / 97.0))


def approach_goal_pose(
    robot_xy: Point2D,
    target_xy: Point2D,
    offset_m: float,
) -> Tuple[float, float, float]:
    """
    Tư thế mục tiêu (x, y, yaw) cho tâm tàu để mảnh rác nằm đúng miệng rổ ở mũi tàu.

    Mũi tàu hướng thẳng từ vị trí hiện tại tới rác; tâm tàu lùi lại `offset_m` so với rác.
    """
    rx, ry = float(robot_xy[0]), float(robot_xy[1])
    tx, ty = float(target_xy[0]), float(target_xy[1])
    dx, dy = tx - rx, ty - ry
    yaw = math.atan2(dy, dx) if math.hypot(dx, dy) > 1.0e-6 else 0.0
    gx = tx - float(offset_m) * math.cos(yaw)
    gy = ty - float(offset_m) * math.sin(yaw)
    return (gx, gy, yaw)


def segment_yaw(points: Sequence[Point2D], default: Optional[float] = None) -> Optional[float]:
    """Góc hướng (rad) của đoạn cuối cùng trong chuỗi điểm, hoặc `default` nếu < 2 điểm."""
    if len(points) < 2:
        return default
    (x0, y0), (x1, y1) = points[-2], points[-1]
    if math.hypot(x1 - x0, y1 - y0) < 1.0e-9:
        return default
    return math.atan2(y1 - y0, x1 - x0)


def transform_point_2d(x: float, y: float, pose: Tuple[float, float, float]) -> Point2D:
    """Biến đổi điểm (x, y) từ khung con sang khung cha theo tư thế `pose = (tx, ty, yaw)`."""
    tx, ty, yaw = float(pose[0]), float(pose[1]), float(pose[2])
    c, s = math.cos(yaw), math.sin(yaw)
    return (tx + c * float(x) - s * float(y), ty + s * float(x) + c * float(y))
