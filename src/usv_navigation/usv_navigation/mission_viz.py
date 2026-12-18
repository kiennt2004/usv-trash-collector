"""Hàm dựng OccupancyGrid và MarkerArray hiển thị RViz2 cho `mission_manager_node`."""

from __future__ import annotations

from typing import Any, List, Sequence, Tuple

from usv_navigation.cstar_coverage import CELL_BLOCKED, CELL_COVERED, CoverageGrid
from usv_navigation.trash_registry import TRASH_PENDING, TRASH_TARGETED


def build_coverage_occupancy_grid(
    coverage_grid: CoverageGrid,
    stamp: Any,
    grid_cls: Any,
) -> Any:
    """Đóng gói `CoverageGrid` thành `nav_msgs/msg/OccupancyGrid` để xem trên RViz2."""
    grid_msg = grid_cls()
    grid_msg.header.stamp = stamp
    grid_msg.header.frame_id = "map"
    grid_msg.info.resolution = float(coverage_grid.cell_size)
    grid_msg.info.width = coverage_grid.width
    grid_msg.info.height = coverage_grid.height
    grid_msg.info.origin.position.x = float(coverage_grid.origin_x)
    grid_msg.info.origin.position.y = float(coverage_grid.origin_y)
    grid_msg.info.origin.orientation.w = 1.0

    flat: List[int] = []
    for row in coverage_grid.cells:
        for val in row:
            if val == CELL_BLOCKED:
                flat.append(100)
            elif val == CELL_COVERED:
                flat.append(0)
            else:
                flat.append(45)
    grid_msg.data = flat
    return grid_msg


def build_mission_markers(
    trash_records: Sequence[Any],
    hotspots: Sequence[Any],
    stage1_waypoints: Sequence[Tuple[float, float]],
    stamp: Any,
    marker_array_cls: Any,
    marker_cls: Any,
    color_cls: Any,
    point_cls: Any,
) -> Any:
    """Đóng gói rác thực thời (Sổ 1), điểm nóng (Sổ 2) và tuyến tuần tra Stage 1."""
    markers = marker_array_cls()
    clear_m = marker_cls()
    clear_m.action = marker_cls.DELETEALL
    markers.markers.append(clear_m)

    m_id = 1
    for rec in trash_records:
        if rec.state not in (TRASH_PENDING, TRASH_TARGETED):
            continue
        mk = marker_cls()
        mk.header.stamp = stamp
        mk.header.frame_id = "map"
        mk.ns = "active_trash"
        mk.id = m_id
        m_id += 1
        mk.type = marker_cls.SPHERE
        mk.action = marker_cls.ADD
        mk.pose.position.x = rec.x_map
        mk.pose.position.y = rec.y_map
        mk.pose.position.z = 0.12
        mk.pose.orientation.w = 1.0
        mk.scale.x = 0.22
        mk.scale.y = 0.22
        mk.scale.z = 0.22
        if rec.state == TRASH_TARGETED:
            mk.color = color_cls(r=1.0, g=0.85, b=0.1, a=0.95)
        else:
            mk.color = color_cls(r=0.15, g=0.95, b=0.30, a=0.90)
        markers.markers.append(mk)

    for hs in hotspots:
        mk = marker_cls()
        mk.header.stamp = stamp
        mk.header.frame_id = "map"
        mk.ns = "trash_hotspots"
        mk.id = m_id
        m_id += 1
        mk.type = marker_cls.CYLINDER
        mk.action = marker_cls.ADD
        height = min(1.5, 0.15 * hs.frequency_w)
        mk.pose.position.x = hs.hotspot_x
        mk.pose.position.y = hs.hotspot_y
        mk.pose.position.z = 0.5 * height
        mk.pose.orientation.w = 1.0
        mk.scale.x = 0.35
        mk.scale.y = 0.35
        mk.scale.z = height
        mk.color = color_cls(r=1.0, g=0.35, b=0.10, a=0.55)
        markers.markers.append(mk)

    if len(stage1_waypoints) >= 2:
        line = marker_cls()
        line.header.stamp = stamp
        line.header.frame_id = "map"
        line.ns = "stage1_tour"
        line.id = m_id
        line.type = marker_cls.LINE_STRIP
        line.action = marker_cls.ADD
        line.pose.orientation.w = 1.0
        line.scale.x = 0.04
        line.color = color_cls(r=1.0, g=0.55, b=0.0, a=0.85)
        for wx, wy in [*stage1_waypoints, stage1_waypoints[0]]:
            line.points.append(point_cls(x=wx, y=wy, z=0.05))
        markers.markers.append(line)

    return markers
