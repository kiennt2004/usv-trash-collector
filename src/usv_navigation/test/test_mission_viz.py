"""Unit tests thuần Python cho `usv_navigation.mission_viz`."""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Any, List

from usv_navigation.cstar_coverage import (
    CELL_BLOCKED,
    CELL_COVERED,
    CoverageGrid,
    CoverageGridConfig,
)
from usv_navigation.mission_viz import (
    build_coverage_occupancy_grid,
    build_mission_markers,
)
from usv_navigation.trash_registry import (
    TRASH_COLLECTED,
    TRASH_PENDING,
    TRASH_TARGETED,
)


@dataclass
class _Pos:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0


@dataclass
class _Quat:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    w: float = 0.0


@dataclass
class _Pose:
    position: _Pos = field(default_factory=_Pos)
    orientation: _Quat = field(default_factory=_Quat)


@dataclass
class _Header:
    stamp: Any = None
    frame_id: str = ""


@dataclass
class _Info:
    resolution: float = 0.0
    width: int = 0
    height: int = 0
    origin: _Pose = field(default_factory=_Pose)


@dataclass
class _OccupancyGrid:
    header: _Header = field(default_factory=_Header)
    info: _Info = field(default_factory=_Info)
    data: List[int] = field(default_factory=list)


@dataclass
class _Color:
    r: float = 0.0
    g: float = 0.0
    b: float = 0.0
    a: float = 0.0


@dataclass
class _Marker:
    DELETEALL = 3
    ADD = 0
    SPHERE = 2
    CYLINDER = 3
    LINE_STRIP = 4

    header: _Header = field(default_factory=_Header)
    ns: str = ""
    id: int = 0
    type: int = 0
    action: int = 0
    pose: _Pose = field(default_factory=_Pose)
    scale: _Pos = field(default_factory=_Pos)
    color: _Color = field(default_factory=_Color)
    points: List[_Pos] = field(default_factory=list)


@dataclass
class _MarkerArray:
    markers: List[_Marker] = field(default_factory=list)


@dataclass
class _TrashRec:
    x_map: float
    y_map: float
    state: str


@dataclass
class _Hotspot:
    hotspot_x: float
    hotspot_y: float
    frequency_w: int


def test_build_coverage_occupancy_grid_maps_states_correctly() -> None:
    grid = CoverageGrid(
        CoverageGridConfig(x_min=-1.0, x_max=2.0, y_min=0.0, y_max=2.0, cell_size_m=1.0)
    )
    grid.cells[0][0] = CELL_COVERED
    grid.cells[0][1] = CELL_BLOCKED
    msg = build_coverage_occupancy_grid(grid, stamp=123, grid_cls=_OccupancyGrid)

    assert msg.header.stamp == 123
    assert msg.header.frame_id == "map"
    assert msg.info.width == 3 and msg.info.height == 2
    assert math.isclose(msg.info.resolution, 1.0)
    assert math.isclose(msg.info.origin.position.x, -1.0)
    assert math.isclose(msg.info.origin.orientation.w, 1.0)
    assert msg.data == [0, 100, 45, 45, 45, 45]


def test_build_mission_markers_trash_hotspots_and_stage1_loop() -> None:
    trash = [
        _TrashRec(1.0, 2.0, TRASH_PENDING),
        _TrashRec(3.0, 4.0, TRASH_TARGETED),
        _TrashRec(5.0, 6.0, TRASH_COLLECTED),
    ]
    hotspots = [_Hotspot(2.5, -1.0, 20)]
    tour = [(0.0, 0.0), (5.0, 0.0), (5.0, 3.0)]

    arr = build_mission_markers(
        trash_records=trash,
        hotspots=hotspots,
        stage1_waypoints=tour,
        stamp=99,
        marker_array_cls=_MarkerArray,
        marker_cls=_Marker,
        color_cls=_Color,
        point_cls=_Pos,
    )
    # 1 DELETEALL + 2 active trash (skip COLLECTED) + 1 hotspot + 1 closed tour line
    assert len(arr.markers) == 5
    assert arr.markers[0].action == _Marker.DELETEALL
    assert arr.markers[1].ns == "active_trash" and math.isclose(arr.markers[1].color.g, 0.95)
    assert arr.markers[2].ns == "active_trash" and math.isclose(arr.markers[2].color.r, 1.0)
    assert arr.markers[3].ns == "trash_hotspots"
    assert math.isclose(arr.markers[3].scale.z, 1.5)  # kẹp trần 1.5 m khi W=20
    assert arr.markers[4].ns == "stage1_tour"
    assert len(arr.markers[4].points) == 4
    assert arr.markers[4].points[0] == arr.markers[4].points[-1]
