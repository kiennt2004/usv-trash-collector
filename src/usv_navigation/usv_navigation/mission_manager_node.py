#!/usr/bin/env python3
"""
Node Điều phối Nhiệm vụ Tự hành USV (`mission_manager_node`).

Kết nối 3 thư viện thuật toán Python thuần (`cstar_coverage`, `iaco_solver`,
`trash_registry`) với ngăn xếp ROS 2 Jazzy Nav2 (`NavigateToPose` ->
`SmacPlannerHybrid` + `MPPIController` / `guidance_node`) và hợp đồng `usv_interfaces`:

Chu trình máy trạng thái khép kín (theo Mục 6 .agents/rules/usv-ros2.md):
  1. `WAIT_NAV2`: Chờ `/odom` và Action server `navigate_to_pose` sẵn sàng
     (có hỗ trợ nạp/gộp `usv_trash_heatmap.json` và tùy chọn vào thẳng Pha 2).
  2. `PHASE1_CSTAR_COVERAGE`: Quét luống cày Boustrophedon (`cell=0.90 m`, `brush=0.75 m`,
     đồng bộ trực tiếp vật cản từ `/global_costmap/costmap` + nở biên bờ U-Net),
     kèm vá lỗ rỗng Local TSP & thoát ngõ cụt A*, ghi thống kê rác vào Sổ 2.
     Nếu thấy rác trong Sổ 1 -> tạm dừng C* (`pause()`), chuyển ngay sang thu gom!
  3. `IACO_STAGE2_COLLECT`: Sắp xếp chuỗi rác thực thời trong Sổ 1 bằng IACO Stage 2,
     khóa mục tiêu đồng bộ vòng kín qua `/usv/target_trash_pose` tới `guidance_node`,
     hủy Goal tức thời ngay khi rác lọt khoang mũi tàu, và tự tái lập Goal khi rác trôi > 0.25 m.
  4. `POST_CAPTURE_360_SCAN`: Sau khi vớt xong, dừng tàu tại chỗ (`v = 0`), điều khiển
     cổ Servo ST3215 dừng ổn định thật sự tại từng mốc góc (`pan_settle_tol_deg` + dwell)
     và nhích mũi `30°` dừng ổn định để quét kín 100% 360° quanh thuyền trước khi đối soát.
  5. `PHASE2_IACO_STAGE1_PATROL`: Khi C* phủ kín 100% vùng nước liên thông, lưu
     `usv_trash_heatmap.json` (và lưu định kỳ sau mỗi vòng tuần tra) để chạy IACO Stage 1.
  6. `EMERGENCY_STOP`: Ngắt khẩn cấp khi `person_alert == True` hoặc `STATUS_FAULT`.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import math
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

try:
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

    from action_msgs.msg import GoalStatus
    from builtin_interfaces.msg import Time as BuiltinTime
    from geometry_msgs.msg import Point, PoseStamped, Twist
    from nav2_msgs.action import NavigateToPose
    from nav_msgs.msg import OccupancyGrid, Odometry
    from std_msgs.msg import Bool, ColorRGBA, Float32, String
    from visualization_msgs.msg import Marker, MarkerArray

    RCLPY_AVAILABLE = True
except ImportError:  # pragma: no cover - hỗ trợ chạy pytest thuần trong sandbox không cần ROS 2
    rclpy = None  # type: ignore[assignment]
    ActionClient = None  # type: ignore[assignment]
    Node = object  # type: ignore[assignment,misc]
    RCLPY_AVAILABLE = False

    class DurabilityPolicy:  # type: ignore[no-redef]
        TRANSIENT_LOCAL = 1
        VOLATILE = 2

    class ReliabilityPolicy:  # type: ignore[no-redef]
        RELIABLE = 1
        BEST_EFFORT = 2

    @dataclass
    class QoSProfile:  # type: ignore[no-redef]
        depth: int = 10
        reliability: int = 1
        durability: int = 2

    class GoalStatus:  # type: ignore[no-redef]
        STATUS_UNKNOWN = 0
        STATUS_ACCEPTED = 1
        STATUS_EXECUTING = 2
        STATUS_CANCELING = 3
        STATUS_SUCCEEDED = 4
        STATUS_CANCELED = 5
        STATUS_ABORTED = 6

    @dataclass
    class BuiltinTime:  # type: ignore[no-redef]
        sec: int = 0
        nanosec: int = 0

    @dataclass
    class _HeaderStub:
        stamp: BuiltinTime = field(default_factory=BuiltinTime)
        frame_id: str = ""

    @dataclass
    class Point:  # type: ignore[no-redef]
        x: float = 0.0
        y: float = 0.0
        z: float = 0.0

    @dataclass
    class _QuaternionStub:
        x: float = 0.0
        y: float = 0.0
        z: float = 0.0
        w: float = 1.0

    @dataclass
    class _PoseStub:
        position: Point = field(default_factory=Point)
        orientation: _QuaternionStub = field(default_factory=_QuaternionStub)

    @dataclass
    class PoseStamped:  # type: ignore[no-redef]
        header: _HeaderStub = field(default_factory=_HeaderStub)
        pose: _PoseStub = field(default_factory=_PoseStub)

    @dataclass
    class _Vector3Stub:
        x: float = 0.0
        y: float = 0.0
        z: float = 0.0

    @dataclass
    class Twist:  # type: ignore[no-redef]
        linear: _Vector3Stub = field(default_factory=_Vector3Stub)
        angular: _Vector3Stub = field(default_factory=_Vector3Stub)

    class NavigateToPose:  # type: ignore[no-redef]
        @dataclass
        class Goal:
            pose: PoseStamped = field(default_factory=PoseStamped)

    @dataclass
    class _MapMetaDataStub:
        resolution: float = 0.05
        width: int = 0
        height: int = 0
        origin: _PoseStub = field(default_factory=_PoseStub)

    @dataclass
    class OccupancyGrid:  # type: ignore[no-redef]
        header: _HeaderStub = field(default_factory=_HeaderStub)
        info: _MapMetaDataStub = field(default_factory=_MapMetaDataStub)
        data: List[int] = field(default_factory=list)

    @dataclass
    class _PoseWithCovStub:
        pose: _PoseStub = field(default_factory=_PoseStub)

    @dataclass
    class Odometry:  # type: ignore[no-redef]
        header: _HeaderStub = field(default_factory=_HeaderStub)
        child_frame_id: str = ""
        pose: _PoseWithCovStub = field(default_factory=_PoseWithCovStub)

    @dataclass
    class ColorRGBA:  # type: ignore[no-redef]
        r: float = 0.0
        g: float = 0.0
        b: float = 0.0
        a: float = 1.0

    @dataclass
    class Bool:  # type: ignore[no-redef]
        data: bool = False

    @dataclass
    class Float32:  # type: ignore[no-redef]
        data: float = 0.0

    @dataclass
    class String:  # type: ignore[no-redef]
        data: str = ""

    @dataclass
    class Marker:  # type: ignore[no-redef]
        ADD = 0
        DELETEALL = 3
        SPHERE = 2
        CYLINDER = 3
        LINE_STRIP = 4
        header: _HeaderStub = field(default_factory=_HeaderStub)
        ns: str = ""
        id: int = 0
        type: int = 0
        action: int = 0
        pose: _PoseStub = field(default_factory=_PoseStub)
        scale: _Vector3Stub = field(default_factory=_Vector3Stub)
        color: ColorRGBA = field(default_factory=ColorRGBA)
        points: List[Point] = field(default_factory=list)

    @dataclass
    class MarkerArray:  # type: ignore[no-redef]
        markers: List[Marker] = field(default_factory=list)

try:
    from usv_interfaces.msg import DetectedObject, EnvironmentState, MountPoseState

    USV_INTERFACES_AVAILABLE = True
except ImportError:  # pragma: no cover - fallback hợp đồng usv_interfaces khi chạy pytest thuần
    USV_INTERFACES_AVAILABLE = False

    @dataclass
    class DetectedObject:  # type: ignore[no-redef]
        CLASS_TRASH = 0
        CLASS_OBSTACLE = 1
        CLASS_PERSON = 2
        track_id: int = -1
        class_id: int = 0
        confidence: float = 1.0
        x_m: float = 0.0
        y_m: float = 0.0
        width_plane_m: float = 0.10
        range_valid: bool = True
        size_valid: bool = True
        norm_x_error: float = 0.0

    @dataclass
    class EnvironmentState:  # type: ignore[no-redef]
        STATUS_READY = 0
        STATUS_RUNNING = 1
        STATUS_DEGRADED = 2
        STATUS_FAULT = 3
        header: Any = field(
            default_factory=lambda: type(
                "Hdr",
                (),
                {"stamp": BuiltinTime(0, 0), "frame_id": "camera_link"},
            )()
        )
        frame_id: str = "camera_link"
        system_status: int = 1
        person_alert: bool = False
        objects: List[Any] = field(default_factory=list)
        shorelines: List[Any] = field(default_factory=list)

    @dataclass
    class MountPoseState:  # type: ignore[no-redef]
        header: Any = field(default_factory=lambda: BuiltinTime(0, 0))
        roll_rad: float = 0.0
        pitch_rad: float = 0.0
        pan_angle_rad: float = 0.0
        is_pan_moving: bool = False

from usv_navigation.cstar_coverage import (
    ACTION_COMPLETE,
    CELL_BLOCKED,
    CELL_COVERED,
    CELL_UNVISITED,
    CStarConfig,
    CStarCoveragePlanner,
    CoverageGrid,
    CoverageGridConfig,
)
from usv_navigation.iaco_solver import (
    obstacle_aware_distance_matrix,
    solve_stage1_closed_tour,
    solve_stage2_open_path,
    stage1_default_params,
    stage2_default_params,
    wrap_to_pi,
)
from usv_navigation.mission_utils import (
    approach_goal_pose,
    latlon_to_enu,
    occupancy_to_cost,
    quaternion_from_yaw,
    segment_yaw,
    transform_point_2d,
    yaw_from_quaternion,
)
from usv_navigation.mission_viz import (
    build_coverage_occupancy_grid,
    build_mission_markers,
)
from usv_navigation.trash_registry import (
    HotspotCell,
    TRASH_COLLECTED,
    TRASH_PENDING,
    TRASH_TARGETED,
    ActiveTrashConfig,
    ActiveTrashRegistry,
    TrashHotspotHeatmap,
    base_to_map,
    camera_flu_to_map,
)

STATE_WAIT_NAV2 = "WAIT_NAV2"
STATE_PHASE1_CSTAR = "PHASE1_CSTAR_COVERAGE"
STATE_STAGE2_COLLECT = "IACO_STAGE2_COLLECT"
STATE_SCAN_360 = "POST_CAPTURE_360_SCAN"
STATE_PHASE2_STAGE1 = "PHASE2_IACO_STAGE1_PATROL"
STATE_EMERGENCY = "EMERGENCY_STOP"


# ============================================================================
# Lõi Logic Máy Trạng Thái Điều Phối Nhiệm Vụ (`_MissionManagerCoreMixin`)
# ============================================================================


class _MissionManagerCoreMixin:
    """Toàn bộ logic điều phối C*, IACO 2 tầng, đồng bộ Guidance và quét 360°."""

    def _init_mission_manager(self, action_client: Optional[Any] = None) -> None:
        # --- Tham số vùng nhiệm vụ (mét hoặc GPS lat/lon nếu truyền góc) ---
        self.declare_parameter("mission_x_min", 0.0)
        self.declare_parameter("mission_x_max", 18.0)   # Cũ: 14.0
        self.declare_parameter("mission_y_min", -4.5)   # Cũ: -1.65
        self.declare_parameter("mission_y_max", 4.5)    # Cũ: 1.65

        self.declare_parameter("datum_lat_deg", 0.0)
        self.declare_parameter("datum_lon_deg", 0.0)
        self.declare_parameter("corner_min_lat_deg", 0.0)
        self.declare_parameter("corner_min_lon_deg", 0.0)
        self.declare_parameter("corner_max_lat_deg", 0.0)
        self.declare_parameter("corner_max_lon_deg", 0.0)

        # --- Nhánh 1: Tham số C* Coverage & đồng bộ Costmap / nở biên bờ ---
        self.declare_parameter("coverage_cell_size_m", 0.90)
        self.declare_parameter("sweep_axis", "x")
        self.declare_parameter("sensor_radius_m", 3.2)
        self.declare_parameter("cstar_leg_cells", 10)
        self.declare_parameter("covered_brush_radius_m", 0.75)
        self.declare_parameter("costmap_lethal_threshold", 200)
        # Costmap Nav2 (ngưỡng lethal 200) đã bao gồm vùng đệm lạm phát quanh bờ; nở thêm ô ở đây
        # sẽ chặn kín kênh hẹp (vd. 3.3 m chỉ có ~4 ô 0.9 m) nên mặc định 0.
        self.declare_parameter("shore_inflate_cells", 0)

        # --- Tham số camera servo & quét 360° dừng ổn định thật sự (Nhánh 4) ---
        self.declare_parameter("camera_x_mount_m", 0.14)
        self.declare_parameter("max_pan_deg", 85.0)
        self.declare_parameter("patrol_pan_max_deg", 60.0)
        self.declare_parameter("patrol_sweep_step_deg", 30.0)
        self.declare_parameter("sweep_step_deg", 42.5)
        self.declare_parameter("patrol_sweep_dwell_sec", 0.6)
        self.declare_parameter("scan360_dwell_sec", 0.40)
        self.declare_parameter("scan360_radius_m", 4.0)
        self.declare_parameter("pan_settle_tol_deg", 4.5)
        self.declare_parameter("scan360_step_max_wait_sec", 2.5)
        self.declare_parameter("stale_env_timeout_sec", 0.45)

        # --- Tham số thu gom rác, đồng bộ Guidance (Nhánh 3) & bản đồ nhiệt (Nhánh 2) ---
        self.declare_parameter("bow_approach_offset_m", 0.18)
        self.declare_parameter("max_collectible_width_m", 0.18)
        self.declare_parameter("max_target_retries", 2)
        self.declare_parameter("target_drift_replan_m", 0.25)
        self.declare_parameter("target_replan_cooldown_sec", 0.80)
        self.declare_parameter("heatmap_cell_size_m", 1.2)
        self.declare_parameter(
            "heatmap_save_path",
            str(Path.home() / ".ros" / "usv_trash_heatmap.json"),
        )
        self.declare_parameter("load_existing_heatmap", True)
        self.declare_parameter("skip_phase1_if_heatmap_exists", False)
        self.declare_parameter("tick_rate_hz", 5.0)
        self.declare_parameter("auto_on_start", True)

        x_min, x_max, y_min, y_max = self._resolve_mission_bounds()
        cell_sz = float(self.get_parameter("coverage_cell_size_m").value)
        sweep_axis = str(self.get_parameter("sweep_axis").value)
        sensor_rad = float(self.get_parameter("sensor_radius_m").value)

        self.cstar_leg_cells = int(self.get_parameter("cstar_leg_cells").value)
        self.covered_brush_m = float(self.get_parameter("covered_brush_radius_m").value)
        self.costmap_lethal_thresh = int(
            self.get_parameter("costmap_lethal_threshold").value
        )
        self.shore_inflate_cells = max(
            0, int(self.get_parameter("shore_inflate_cells").value)
        )

        self.cam_x_mount = float(self.get_parameter("camera_x_mount_m").value)
        self.max_pan_rad = math.radians(float(self.get_parameter("max_pan_deg").value))
        self.patrol_pan_max_rad = math.radians(
            float(self.get_parameter("patrol_pan_max_deg").value)
        )
        self.patrol_sweep_step_rad = math.radians(
            float(self.get_parameter("patrol_sweep_step_deg").value)
        )
        self.sweep_step_rad = math.radians(float(self.get_parameter("sweep_step_deg").value))
        self.patrol_dwell_sec = float(self.get_parameter("patrol_sweep_dwell_sec").value)
        self.scan360_dwell_sec = float(self.get_parameter("scan360_dwell_sec").value)
        self.scan360_radius_m = float(self.get_parameter("scan360_radius_m").value)
        self.pan_settle_tol_rad = math.radians(
            max(0.1, float(self.get_parameter("pan_settle_tol_deg").value))
        )
        self.scan360_step_max_wait_sec = max(
            0.2, float(self.get_parameter("scan360_step_max_wait_sec").value)
        )
        self.stale_timeout_sec = float(self.get_parameter("stale_env_timeout_sec").value)

        self.bow_offset_m = float(self.get_parameter("bow_approach_offset_m").value)
        self.max_retries = int(self.get_parameter("max_target_retries").value)
        self.target_drift_replan_m = max(
            0.05, float(self.get_parameter("target_drift_replan_m").value)
        )
        self.target_replan_cooldown_sec = max(
            0.0, float(self.get_parameter("target_replan_cooldown_sec").value)
        )

        self.heatmap_path = Path(str(self.get_parameter("heatmap_save_path").value))
        self.load_existing_heatmap = bool(
            self.get_parameter("load_existing_heatmap").value
        )
        self.skip_phase1_if_heatmap = bool(
            self.get_parameter("skip_phase1_if_heatmap_exists").value
        )

        # --- Khởi tạo 3 kho dữ liệu lõi Python thuần ---
        self.coverage_grid = CoverageGrid(
            CoverageGridConfig(
                x_min=x_min,
                x_max=x_max,
                y_min=y_min,
                y_max=y_max,
                cell_size_m=cell_sz,
            )
        )
        self.cstar = CStarCoveragePlanner(
            self.coverage_grid,
            CStarConfig(
                sweep_axis=sweep_axis,
                sensor_radius_m=sensor_rad,
                max_hole_cells=8,
                simplify_waypoints=True,
            ),
        )
        self.trash_registry = ActiveTrashRegistry(
            ActiveTrashConfig(
                max_collectible_width_m=float(
                    self.get_parameter("max_collectible_width_m").value
                )
            )
        )
        self.heatmap = TrashHotspotHeatmap(
            cell_size_m=float(self.get_parameter("heatmap_cell_size_m").value),
            origin_xy=(x_min, y_min),
        )

        # Nhánh 2: Tự động nạp & gộp bản đồ nhiệt từ ca chạy trước nếu có
        if self.load_existing_heatmap and self.heatmap_path.is_file():
            try:
                loaded = TrashHotspotHeatmap.load_json(self.heatmap_path)
                merged_total = self._merge_loaded_heatmap(loaded)
                self.get_logger().info(
                    f"Đã nạp & gộp bản đồ nhiệt rác từ {self.heatmap_path} "
                    f"(tổng tần suất W={merged_total})."
                )
            except (OSError, ValueError, KeyError, TypeError) as exc:
                self.get_logger().warn(
                    f"Không thể nạp file heatmap tại {self.heatmap_path} (bỏ qua an toàn): {exc}"
                )

        # --- Biến trạng thái điều hành ---
        self.state: str = STATE_WAIT_NAV2
        self._nav2_ready_since_sec: Optional[float] = None
        self.phase1_completed: bool = False
        self.robot_pose: Optional[Tuple[float, float, float]] = None
        self.current_pan_rad: float = 0.0
        self.is_pan_moving: bool = False
        self._mount_history: deque[Tuple[float, float, bool]] = deque(maxlen=150)
        self._odom_history: deque[Tuple[float, float, float, float]] = deque(maxlen=150)
        self.latest_costmap: Optional[OccupancyGrid] = None

        # Theo dõi Goal Nav2 bất đồng bộ với bộ đếm thế hệ _goal_seq chống callback cũ ghi đè
        if action_client is not None:
            self._nav_client = action_client
        else:
            self._nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self._goal_seq: int = 0
        self._goal_in_flight: bool = False
        self._goal_handle: Any = None
        self._cancel_requested: bool = False
        self._cancel_pending: bool = False
        self._cancel_pending_since_sec: float = 0.0
        self._waiting_skipped_logged: bool = False
        self._last_goal_status: Optional[int] = None
        self._last_goal_sent_sec: float = 0.0
        self._active_goal_xy: Optional[Tuple[float, float]] = None
        self._goal_best_dist_m: float = math.inf
        self._goal_best_dist_sec: float = 0.0
        self._goal_started_sec: float = 0.0
        self._goal_start_robot_xy: Optional[Tuple[float, float]] = None
        self._recent_scoop_attempts: List[Tuple[float, float, float]] = []
        self._scoop_follow_through_uids: set[int] = set()
        self._active_waypoint_queue: List[Tuple[float, float, float]] = []
        self._active_trash_uid: Optional[int] = None
        self._active_target_sent_xy: Optional[Tuple[float, float]] = None
        self._retry_counts: Dict[int, int] = {}

        # Quét cổ servo tuần tra (ping-pong ±60°) & quét gom rác (±85° dừng ổn định)
        self._patrol_sweep_angles: List[float] = self._build_patrol_sweep_angles()
        self._patrol_sweep_idx: int = len(self._patrol_sweep_angles) // 2
        self._patrol_sweep_dir: int = 1
        self._sweep_angles: List[float] = self._build_sweep_angles()
        self._last_patrol_pan_switch_sec: float = 0.0

        self._scan360_start_sec: float = 0.0
        self._scan360_step_idx: int = 0
        self._scan360_step_enter_sec: float = 0.0
        self._scan360_step_cmd_sec: float = 0.0
        self._scan360_settled_since_sec: Optional[float] = None
        self._scan360_recheck_count: int = 0
        self._max_scan360_rechecks: int = 2
        self._auto_mode: bool = bool(self.get_parameter("auto_on_start").value)
        self._person_alert_active: bool = False
        self._safety_freeze_last_sec: Optional[float] = None
        self._rev_blocked_active: bool = False
        self._rev_blocked_since_sec: Optional[float] = None

        # Tuyến tuần tra vĩ mô Pha 2 (IACO Stage 1)
        self._stage1_waypoints: List[Tuple[float, float]] = []
        self._stage1_cursor: int = 0

        # --- Publishers & Subscribers ---
        self.odom_sub = self.create_subscription(Odometry, "/odom", self._odom_cb, 10)
        self.mount_sub = self.create_subscription(
            MountPoseState, "/usv/camera_mount_state", self._mount_cb, 20
        )
        self.env_sub = self.create_subscription(
            EnvironmentState, "/usv/env_state", self._env_cb, 10
        )
        costmap_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.costmap_sub = self.create_subscription(
            OccupancyGrid, "/global_costmap/costmap", self._costmap_cb, costmap_qos
        )
        self.shore_emerg_sub = self.create_subscription(
            Bool, "/usv/shore_emergency", self._shore_emerg_cb, 10
        )
        self.rev_blocked_sub = self.create_subscription(
            Bool, "/usv/reverse_blocked", self._reverse_blocked_cb, 10
        )
        auto_mode_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.auto_mode_sub = self.create_subscription(
            Bool, "/usv/auto_mode", self._auto_mode_cb, auto_mode_qos
        )
        self.person_alert_sub = self.create_subscription(
            Bool, "/usv/person_alert", self._person_alert_cb, 10
        )

        self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel_nav", 10)
        self.pan_cmd_pub = self.create_publisher(Float32, "/usv/mission_pan_cmd", 10)
        self.target_trash_pub = self.create_publisher(
            PoseStamped, "/usv/target_trash_pose", 10
        )
        self.state_pub = self.create_publisher(String, "/usv/mission_state", 10)
        self.grid_pub = self.create_publisher(
            OccupancyGrid, "/usv/coverage_grid", costmap_qos
        )
        self.marker_pub = self.create_publisher(MarkerArray, "/usv/mission_markers", 10)

        tick_hz = max(1.0, float(self.get_parameter("tick_rate_hz").value))
        self.timer = self.create_timer(1.0 / tick_hz, self._tick)
        self.viz_timer = self.create_timer(1.0, self._publish_visualizations)

        self.get_logger().info(
            f"MissionManager khởi tạo: vùng=[{x_min:.1f}..{x_max:.1f}]x"
            f"[{y_min:.1f}..{y_max:.1f}] m, ô C*={cell_sz:.2f} m "
            f"({self.coverage_grid.width}x{self.coverage_grid.height}), "
            f"brush={self.covered_brush_m:.2f} m"
        )

    def _merge_loaded_heatmap(self, loaded: TrashHotspotHeatmap) -> int:
        """Gộp dữ liệu từ `loaded` vào `self.heatmap` qua `merge_from` (kèm dự phòng tương thích)."""
        if hasattr(self.heatmap, "merge_from"):
            return int(self.heatmap.merge_from(loaded))

        for hs in loaded.cells.values():
            if hs.frequency_w <= 0:
                continue
            key = self.heatmap.world_to_cell_key(hs.hotspot_x, hs.hotspot_y)
            if key not in self.heatmap.cells:
                ts_list = sorted(float(t) for t in hs.timestamps)[
                    -self.heatmap.max_timestamps_per_cell :
                ]
                self.heatmap.cells[key] = HotspotCell(
                    cell_ix=key[0],
                    cell_iy=key[1],
                    hotspot_x=float(hs.hotspot_x),
                    hotspot_y=float(hs.hotspot_y),
                    frequency_w=int(hs.frequency_w),
                    first_seen_sec=float(hs.first_seen_sec),
                    last_seen_sec=float(hs.last_seen_sec),
                    timestamps=ts_list,
                )
            else:
                cur = self.heatmap.cells[key]
                w1, w2 = cur.frequency_w, int(hs.frequency_w)
                wt = w1 + w2
                cur.hotspot_x = (cur.hotspot_x * w1 + float(hs.hotspot_x) * w2) / wt
                cur.hotspot_y = (cur.hotspot_y * w1 + float(hs.hotspot_y) * w2) / wt
                cur.frequency_w = wt
                cur.first_seen_sec = min(cur.first_seen_sec, float(hs.first_seen_sec))
                cur.last_seen_sec = max(cur.last_seen_sec, float(hs.last_seen_sec))
                combined_ts = sorted([*cur.timestamps, *(float(t) for t in hs.timestamps)])
                cur.timestamps = combined_ts[-self.heatmap.max_timestamps_per_cell :]
        return self.heatmap.total_unique_trash_logged()

    def _save_heatmap_safely(self) -> None:
        try:
            self.heatmap.save_json(self.heatmap_path)
            self.get_logger().info(f"Đã lưu bản đồ nhiệt rác ra {self.heatmap_path}")
        except OSError as exc:
            self.get_logger().warn(f"Không lưu được file heatmap: {exc}")

    def _resolve_mission_bounds(self) -> Tuple[float, float, float, float]:
        lat0 = float(self.get_parameter("datum_lat_deg").value)
        lon0 = float(self.get_parameter("datum_lon_deg").value)
        lat_min = float(self.get_parameter("corner_min_lat_deg").value)
        lon_min = float(self.get_parameter("corner_min_lon_deg").value)
        lat_max = float(self.get_parameter("corner_max_lat_deg").value)
        lon_max = float(self.get_parameter("corner_max_lon_deg").value)

        if abs(lat0) > 1.0e-6 and abs(lat_min - lat_max) > 1.0e-7:
            x0, y0 = latlon_to_enu(lat_min, lon_min, lat0, lon0)
            x1, y1 = latlon_to_enu(lat_max, lon_max, lat0, lon0)
            return (min(x0, x1), max(x0, x1), min(y0, y1), max(y0, y1))

        return (
            float(self.get_parameter("mission_x_min").value),
            float(self.get_parameter("mission_x_max").value),
            float(self.get_parameter("mission_y_min").value),
            float(self.get_parameter("mission_y_max").value),
        )

    def _build_patrol_sweep_angles(self) -> List[float]:
        """Tạo dải góc ping-pong chạy luồng `[-60°, -30°, 0°, +30°, +60°]`."""
        lim = min(self.max_pan_rad, abs(self.patrol_pan_max_rad))
        step = max(math.radians(15.0), abs(self.patrol_sweep_step_rad))
        angles: List[float] = []
        a = -lim
        while a <= lim + 1.0e-6:
            angles.append(round(min(lim, max(-lim, a)), 5))
            a += step
        if angles and abs(angles[-1] - lim) > 1.0e-3:
            angles.append(round(lim, 5))
        return angles if angles else [0.0]

    def _build_sweep_angles(self) -> List[float]:
        """Tạo dải góc quét gom rác hết biên cổ xoay `[-85°, ..., +85°]`."""
        step = max(math.radians(20.0), self.sweep_step_rad)
        angles: List[float] = []
        a = -self.max_pan_rad
        while a <= self.max_pan_rad + 1.0e-6:
            angles.append(round(min(self.max_pan_rad, max(-self.max_pan_rad, a)), 5))
            a += step
        if angles and abs(angles[-1] - self.max_pan_rad) > 1.0e-3:
            angles.append(round(self.max_pan_rad, 5))
        if not angles:
            angles = [0.0]
        return angles

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1.0e-9

    def _publish_target_trash_lock(self, x_map: float, y_map: float) -> None:
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.pose.position.x = float(x_map)
        msg.pose.position.y = float(y_map)
        msg.pose.position.z = 0.0
        msg.pose.orientation.w = 1.0
        self.target_trash_pub.publish(msg)

    def _publish_target_trash_unlock(self) -> None:
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "none"
        msg.pose.orientation.w = 1.0
        self.target_trash_pub.publish(msg)

    def _clear_active_trash_lock(self, publish_unlock: bool = True) -> None:
        had_lock = (
            self._active_trash_uid is not None
            or self._active_target_sent_xy is not None
        )
        self._active_trash_uid = None
        self._active_target_sent_xy = None
        if publish_unlock or had_lock:
            self._publish_target_trash_unlock()

    # -------------------- Callbacks nhận dữ liệu --------------------

    def _odom_cb(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        self.robot_pose = (float(p.x), float(p.y), float(yaw))

        now_sec = self._now_sec()
        stamp_sec = (
            float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1.0e-9
            if hasattr(msg, "header") and hasattr(msg.header, "stamp")
            else 0.0
        )
        ts = stamp_sec if stamp_sec > 0.0 else now_sec
        if self._odom_history and ts < self._odom_history[-1][0]:
            self._odom_history.clear()
        self._odom_history.append((ts, float(p.x), float(p.y), float(yaw)))

        # Cập nhật ô đã đi qua trên CoverageGrid & kiểm tra rác vừa chui vào miệng rổ
        if self.state != STATE_WAIT_NAV2:
            self.cstar.update_observation(
                robot_xy=(p.x, p.y),
                mark_covered_radius_m=self.covered_brush_m,
            )
            captured = self.trash_registry.check_bow_capture(self.robot_pose, now_sec)
            for uid in captured:
                self.get_logger().info(f"Đã thu gom mảnh rác UID={uid} vào khoang mũi tàu!")

            # Nhánh 3: Hủy Goal tức thời ngay khi mảnh rác đang bám vừa lọt khoang mũi tàu
            if (
                self.state == STATE_STAGE2_COLLECT
                and self._active_trash_uid is not None
                and self._active_trash_uid in captured
            ):
                self._active_trash_uid = None
                self._active_target_sent_xy = None
                self._publish_target_trash_unlock()
                self._cancel_active_nav_goal()

    def _mount_cb(self, msg: MountPoseState) -> None:
        pan = float(msg.pan_angle_rad)
        moving = bool(msg.is_pan_moving)
        self.current_pan_rad = pan
        self.is_pan_moving = moving
        stamp_sec = (
            float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1.0e-9
            if hasattr(msg, "header") and hasattr(msg.header, "stamp")
            else self._now_sec()
        )
        ts = stamp_sec if stamp_sec > 0.0 else self._now_sec()
        if self._mount_history and ts < self._mount_history[-1][0]:
            self._mount_history.clear()
        self._mount_history.append((ts, pan, moving))

    def _lookup_mount_at_stamp(self, stamp_sec: float) -> Tuple[float, bool]:
        if stamp_sec <= 0.0 or not self._mount_history:
            return (self.current_pan_rad, self.is_pan_moving)
        if stamp_sec <= self._mount_history[0][0]:
            _, p0, m0 = self._mount_history[0]
            return (p0, m0)
        if stamp_sec >= self._mount_history[-1][0]:
            _, p1, m1 = self._mount_history[-1]
            return (p1, m1)
        for idx in range(len(self._mount_history) - 1, 0, -1):
            t0, p0, m0 = self._mount_history[idx - 1]
            t1, p1, m1 = self._mount_history[idx]
            if t0 <= stamp_sec <= t1:
                span = t1 - t0
                if span <= 1.0e-9:
                    return (p1, m0 or m1)
                ratio = (stamp_sec - t0) / span
                return (p0 + ratio * (p1 - p0), m0 or m1)
        return (self.current_pan_rad, self.is_pan_moving)

    def _lookup_odom_at_stamp(self, stamp_sec: float) -> Optional[Tuple[float, float, float]]:
        if self.robot_pose is None:
            return None
        if stamp_sec <= 0.0 or not self._odom_history:
            return self.robot_pose
        if stamp_sec <= self._odom_history[0][0]:
            _, x0, y0, yaw0 = self._odom_history[0]
            return (x0, y0, yaw0)
        if stamp_sec >= self._odom_history[-1][0]:
            _, x1, y1, yaw1 = self._odom_history[-1]
            return (x1, y1, yaw1)
        for idx in range(len(self._odom_history) - 1, 0, -1):
            t0, x0, y0, yaw0 = self._odom_history[idx - 1]
            t1, x1, y1, yaw1 = self._odom_history[idx]
            if t0 <= stamp_sec <= t1:
                span = t1 - t0
                if span <= 1.0e-9:
                    return (x1, y1, yaw1)
                ratio = (stamp_sec - t0) / span
                dyaw = wrap_to_pi(yaw1 - yaw0)
                return (
                    x0 + ratio * (x1 - x0),
                    y0 + ratio * (y1 - y0),
                    wrap_to_pi(yaw0 + ratio * dyaw),
                )
        return self.robot_pose

    def _costmap_cb(self, msg: OccupancyGrid) -> None:
        self.latest_costmap = msg
        res = float(msg.info.resolution)
        w = int(msg.info.width)
        h = int(msg.info.height)
        if res <= 0.0 or w <= 0 or h <= 0 or len(msg.data) < w * h:
            return

        ox = float(msg.info.origin.position.x)
        oy = float(msg.info.origin.position.y)
        data = msg.data
        costmap_2d: List[List[int]] = [
            [occupancy_to_cost(int(data[iy * w + ix]), unknown_cost=0) for ix in range(w)]
            for iy in range(h)
        ]
        protect_xy = (
            (self.robot_pose[0], self.robot_pose[1])
            if self.robot_pose is not None
            else None
        )
        if hasattr(self.cstar, "sync_costmap"):
            self.cstar.sync_costmap(
                costmap_2d,
                origin_xy=(ox, oy),
                resolution=res,
                lethal_threshold=self.costmap_lethal_thresh,
                protect_xy=protect_xy,
            )
        else:
            protected_cell = None
            if protect_xy is not None:
                protected_cell = self.coverage_grid.world_to_grid(
                    protect_xy[0], protect_xy[1]
                )
            elif self.cstar.current_cell is not None:
                protected_cell = self.cstar.current_cell
            prev_val = (
                self.coverage_grid.cells[protected_cell[1]][protected_cell[0]]
                if protected_cell is not None
                else None
            )
            newly_blocked = self.coverage_grid.sync_from_costmap(
                costmap_2d,
                origin_xy=(ox, oy),
                resolution=res,
                lethal_threshold=self.costmap_lethal_thresh,
            )
            if protected_cell is not None and protected_cell in newly_blocked:
                restore = (
                    prev_val
                    if prev_val is not None and prev_val != CELL_BLOCKED
                    else CELL_UNVISITED
                )
                self.coverage_grid.cells[protected_cell[1]][protected_cell[0]] = restore
                newly_blocked = [c for c in newly_blocked if c != protected_cell]
            if newly_blocked:
                self.cstar.rcg.remove_blocked_cells(newly_blocked)

    def _lookup_costmap_val(self, x_map: float, y_map: float) -> int:
        cm = self.latest_costmap
        if cm is None or cm.info.resolution <= 0.0:
            return 0
        res = float(cm.info.resolution)
        ox = float(cm.info.origin.position.x)
        oy = float(cm.info.origin.position.y)
        ix = math.floor((x_map - ox) / res)
        iy = math.floor((y_map - oy) / res)
        w = int(cm.info.width)
        h = int(cm.info.height)
        if 0 <= ix < w and 0 <= iy < h:
            raw = int(cm.data[iy * w + ix])
            return occupancy_to_cost(raw, unknown_cost=0)
        return 0

    def _point_to_map(
        self,
        x_m: float,
        y_m: float,
        frame_id: str,
        pan_angle_rad: Optional[float] = None,
        robot_pose: Optional[Tuple[float, float, float]] = None,
    ) -> Optional[Tuple[float, float]]:
        pose = self.robot_pose if robot_pose is None else robot_pose
        if pose is None:
            return None
        fid = (frame_id or "camera_link").strip().lstrip("/")
        if fid in ("map", "odom"):
            return (float(x_m), float(y_m))
        if fid == "base_link":
            return base_to_map(x_m, y_m, pose)
        pan_rad = self.current_pan_rad if pan_angle_rad is None else float(pan_angle_rad)
        return camera_flu_to_map(
            x_m,
            y_m,
            pan_rad,
            pose,
            cam_x_mount_m=self.cam_x_mount,
        )

    def _env_cb(self, msg: EnvironmentState) -> None:
        now_sec = self._now_sec()
        stamp_sec = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1.0e-9

        # Ưu tiên số 1: Kiểm tra an toàn khẩn cấp (người hoặc lỗi phần cứng camera)
        if msg.person_alert or msg.system_status == EnvironmentState.STATUS_FAULT:
            if self.state != STATE_EMERGENCY:
                self.get_logger().warn(
                    f"DỪNG KHẨN CẤP! person_alert={msg.person_alert}, status={msg.system_status}"
                )
                if self._active_trash_uid is not None or self.state == STATE_STAGE2_COLLECT:
                    self._clear_active_trash_lock(publish_unlock=True)
                self._cancel_active_nav_goal()
                self._publish_stop_twist()
                self.state = STATE_EMERGENCY
            return
        elif self.state == STATE_EMERGENCY:
            self.get_logger().info("Hết cảnh báo khẩn cấp -> khôi phục nhiệm vụ.")
            if not self.phase1_completed and self.robot_pose is not None:
                self.cstar.resume_from((self.robot_pose[0], self.robot_pose[1]))
            self.state = (
                STATE_PHASE2_STAGE1 if self.phase1_completed else STATE_PHASE1_CSTAR
            )

        # Bộ lọc chống bản tin quá hạn (> stale_timeout_sec)
        if stamp_sec > 0.0 and (now_sec - stamp_sec) > self.stale_timeout_sec:
            return
        if self.robot_pose is None:
            return

        obs_ts = stamp_sec if stamp_sec > 0.0 else now_sec
        fid = msg.frame_id
        pan_at_capture, moving_at_capture = self._lookup_mount_at_stamp(stamp_sec)
        pose_at_capture = self._lookup_odom_at_stamp(stamp_sec)

        # 1. Cập nhật đường bờ U-Net vào CoverageGrid (chỉ ghi trực tiếp khi chưa có costmap;
        #    khi /global_costmap/costmap đã hoạt động, sync_costmap sẽ đồng bộ đảo ngược được,
        #    tránh sai lệch góc quay lúc chụp đóng băng vĩnh viễn ô nước thành vật cản).
        shore_pts_map: List[Tuple[float, float]] = []
        if not moving_at_capture and self.latest_costmap is None:
            for contour in msg.shorelines:
                if not contour.mask_valid:
                    continue
                for pt in contour.boundary_points_m:
                    mp = self._point_to_map(
                        pt.x,
                        pt.y,
                        fid,
                        pan_angle_rad=pan_at_capture,
                        robot_pose=pose_at_capture,
                    )
                    if mp is not None:
                        shore_pts_map.append(mp)

        # 2. Phân luồng vật thể YOLO (Vật cản vs Rác)
        for obj in msg.objects:
            if not obj.range_valid or moving_at_capture:
                continue
            mp = self._point_to_map(
                obj.x_m,
                obj.y_m,
                fid,
                pan_angle_rad=pan_at_capture,
                robot_pose=pose_at_capture,
            )
            if mp is None:
                continue

            if obj.class_id == DetectedObject.CLASS_OBSTACLE:
                if self.latest_costmap is None:
                    shore_pts_map.append(mp)
            elif obj.class_id == DetectedObject.CLASS_TRASH:
                c_val = self._lookup_costmap_val(mp[0], mp[1])
                res = self.trash_registry.observe_trash(
                    x_map=mp[0],
                    y_map=mp[1],
                    timestamp_sec=obs_ts,
                    track_id=int(obj.track_id),
                    confidence=float(obj.confidence),
                    width_m=float(obj.width_plane_m),
                    size_valid=bool(obj.size_valid),
                    costmap_val=c_val,
                    range_valid=True,
                    heatmap=self.heatmap,
                )
                if res is not None:
                    rec, is_new = res
                    if is_new:
                        self.get_logger().info(
                            f"Phát hiện rác mới UID={rec.trash_uid} tại "
                            f"({rec.x_map:.2f}, {rec.y_map:.2f}) [{rec.state}]"
                        )

        if shore_pts_map and self.state != STATE_WAIT_NAV2:
            self.cstar.update_observation(
                robot_xy=(self.robot_pose[0], self.robot_pose[1]),
                blocked_points_xy=shore_pts_map,
                inflate_blocked_cells=self.shore_inflate_cells,
            )

    # -------------------- Giao tiếp Nav2 NavigateToPose (Thế hệ _goal_seq) --------------------

    def _query_global_costmap_occ(self, wx: float, wy: float) -> Optional[int]:
        if self.latest_costmap is None:
            return None
        info = self.latest_costmap.info
        res = float(info.resolution)
        w = int(info.width)
        h = int(info.height)
        if res <= 0.0 or w <= 0 or h <= 0 or not self.latest_costmap.data:
            return None
        ix = math.floor((wx - float(info.origin.position.x)) / res)
        iy = math.floor((wy - float(info.origin.position.y)) / res)
        if ix < 0 or ix >= w or iy < 0 or iy >= h:
            return None
        return int(self.latest_costmap.data[iy * w + ix])

    def _compute_scoop_goal_pose(
        self, robot_xy: Tuple[float, float], trash_xy: Tuple[float, float]
    ) -> Tuple[float, float, float]:
        """Đặt đích xuyên qua tâm rác +0.25 m (nếu sau tâm vướng bờ occ>=99 thì giữ tại tâm)."""
        dx = float(trash_xy[0]) - float(robot_xy[0])
        dy = float(trash_xy[1]) - float(robot_xy[1])
        dist = math.hypot(dx, dy)
        if dist > 1.0e-4:
            ux, uy = dx / dist, dy / dist
            yaw = math.atan2(uy, ux)
        else:
            yaw = self.robot_pose[2] if self.robot_pose is not None else 0.0
            ux, uy = math.cos(yaw), math.sin(yaw)

        gx = float(trash_xy[0]) + 0.25 * ux
        gy = float(trash_xy[1]) + 0.25 * uy
        occ = self._query_global_costmap_occ(gx, gy)
        if occ is not None and occ >= 99:
            return (float(trash_xy[0]), float(trash_xy[1]), yaw)
        return (gx, gy, yaw)

    def _send_nav_goal(self, gx: float, gy: float, gyaw: float) -> int:
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = PoseStamped()
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.header.frame_id = "map"
        goal_msg.pose.pose.position.x = float(gx)
        goal_msg.pose.pose.position.y = float(gy)
        goal_msg.pose.pose.position.z = 0.0
        qx, qy, qz, qw = quaternion_from_yaw(gyaw)
        goal_msg.pose.pose.orientation.x = qx
        goal_msg.pose.pose.orientation.y = qy
        goal_msg.pose.pose.orientation.z = qz
        goal_msg.pose.pose.orientation.w = qw

        self._goal_seq += 1
        seq = self._goal_seq
        self._goal_in_flight = True
        self._goal_handle = None
        self._cancel_requested = False
        self._last_goal_status = None
        self._last_goal_sent_sec = self._now_sec()
        self._active_goal_xy = (float(gx), float(gy))
        self._goal_started_sec = self._last_goal_sent_sec
        self._goal_best_dist_sec = self._last_goal_sent_sec
        self._goal_best_dist_m = (
            math.hypot(float(gx) - self.robot_pose[0], float(gy) - self.robot_pose[1])
            if self.robot_pose is not None
            else math.inf
        )
        self._goal_start_robot_xy = (
            (self.robot_pose[0], self.robot_pose[1]) if self.robot_pose is not None else None
        )
        future = self._nav_client.send_goal_async(goal_msg)
        future.add_done_callback(lambda fut, s=seq: self._on_goal_response(fut, s))
        return seq

    def _on_goal_response(self, future: Any, seq: Optional[int] = None) -> None:
        try:
            goal_handle = future.result()
        except Exception:  # noqa: BLE001
            goal_handle = None

        # Nếu Goal này đã bị hủy hoặc thay thế bởi thế hệ mới (seq != _goal_seq):
        # tuyệt đối không ghi đè trạng thái của Goal mới, đồng thời hủy ngầm trên Nav2 nếu lỡ được nhận.
        if seq is not None and seq != self._goal_seq:
            if goal_handle is not None and getattr(goal_handle, "accepted", False):
                goal_handle.cancel_goal_async()
            return

        if goal_handle is None or not goal_handle.accepted:
            self._goal_in_flight = False
            self._goal_handle = None
            self._last_goal_status = GoalStatus.STATUS_ABORTED
            return

        self._goal_handle = goal_handle
        if self._cancel_requested:
            goal_handle.cancel_goal_async()
        active_seq = self._goal_seq
        res_future = goal_handle.get_result_async()
        res_future.add_done_callback(
            lambda fut, s=active_seq: self._on_goal_result(fut, s)
        )

    def _on_goal_result(self, future: Any, seq: Optional[int] = None) -> None:
        if seq is not None and seq != self._goal_seq:
            return
        try:
            result = future.result()
            self._last_goal_status = int(result.status)
        except Exception:  # noqa: BLE001
            self._last_goal_status = GoalStatus.STATUS_ABORTED
        self._goal_in_flight = False
        self._goal_handle = None
        self._cancel_requested = False

    def _cancel_active_nav_goal(self) -> None:
        self._active_waypoint_queue.clear()
        prev_handle = self._goal_handle
        was_in_flight = self._goal_in_flight
        self._goal_seq += 1
        self._goal_in_flight = False
        self._goal_handle = None
        self._cancel_requested = False
        if was_in_flight:
            self._last_goal_status = GoalStatus.STATUS_CANCELED
        if prev_handle is not None:
            self._cancel_pending = True
            self._cancel_pending_since_sec = self._now_sec()
            cancel_fut = prev_handle.cancel_goal_async()
            if hasattr(cancel_fut, "add_done_callback"):
                cancel_fut.add_done_callback(lambda _fut: setattr(self, "_cancel_pending", False))
            else:
                self._cancel_pending = False

    def _publish_stop_twist(self) -> None:
        self.cmd_vel_pub.publish(Twist())

    def _publish_pan_cmd(self, angle_rad: float) -> None:
        clamped = max(-self.max_pan_rad, min(self.max_pan_rad, float(angle_rad)))
        self.pan_cmd_pub.publish(Float32(data=clamped))

    def _initialize_cstar_safely(self, cx: float, cy: float) -> None:
        try:
            self.cstar.initialize((cx, cy), snap_to_free=True)  # type: ignore[call-arg]
        except TypeError:
            cell = self.coverage_grid.world_to_grid(cx, cy)
            if cell is not None and self.coverage_grid.is_blocked(cell):
                if hasattr(self.cstar, "find_nearest_free_cell"):
                    free_cell = self.cstar.find_nearest_free_cell((cx, cy))
                else:
                    free_cell = self._fallback_nearest_free_cell(cx, cy)
                if free_cell is not None:
                    cx, cy = self.coverage_grid.grid_to_world(free_cell[0], free_cell[1])
            self.cstar.initialize((cx, cy))

    def _fallback_nearest_free_cell(self, x: float, y: float) -> Optional[Tuple[int, int]]:
        best_cell: Optional[Tuple[int, int]] = None
        best_d2 = float("inf")
        for iy in range(self.coverage_grid.height):
            for ix in range(self.coverage_grid.width):
                if self.coverage_grid.cells[iy][ix] != CELL_BLOCKED:
                    wx, wy = self.coverage_grid.grid_to_world(ix, iy)
                    d2 = (wx - x) ** 2 + (wy - y) ** 2
                    if d2 < best_d2:
                        best_d2 = d2
                        best_cell = (ix, iy)
        return best_cell

    # -------------------- Vòng lặp Máy Trạng Thái Chính --------------------

    def _freeze_fsm_timers(self, now_sec: float) -> None:
        if self._safety_freeze_last_sec is not None:
            dt_f = max(0.0, now_sec - self._safety_freeze_last_sec)
            self._scan360_start_sec += dt_f
            self._scan360_step_cmd_sec += dt_f
            self._scan360_step_enter_sec += dt_f
            if self._scan360_settled_since_sec is not None:
                self._scan360_settled_since_sec += dt_f
            self._last_patrol_pan_switch_sec += dt_f
            self._goal_best_dist_sec += dt_f
            self._goal_started_sec += dt_f
        self._safety_freeze_last_sec = now_sec

    def _auto_mode_cb(self, msg: Bool) -> None:
        want = bool(msg.data)
        self._auto_mode = want
        if not want:
            self._cancel_active_nav_goal()
            self._publish_stop_twist()
            if self._safety_freeze_last_sec is None:
                self._safety_freeze_last_sec = self._now_sec()
        elif not self._person_alert_active:
            self._safety_freeze_last_sec = None

    def _person_alert_cb(self, msg: Bool) -> None:
        alert = bool(msg.data)
        self._person_alert_active = alert
        if alert:
            self._cancel_active_nav_goal()
            self._publish_stop_twist()
            if self._safety_freeze_last_sec is None:
                self._safety_freeze_last_sec = self._now_sec()

    def _abort_stage2_target_as_unreachable(self, reason: str) -> None:
        if self.state != STATE_STAGE2_COLLECT:
            return
        now_sec = self._now_sec()
        ref_xy = self._active_target_sent_xy
        if ref_xy is None and self._active_trash_uid is not None:
            rec = self.trash_registry.records.get(self._active_trash_uid)
            if rec is not None:
                ref_xy = (rec.x_map, rec.y_map)
        self._cancel_active_nav_goal()
        self._clear_active_trash_lock(publish_unlock=True)
        if ref_xy is not None:
            self.trash_registry.mark_unreachable_around(
                ref_xy, radius_m=0.60, duration_sec=60.0, now_sec=now_sec
            )
            self.get_logger().warn(
                f"{reason} quanh ({ref_xy[0]:.2f}, {ref_xy[1]:.2f}) -> Khóa UNREACHABLE 60s!"
            )
        if not self.phase1_completed:
            if self.robot_pose is not None:
                self.cstar.resume_from((self.robot_pose[0], self.robot_pose[1]))
            self.state = STATE_PHASE1_CSTAR
        else:
            self.state = STATE_PHASE2_STAGE1

    def _shore_emerg_cb(self, msg: Bool) -> None:
        if bool(msg.data):
            self._abort_stage2_target_as_unreachable("Ngắt bờ khẩn /usv/shore_emergency")

    def _reverse_blocked_cb(self, msg: Bool) -> None:
        blocked = bool(msg.data)
        self._rev_blocked_active = blocked
        if not blocked:
            self._rev_blocked_since_sec = None
            return
        if self.state == STATE_STAGE2_COLLECT:
            self._abort_stage2_target_as_unreachable("Cổng lùi khóa /usv/reverse_blocked")
        elif self._rev_blocked_since_sec is None:
            self._rev_blocked_since_sec = self._now_sec()

    def _skip_stalled_cstar_or_stage1_waypoint(self, now_sec: float, reason: str) -> None:
        if self._active_goal_xy is None:
            return
        wx, wy = self._active_goal_xy
        if self.state == STATE_PHASE1_CSTAR and hasattr(self.cstar.grid, "mark_cell_unreachable"):
            self.cstar.grid.mark_cell_unreachable(wx, wy, duration_sec=60.0, now_sec=now_sec)
        self._active_waypoint_queue.clear()
        self._rev_blocked_since_sec = None
        self.get_logger().warn(
            f"{reason} ({self.state}): bỏ qua waypoint kẹt ({wx:.2f}, {wy:.2f}) trong 60s, "
            "chuyển waypoint kế tiếp."
        )
        self._cancel_active_nav_goal()

    def _check_goal_orbit_watchdog(self, now_sec: float) -> bool:
        """Hủy goal nếu tàu lượn vòng (>= 12s không giảm >= 0.25m), quá 30s, hoặc C* bị khóa lùi >= 2.5s."""
        if not self._goal_in_flight or self._active_goal_xy is None or self.robot_pose is None:
            self._rev_blocked_since_sec = None
            return False

        if self.state == STATE_PHASE1_CSTAR and self._rev_blocked_active:
            if self._rev_blocked_since_sec is None:
                self._rev_blocked_since_sec = now_sec
            elif (now_sec - self._rev_blocked_since_sec) >= 2.5:
                self._skip_stalled_cstar_or_stage1_waypoint(now_sec, "Cổng lùi khóa >= 2.5s")
                return True

        d_cur = math.hypot(
            self._active_goal_xy[0] - self.robot_pose[0],
            self._active_goal_xy[1] - self.robot_pose[1],
        )
        if d_cur <= self._goal_best_dist_m - 0.25:
            self._goal_best_dist_m = d_cur
            self._goal_best_dist_sec = now_sec
            return False

        no_progress = (now_sec - self._goal_best_dist_sec) >= 12.0
        timed_out = (now_sec - self._goal_started_sec) >= 30.0
        if not (no_progress or timed_out):
            return False

        if self.state == STATE_STAGE2_COLLECT:
            self._abort_stage2_target_as_unreachable("Chống Orbiting Stage 2")
        else:
            self._skip_stalled_cstar_or_stage1_waypoint(now_sec, "Chống Orbiting")
        return True

    def _tick(self) -> None:
        self.state_pub.publish(String(data=self.state))

        if self.state == STATE_EMERGENCY:
            self._publish_stop_twist()
            return

        now_sec = self._now_sec()
        if self._person_alert_active or not self._auto_mode:
            self._freeze_fsm_timers(now_sec)
            self._publish_stop_twist()
            return
        self._safety_freeze_last_sec = None

        if self.robot_pose is None:
            return

        self.trash_registry.prune_stale(now_sec)
        if hasattr(self.cstar.grid, "prune_skipped_cells"):
            self.cstar.grid.prune_skipped_cells(now_sec)
        if self._check_goal_orbit_watchdog(now_sec):
            return

        if self.state == STATE_WAIT_NAV2:
            if not self._nav_client.server_is_ready():
                self._nav2_ready_since_sec = None
                return
            if self._nav2_ready_since_sec is None:
                self._nav2_ready_since_sec = now_sec
                return
            if (now_sec - self._nav2_ready_since_sec) < 1.5:
                return

            self._last_patrol_pan_switch_sec = now_sec
            # Nhánh 2: Cho phép bỏ qua Pha 1 vào thẳng IACO Stage 1 nếu đã nạp được Heatmap sẵn có
            if (
                self.skip_phase1_if_heatmap
                and self.heatmap.total_unique_trash_logged() > 0
            ):
                self.get_logger().info(
                    f"Nav2 sẵn sàng & đã có Heatmap (W={self.heatmap.total_unique_trash_logged()}) "
                    "-> Bỏ qua Pha 1, vào thẳng PHA 2: IACO STAGE 1 PATROL!"
                )
                self._enter_phase2_stage1()
                return

            rx, ry, _ = self.robot_pose
            cx = min(
                max(rx, self.coverage_grid.config.x_min + 0.5 * self.coverage_grid.cell_size),
                self.coverage_grid.config.x_max - 0.5 * self.coverage_grid.cell_size,
            )
            cy = min(
                max(ry, self.coverage_grid.config.y_min + 0.5 * self.coverage_grid.cell_size),
                self.coverage_grid.config.y_max - 0.5 * self.coverage_grid.cell_size,
            )
            self._initialize_cstar_safely(cx, cy)
            self.state = STATE_PHASE1_CSTAR
            self.get_logger().info("Nav2 sẵn sàng -> Bắt đầu PHA 1: C* COVERAGE!")
            return

        if self.state == STATE_PHASE1_CSTAR:
            self._step_patrol_pan_sweep(now_sec)
            # Kiểm tra ngắt thu gom rác ngay trong Pha 1
            if self.trash_registry.get_collectible_records():
                self.get_logger().info(
                    "Phát hiện rác khi đang quét C* -> Tạm dừng C*, kích hoạt IACO Stage 2!"
                )
                self.cstar.pause()
                self._cancel_active_nav_goal()
                self._active_trash_uid = None
                self._active_target_sent_xy = None
                self.state = STATE_STAGE2_COLLECT
                return
            self._tick_phase1_cstar()
            return

        if self.state == STATE_STAGE2_COLLECT:
            self._tick_stage2_collect(now_sec)
            return

        if self.state == STATE_SCAN_360:
            self._tick_scan_360(now_sec)
            return

        if self.state == STATE_PHASE2_STAGE1:
            self._step_patrol_pan_sweep(now_sec)
            if self.trash_registry.get_collectible_records():
                self.get_logger().info(
                    "Phát hiện đa điểm rác trên tuyến tuần tra -> Kích hoạt IACO Stage 2!"
                )
                self._cancel_active_nav_goal()
                self._active_trash_uid = None
                self._active_target_sent_xy = None
                self.state = STATE_STAGE2_COLLECT
                return
            self._tick_phase2_stage1()

    def _step_patrol_pan_sweep(self, now_sec: float) -> None:
        if now_sec - self._last_patrol_pan_switch_sec >= self.patrol_dwell_sec:
            n = len(self._patrol_sweep_angles)
            if n > 1:
                nxt = self._patrol_sweep_idx + self._patrol_sweep_dir
                if nxt >= n:
                    self._patrol_sweep_dir = -1
                    nxt = n - 2
                elif nxt < 0:
                    self._patrol_sweep_dir = 1
                    nxt = 1
                self._patrol_sweep_idx = max(0, min(n - 1, nxt))
            self._publish_pan_cmd(self._patrol_sweep_angles[self._patrol_sweep_idx])
            self._last_patrol_pan_switch_sec = now_sec

    def _tick_phase1_cstar(self) -> None:
        if self._goal_in_flight:
            return

        if self._active_waypoint_queue:
            gx, gy, gyaw = self._active_waypoint_queue.pop(0)
            self._send_nav_goal(gx, gy, gyaw)
            return

        assert self.robot_pose is not None
        cur_cell = self.cstar.find_nearest_free_cell((self.robot_pose[0], self.robot_pose[1]))
        if cur_cell is not None and not self.cstar.grid.is_blocked(cur_cell):
            self.cstar.current_cell = cur_cell
        step_res = self.cstar.next_leg(
            max_leg_cells=self.cstar_leg_cells,
            auto_advance=False,
        )
        if step_res.action == ACTION_COMPLETE:
            self._waiting_skipped_logged = False
            self._enter_phase2_stage1()
            return

        wps = step_res.waypoints_world
        if len(wps) >= 2:
            pts_to_visit = wps[1:]
        elif len(wps) == 1:
            pts_to_visit = wps
        else:
            if (
                hasattr(self.cstar.grid, "has_active_skipped_cells")
                and self.cstar.grid.has_active_skipped_cells()
                and not self._waiting_skipped_logged
            ):
                self._waiting_skipped_logged = True
                self.get_logger().info(
                    "C* đang tạm chờ ô bị khóa 60s hết hạn để tiếp tục phủ vùng nước còn lại."
                )
            return
        self._waiting_skipped_logged = False

        prev_x, prev_y, prev_yaw = self.robot_pose
        for wx, wy in pts_to_visit:
            yaw = segment_yaw([(prev_x, prev_y), (wx, wy)], default=prev_yaw)
            assert yaw is not None
            self._active_waypoint_queue.append((wx, wy, yaw))
            prev_x, prev_y, prev_yaw = wx, wy, yaw

        if self._active_waypoint_queue:
            gx, gy, gyaw = self._active_waypoint_queue.pop(0)
            self._send_nav_goal(gx, gy, gyaw)

    def _tick_stage2_collect(self, now_sec: Optional[float] = None) -> None:
        t_now = self._now_sec() if now_sec is None else float(now_sec)
        assert self.robot_pose is not None

        if self._goal_in_flight:
            if self._active_trash_uid is not None:
                rec = self.trash_registry.records.get(self._active_trash_uid)
                if rec is None or rec.state == TRASH_COLLECTED or rec.state not in (
                    TRASH_PENDING,
                    TRASH_TARGETED,
                ):
                    # Mảnh rác đã được vớt hoặc không còn hợp lệ -> hủy Goal ngay và mở khóa
                    self._clear_active_trash_lock(publish_unlock=True)
                    self._cancel_active_nav_goal()
                else:
                    # Liên tục phát vị trí EMA mới nhất lên /usv/target_trash_pose cho guidance_node
                    # (giữ khóa cổ xoay tại 0.0° đã đặt khi khởi phát goal Stage 2)
                    self._publish_target_trash_lock(rec.x_map, rec.y_map)

                    # Tái lập Goal động nếu mảnh rác trôi > target_drift_replan_m (0.25 m)
                    if self._active_target_sent_xy is not None:
                        drift_m = math.hypot(
                            rec.x_map - self._active_target_sent_xy[0],
                            rec.y_map - self._active_target_sent_xy[1],
                        )
                        if (
                            drift_m > self.target_drift_replan_m
                            and (t_now - self._last_goal_sent_sec)
                            >= self.target_replan_cooldown_sec
                        ):
                            self._cancel_active_nav_goal()
                            self._active_target_sent_xy = (rec.x_map, rec.y_map)
                            gx, gy, gyaw = self._compute_scoop_goal_pose(
                                (self.robot_pose[0], self.robot_pose[1]),
                                self._active_target_sent_xy,
                            )
                            self.get_logger().info(
                                f"[IACO Stage 2] Rác UID={rec.trash_uid} trôi {drift_m:.2f} m "
                                f"-> Cập nhật Goal tới ({rec.x_map:.2f}, {rec.y_map:.2f})"
                            )
                            self._send_nav_goal(gx, gy, gyaw)
                    return
            else:
                return

        if self._cancel_pending:
            if (t_now - self._cancel_pending_since_sec) < 0.80:
                return
            self._cancel_pending = False

        # Xử lý kết quả của lần tiếp cận vừa kết thúc
        if self._active_trash_uid is not None:
            uid = self._active_trash_uid
            sent_xy = self._active_target_sent_xy
            self._clear_active_trash_lock(publish_unlock=True)
            if self._last_goal_status == GoalStatus.STATUS_SUCCEEDED:
                moved_m = (
                    math.hypot(
                        self.robot_pose[0] - self._goal_start_robot_xy[0],
                        self.robot_pose[1] - self._goal_start_robot_xy[1],
                    )
                    if self._goal_start_robot_xy is not None
                    else math.inf
                )
                dist_to_trash = (
                    math.hypot(
                        sent_xy[0] - self.robot_pose[0],
                        sent_xy[1] - self.robot_pose[1],
                    )
                    if sent_xy is not None
                    else 0.0
                )
                rec_cur = self.trash_registry.records.get(uid)
                if (
                    sent_xy is not None
                    and rec_cur is not None
                    and rec_cur.state in (TRASH_PENDING, TRASH_TARGETED)
                    and moved_m >= 0.10
                    and 0.18 <= dist_to_trash <= 0.90
                    and uid not in self._scoop_follow_through_uids
                ):
                    ux = (sent_xy[0] - self.robot_pose[0]) / max(dist_to_trash, 1.0e-4)
                    uy = (sent_xy[1] - self.robot_pose[1]) / max(dist_to_trash, 1.0e-4)
                    ft_x = sent_xy[0] + 0.55 * ux
                    ft_y = sent_xy[1] + 0.55 * uy
                    occ_ft = self._query_global_costmap_occ(ft_x, ft_y)
                    if occ_ft is None or occ_ft < 99:
                        self._scoop_follow_through_uids.add(uid)
                        self._active_trash_uid = uid
                        self._active_target_sent_xy = sent_xy
                        self._publish_target_trash_lock(sent_xy[0], sent_xy[1])
                        self._publish_pan_cmd(0.0)
                        ft_yaw = math.atan2(uy, ux)
                        self.get_logger().info(
                            f"Stage 2 UID={uid} dừng sớm ({dist_to_trash:.2f}m do goal tolerance) "
                            "-> Tiến xuyên tâm thêm +0.55m!"
                        )
                        self._send_nav_goal(ft_x, ft_y, ft_yaw)
                        return

                self._scoop_follow_through_uids.discard(uid)
                self._recent_scoop_attempts = [
                    (ax, ay, at)
                    for ax, ay, at in self._recent_scoop_attempts
                    if (t_now - at) <= 20.0
                ]
                repeat_hits = 0
                if sent_xy is not None:
                    repeat_hits = sum(
                        1
                        for ax, ay, _at in self._recent_scoop_attempts
                        if math.hypot(ax - sent_xy[0], ay - sent_xy[1]) <= 0.50
                    )
                    self._recent_scoop_attempts.append((sent_xy[0], sent_xy[1], t_now))

                self.trash_registry.force_remove_after_scoop(uid, xy=sent_xy, radius_m=0.25)
                if sent_xy is not None and (moved_m < 0.10 or repeat_hits >= 1):
                    self.trash_registry.mark_unreachable_around(
                        sent_xy, radius_m=0.65, duration_sec=60.0, now_sec=t_now
                    )
                    self.get_logger().warn(
                        f"Chặn livelock instant-succeed quanh ({sent_xy[0]:.2f}, {sent_xy[1]:.2f}) "
                        f"(moved={moved_m:.2f}m, repeats={repeat_hits + 1}) -> UNREACHABLE 60s!"
                    )
                else:
                    self.get_logger().info(f"Hoàn tất thu gom & xóa cứng rác UID={uid}.")
            else:
                tries = self._retry_counts.get(uid, 0) + 1
                self._retry_counts[uid] = tries
                elapsed_goal = t_now - self._last_goal_sent_sec
                if tries < self.max_retries and elapsed_goal < 1.0:
                    self.get_logger().warn(
                        f"Goal Stage 2 cho UID={uid} bị từ chối/hủy sớm "
                        f"({elapsed_goal:.2f}s, status={self._last_goal_status}, "
                        f"lần {tries}/{self.max_retries}) -> Thử gửi lại!"
                    )
                else:
                    if sent_xy is not None:
                        self.trash_registry.mark_unreachable_around(
                            sent_xy, radius_m=0.60, duration_sec=60.0, now_sec=t_now
                        )
                    if tries >= self.max_retries:
                        self.trash_registry.mark_ignored(uid)
                    self.get_logger().warn(
                        f"Mảnh rác UID={uid} không tiếp cận được sau {tries} lần "
                        f"(status={self._last_goal_status}) -> UNREACHABLE 60s."
                    )

        uids, targets_xy = self.trash_registry.get_stage2_targets()
        if not uids:
            self._start_scan_360()
            return

        res_s2 = solve_stage2_open_path(
            self.robot_pose,
            targets_xy,
            r_min=0.28,
            lambda_psi=1.0,
            params=stage2_default_params(seed=0),
        )
        first_idx = res_s2.order[0]
        chosen_uid = uids[first_idx]
        chosen_xy = (float(targets_xy[first_idx][0]), float(targets_xy[first_idx][1]))

        self.trash_registry.mark_targeted(chosen_uid)
        self._active_trash_uid = chosen_uid
        self._active_target_sent_xy = chosen_xy
        self._publish_target_trash_lock(chosen_xy[0], chosen_xy[1])

        # Khóa cứng cổ xoay về 0° nhìn thẳng mũi tàu trong suốt pha tiếp cận / vớt rác
        self._publish_pan_cmd(0.0)

        gx, gy, gyaw = self._compute_scoop_goal_pose(
            (self.robot_pose[0], self.robot_pose[1]),
            chosen_xy,
        )
        self.get_logger().info(
            f"[IACO Stage 2] K={len(uids)} mảnh ({res_s2.elapsed_ms:.1f} ms) -> "
            f"Tiếp cận UID={chosen_uid} tại ({chosen_xy[0]:.2f}, {chosen_xy[1]:.2f})"
        )
        self._send_nav_goal(gx, gy, gyaw)

    def _start_scan_360(self) -> None:
        self._clear_active_trash_lock(publish_unlock=True)
        self._cancel_active_nav_goal()
        self._publish_stop_twist()
        now_sec = self._now_sec()
        self._scan360_start_sec = now_sec
        self._scan360_step_idx = 0
        self._scan360_step_enter_sec = now_sec
        self._scan360_step_cmd_sec = now_sec
        self._scan360_settled_since_sec = None
        self._publish_pan_cmd(self._sweep_angles[0])
        self.state = STATE_SCAN_360
        self.get_logger().info(
            "Đã vớt hết danh sách hiện tại -> DỪNG TẠI CHỖ & QUÉT KIỂM TRA 360°!"
        )

    def _tick_scan_360(self, now_sec: float) -> None:
        if self._goal_in_flight:
            self._publish_stop_twist()
            return

        assert self.robot_pose is not None
        # Giai đoạn A: Quét tuần tự qua toàn bộ các mốc góc của Servo ST3215 (v = 0, w = 0)
        # Chỉ tính thời gian dwell sau khi servo đã TỚI ĐÚNG GÓC ĐÍCH và ĐỨNG YÊN (hoặc quá hạn an toàn).
        if self._scan360_step_idx < len(self._sweep_angles):
            self._publish_stop_twist()
            target_pan = self._sweep_angles[self._scan360_step_idx]
            self._publish_pan_cmd(target_pan)

            pan_settled = (
                not self.is_pan_moving
                and abs(wrap_to_pi(self.current_pan_rad - target_pan))
                <= self.pan_settle_tol_rad
            )
            if pan_settled:
                if self._scan360_settled_since_sec is None:
                    self._scan360_settled_since_sec = now_sec
            else:
                self._scan360_settled_since_sec = None

            dwell_done = (
                self._scan360_settled_since_sec is not None
                and (now_sec - self._scan360_settled_since_sec) >= self.scan360_dwell_sec
            )
            step_timed_out = (
                now_sec - self._scan360_step_cmd_sec
            ) >= self.scan360_step_max_wait_sec

            if dwell_done or step_timed_out:
                if step_timed_out and not dwell_done:
                    self.get_logger().warn(
                        f"Quét 360° bước #{self._scan360_step_idx} quá thời gian chờ "
                        f"{self.scan360_step_max_wait_sec:.1f}s -> chuyển bước kế tiếp."
                    )
                self._scan360_step_idx += 1
                self._scan360_step_enter_sec = now_sec
                self._scan360_step_cmd_sec = now_sec
                self._scan360_settled_since_sec = None
                if self._scan360_step_idx < len(self._sweep_angles):
                    self._publish_pan_cmd(self._sweep_angles[self._scan360_step_idx])
            return

        # Kết thúc quét cổ camera tại chỗ (không xoay thân tàu bù đuôi): trả servo về 0° và đối soát Sổ 1
        self._publish_stop_twist()
        self._publish_pan_cmd(0.0)
        self.trash_registry.reconcile_after_360_scan(
            scan_start_sec=self._scan360_start_sec,
            robot_xy=(self.robot_pose[0], self.robot_pose[1]),
            scan_radius_m=self.scan360_radius_m,
        )

        remaining = self.trash_registry.get_collectible_records()
        if remaining and self._scan360_recheck_count < self._max_scan360_rechecks:
            self._scan360_recheck_count += 1
            self.get_logger().info(
                f"Quét 360° phát hiện còn {len(remaining)} mảnh rác quanh thuyền "
                f"(lần {self._scan360_recheck_count}/{self._max_scan360_rechecks}) -> Vớt tiếp!"
            )
            self.state = STATE_STAGE2_COLLECT
            return

        if remaining:
            for rec in remaining:
                self.trash_registry.mark_unreachable_around(
                    (rec.x_map, rec.y_map), radius_m=0.65, duration_sec=60.0, now_sec=now_sec
                )
            self.get_logger().warn(
                f"Đã quét lại {self._scan360_recheck_count} lần vẫn còn {len(remaining)} rác báo ảo "
                "-> Khóa UNREACHABLE 60s & tiếp tục lộ trình!"
            )
        self._scan360_recheck_count = 0

        if not self.phase1_completed:
            self.cstar.resume_from((self.robot_pose[0], self.robot_pose[1]))
            if self.cstar.is_complete():
                self._enter_phase2_stage1()
            else:
                self.get_logger().info("Quét 360° sạch rác -> Khôi phục C* Coverage!")
                self.state = STATE_PHASE1_CSTAR
        else:
            self.get_logger().info("Quét 360° sạch rác -> Tiếp tục tuyến IACO Stage 1!")
            self.state = STATE_PHASE2_STAGE1

    def _enter_phase2_stage1(self) -> None:
        self.phase1_completed = True
        counts = self.coverage_grid.count_states()
        total_water = counts["covered"] + counts["unvisited"]
        ratio = (counts["covered"] / total_water * 100.0) if total_water > 0 else 100.0
        self.get_logger().info(
            f"Hoàn tất Pha 1 C*: phủ {counts['covered']}/{total_water} ô nước ({ratio:.1f}%), "
            f"blocked={counts['blocked']}"
        )
        self._save_heatmap_safely()
        self._recompute_stage1_tour()
        self.state = STATE_PHASE2_STAGE1

    def _recompute_stage1_tour(self) -> None:
        assert self.robot_pose is not None
        pts, weights = self.heatmap.export_for_stage1(min_frequency=1)

        if not pts:
            # Dự phòng nếu ca khảo sát kênh sạch 100% chưa có điểm nóng nào
            cfg = self.coverage_grid.config
            mid_y = 0.5 * (cfg.y_min + cfg.y_max)
            pts = [
                (cfg.x_min + 1.5, mid_y),
                (0.5 * (cfg.x_min + cfg.x_max), mid_y),
                (cfg.x_max - 1.5, mid_y),
            ]
            weights = [1.0, 1.0, 1.0]

        if len(pts) >= 4:
            # Ma trận khoảng cách tránh xuyên bờ từ CoverageGrid
            raw_grid = [
                [1.0 if val == CELL_BLOCKED else 0.0 for val in row]
                for row in self.coverage_grid.cells
            ]
            d_obs = obstacle_aware_distance_matrix(
                pts,
                raw_grid,
                origin_xy=(self.coverage_grid.origin_x, self.coverage_grid.origin_y),
                resolution=self.coverage_grid.cell_size,
                blocked_value_threshold=0.5,
            )
            res_s1 = solve_stage1_closed_tour(
                pts,
                weights=weights,
                dist_matrix=d_obs,
                start_xy=(self.robot_pose[0], self.robot_pose[1]),
                params=stage1_default_params(seed=0),
            )
            self._stage1_waypoints = [pts[idx] for idx in res_s1.order]
            self.get_logger().info(
                f"[IACO Stage 1] Lập xong tuyến tuần tra M={len(pts)} điểm nóng "
                f"(L={res_s1.length:.2f} m, {res_s1.elapsed_ms:.1f} ms)"
            )
        else:
            res_s1 = solve_stage1_closed_tour(
                pts,
                weights=weights,
                start_xy=(self.robot_pose[0], self.robot_pose[1]),
            )
            self._stage1_waypoints = [pts[idx] for idx in res_s1.order]

        self._stage1_cursor = 0

    def _tick_phase2_stage1(self) -> None:
        if self._goal_in_flight:
            return
        if not self._stage1_waypoints:
            self._recompute_stage1_tour()
            if not self._stage1_waypoints:
                return

        if self._stage1_cursor >= len(self._stage1_waypoints):
            # Hết 1 vòng tuần tra -> lưu bền vững bản đồ nhiệt mới nhất và tính lại tuyến
            self._save_heatmap_safely()
            self._recompute_stage1_tour()

        assert self.robot_pose is not None
        wx, wy = self._stage1_waypoints[self._stage1_cursor]
        self._stage1_cursor += 1
        yaw = segment_yaw([(self.robot_pose[0], self.robot_pose[1]), (wx, wy)], default=0.0)
        assert yaw is not None
        self._send_nav_goal(wx, wy, yaw)

    # -------------------- Hiển thị trực quan lên RViz2 --------------------

    def _publish_visualizations(self) -> None:
        stamp = self.get_clock().now().to_msg()
        self.grid_pub.publish(
            build_coverage_occupancy_grid(self.coverage_grid, stamp, OccupancyGrid)
        )
        self.marker_pub.publish(
            build_mission_markers(
                trash_records=list(self.trash_registry.records.values()),
                hotspots=self.heatmap.get_hotspots(min_frequency=1),
                stage1_waypoints=self._stage1_waypoints,
                stamp=stamp,
                marker_array_cls=MarkerArray,
                marker_cls=Marker,
                color_cls=ColorRGBA,
                point_cls=Point,
            )
        )


class MissionManagerNode(_MissionManagerCoreMixin, Node):  # type: ignore[misc]
    """Node ROS 2 điều phối nhiệm vụ quét phủ C*, IACO 2 tầng và quét xác nhận 360°."""

    def __init__(self) -> None:
        if not RCLPY_AVAILABLE:
            raise RuntimeError("rclpy không khả dụng.")
        super().__init__("mission_manager")
        self._init_mission_manager()


def main(args: Optional[Sequence[str]] = None) -> None:
    if not RCLPY_AVAILABLE:
        raise RuntimeError("Cần môi trường ROS 2 Jazzy (rclpy) để chạy mission_manager.")
    rclpy.init(args=args)
    node = MissionManagerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
