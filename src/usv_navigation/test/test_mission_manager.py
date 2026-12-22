"""Unit tests cho `MissionManagerNode` bằng Python thuần (không cần ROS 2 DDS)."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any, Callable, Dict, List, Optional, Tuple

from usv_navigation.mission_manager_node import (
    BuiltinTime,
    DetectedObject,
    EnvironmentState,
    MountPoseState,
    Odometry,
    STATE_PHASE1_CSTAR,
    STATE_SCAN_360,
    STATE_STAGE2_COLLECT,
    STATE_WAIT_NAV2,
    _MissionManagerCoreMixin,
)


@dataclass
class _StubParam:
    value: Any


class _StubTimeNow:
    def __init__(self, sec_float: float) -> None:
        self.nanoseconds = int(round(float(sec_float) * 1.0e9))

    def to_msg(self) -> BuiltinTime:
        total_ns = max(0, self.nanoseconds)
        return BuiltinTime(
            sec=int(total_ns // 1_000_000_000),
            nanosec=int(total_ns % 1_000_000_000),
        )


class _StubClock:
    def __init__(self) -> None:
        self.sec: float = 0.0

    def now(self) -> _StubTimeNow:
        return _StubTimeNow(self.sec)


class _StubLogger:
    def __init__(self) -> None:
        self.messages: List[Tuple[str, str]] = []

    def info(self, msg: str) -> None:
        self.messages.append(("INFO", str(msg)))

    def warn(self, msg: str) -> None:
        self.messages.append(("WARN", str(msg)))

    def error(self, msg: str) -> None:
        self.messages.append(("ERROR", str(msg)))


class _StubPublisher:
    def __init__(self, msg_type: Any, topic: str) -> None:
        self.msg_type = msg_type
        self.topic = topic
        self.history: List[Any] = []

    def publish(self, msg: Any) -> None:
        self.history.append(msg)


class _StubFuture:
    def __init__(self) -> None:
        self._done: bool = False
        self._result: Any = None
        self._exc: Optional[BaseException] = None
        self._callbacks: List[Callable[["_StubFuture"], None]] = []

    def add_done_callback(self, cb: Callable[["_StubFuture"], None]) -> None:
        if self._done:
            cb(self)
        else:
            self._callbacks.append(cb)

    def set_result(self, res: Any) -> None:
        self._result = res
        self._done = True
        cbs = list(self._callbacks)
        self._callbacks.clear()
        for cb in cbs:
            cb(self)

    def result(self) -> Any:
        if self._exc is not None:
            raise self._exc
        return self._result


class _StubGoalHandle:
    def __init__(self, accepted: bool = True) -> None:
        self.accepted: bool = accepted
        self.cancel_count: int = 0
        self.result_future: _StubFuture = _StubFuture()

    def get_result_async(self) -> _StubFuture:
        return self.result_future

    def cancel_goal_async(self) -> _StubFuture:
        self.cancel_count += 1
        fut = _StubFuture()
        fut.set_result(True)
        return fut


class _StubActionClient:
    def __init__(self) -> None:
        self.ready: bool = True
        self.sent_goals: List[Tuple[Any, _StubFuture]] = []
        self.auto_accept: bool = True
        self.handles: List[_StubGoalHandle] = []

    def server_is_ready(self) -> bool:
        return self.ready

    def send_goal_async(self, goal_msg: Any) -> _StubFuture:
        fut = _StubFuture()
        self.sent_goals.append((goal_msg, fut))
        if self.auto_accept:
            handle = _StubGoalHandle(accepted=True)
            self.handles.append(handle)
            fut.set_result(handle)
        return fut


class StubRosNodeBase:
    """Lớp nền giả lập giao diện `rclpy.node.Node` cho unit test tất định."""

    def __init__(
        self,
        node_name: str = "mission_manager",
        parameter_overrides: Optional[Dict[str, Any]] = None,
    ) -> None:
        self._node_name = node_name
        self._param_overrides: Dict[str, Any] = dict(parameter_overrides or {})
        self._params: Dict[str, _StubParam] = {}
        self._clock = _StubClock()
        self._logger = _StubLogger()
        self.publishers_by_topic: Dict[str, _StubPublisher] = {}
        self.subscriptions_by_topic: Dict[str, Callable[[Any], None]] = {}
        self.timers: List[Tuple[float, Callable[[], None]]] = []

    def declare_parameter(self, name: str, default_value: Any) -> _StubParam:
        val = self._param_overrides.get(name, default_value)
        p = _StubParam(val)
        self._params[name] = p
        return p

    def get_parameter(self, name: str) -> _StubParam:
        return self._params[name]

    def create_publisher(self, msg_type: Any, topic: str, _qos: Any) -> _StubPublisher:
        pub = _StubPublisher(msg_type, topic)
        self.publishers_by_topic[topic] = pub
        return pub

    def create_subscription(
        self, _msg_type: Any, topic: str, callback: Callable[[Any], None], _qos: Any
    ) -> Callable[[Any], None]:
        self.subscriptions_by_topic[topic] = callback
        return callback

    def create_timer(self, period_sec: float, callback: Callable[[], None]) -> Tuple[float, Any]:
        entry = (float(period_sec), callback)
        self.timers.append(entry)
        return entry

    def get_clock(self) -> _StubClock:
        return self._clock

    def get_logger(self) -> _StubLogger:
        return self._logger

    def set_sim_time(self, sec: float) -> None:
        self._clock.sec = float(sec)


class _MissionManagerHarness(_MissionManagerCoreMixin, StubRosNodeBase):
    """Phiên bản kiểm thử dùng chung 100% logic của `MissionManagerNode`."""

    def __init__(
        self,
        parameter_overrides: Optional[Dict[str, Any]] = None,
        action_client: Optional[_StubActionClient] = None,
    ) -> None:
        StubRosNodeBase.__init__(
            self,
            node_name="mission_manager",
            parameter_overrides=parameter_overrides,
        )
        client = action_client if action_client is not None else _StubActionClient()
        self._init_mission_manager(action_client=client)


def _odom_at(x: float, y: float) -> Odometry:
    msg = Odometry()
    msg.pose.pose.position.x = x
    msg.pose.pose.position.y = y
    msg.pose.pose.orientation.w = 1.0
    return msg


def test_mission_manager_patrol_ping_pong_60_and_no_premark() -> None:
    """Kiểm chứng chuyển pha C*, không tô sẵn 10 ô, và cổ xoay tuần tra ping-pong ±60°."""
    mgr = _MissionManagerHarness(
        parameter_overrides={
            "load_existing_heatmap": False,
            "mission_x_min": 0.0,
            "mission_x_max": 10.0,
            "mission_y_min": -3.0,
            "mission_y_max": 3.0,
            "coverage_cell_size_m": 1.0,
        }
    )
    assert mgr.state == STATE_WAIT_NAV2

    mgr.set_sim_time(1.0)
    mgr._odom_cb(_odom_at(1.0, 0.0))
    mgr._tick()
    mgr.set_sim_time(2.6)
    mgr._tick()
    assert mgr.state == STATE_PHASE1_CSTAR

    before_covered = mgr.coverage_grid.count_states()["covered"]
    mgr._tick()  # Gửi chặng C* đầu tiên (auto_advance=False)
    after_covered = mgr.coverage_grid.count_states()["covered"]
    assert after_covered == before_covered

    # Kiểm tra dải quét tuần tra ping-pong nằm gọn trong [-60°, +60°]
    pan_cmds = []
    for k in range(12):
        t = 3.3 + k * 0.7
        mgr.set_sim_time(t)
        mgr._step_patrol_pan_sweep(t)
        pan_cmds.append(round(math.degrees(mgr.pan_cmd_pub.history[-1].data), 2))
    assert all(-60.01 <= d <= 60.01 for d in pan_cmds)
    for i in range(1, len(pan_cmds)):
        assert abs(pan_cmds[i] - pan_cmds[i - 1]) <= 30.01


def test_mission_manager_stage2_locks_pan_zero_and_scan360_stationary() -> None:
    """Kiểm chứng vào Stage 2 khóa pan 0° và POST_CAPTURE_360_SCAN không xoay thân tàu."""
    mgr = _MissionManagerHarness(
        parameter_overrides={"load_existing_heatmap": False}
    )
    mgr.set_sim_time(1.0)
    mgr._odom_cb(_odom_at(2.0, 0.0))
    mgr._tick()
    mgr.set_sim_time(2.6)
    mgr._tick()  # -> PHASE1_CSTAR

    # Bơm 1 mảnh rác hợp lệ qua /usv/env_state (cần tối thiểu min_hits=2)
    mount = MountPoseState(pan_angle_rad=0.0, is_pan_moving=False)
    mgr._mount_cb(mount)
    trash = DetectedObject(
        class_id=DetectedObject.CLASS_TRASH,
        track_id=11,
        confidence=0.90,
        x_m=2.5,
        y_m=0.0,
        width_plane_m=0.10,
        range_valid=True,
        size_valid=True,
    )
    for ts in (2.7, 2.8):
        mgr.set_sim_time(ts)
        env = EnvironmentState()
        env.header.stamp = BuiltinTime(sec=int(ts), nanosec=int((ts % 1.0) * 1e9))
        env.objects = [trash]
        mgr._env_cb(env)

    mgr.set_sim_time(2.9)
    mgr._tick()
    assert mgr.state == STATE_STAGE2_COLLECT

    mgr._tick()
    assert math.isclose(mgr.pan_cmd_pub.history[-1].data, 0.0, abs_tol=1e-6)

    # Vào POST_CAPTURE_360_SCAN -> đứng yên (vx=0, wz=0), không xoay thân tàu bù đuôi
    mgr._start_scan_360()
    assert mgr.state == STATE_SCAN_360
    mgr._goal_in_flight = False
    for k in range(25):
        t = 2.0 + k * 0.5
        mgr.set_sim_time(t)
        mgr._tick_scan_360(t)
        if mgr.state != STATE_SCAN_360:
            break
    for tw in mgr.cmd_vel_pub.history:
        assert tw.linear.x == 0.0 and tw.angular.z == 0.0


def test_mission_manager_shore_emergency_and_timer_freeze_on_person_alert() -> None:
    """Kiểm chứng shore_emergency gắn UNREACHABLE 60s & person_alert đóng băng timer SCAN_360."""
    from usv_navigation.mission_manager_node import Bool

    mgr = _MissionManagerHarness(parameter_overrides={"load_existing_heatmap": False})
    mgr.set_sim_time(1.0)
    mgr._odom_cb(_odom_at(2.0, 0.0))
    mgr._tick()
    mgr.set_sim_time(2.6)
    mgr._tick()  # -> PHASE1_CSTAR

    mgr._mount_cb(MountPoseState(pan_angle_rad=0.0, is_pan_moving=False))
    trash = DetectedObject(
        class_id=DetectedObject.CLASS_TRASH,
        track_id=55,
        confidence=0.90,
        x_m=2.5,
        y_m=0.0,
        width_plane_m=0.10,
        range_valid=True,
        size_valid=True,
    )
    for ts in (2.7, 2.8):
        mgr.set_sim_time(ts)
        env = EnvironmentState()
        env.header.stamp = BuiltinTime(sec=int(ts), nanosec=int((ts % 1.0) * 1e9))
        env.objects = [trash]
        mgr._env_cb(env)

    mgr.set_sim_time(2.9)
    mgr._tick()
    mgr._tick()  # gửi goal Stage 2
    assert mgr.state == STATE_STAGE2_COLLECT

    # Ngắt bờ khẩn -> thoát Stage 2 & gắn vùng cấm 60s
    mgr.set_sim_time(3.0)
    mgr._shore_emerg_cb(Bool(data=True))
    assert mgr.state == STATE_PHASE1_CSTAR
    assert mgr.trash_registry.get_stage2_targets()[0] == []

    # Kiểm tra đóng băng timer SCAN_360 khi person_alert=True
    mgr._start_scan_360()
    mgr._goal_in_flight = False
    cmd_sec_before = mgr._scan360_step_cmd_sec
    mgr.set_sim_time(4.0)
    mgr._person_alert_cb(Bool(data=True))
    mgr.set_sim_time(14.0)
    mgr._tick()  # 10s trôi qua trong lúc person_alert -> timer phải được cộng bù đóng băng
    assert mgr.state == STATE_SCAN_360
    assert mgr._scan360_step_cmd_sec > cmd_sec_before + 9.0


def test_mission_manager_anti_orbiting_cancels_stalled_cstar_and_stage2_goals() -> None:
    """Kiểm chứng chống lượn vòng: >12s không giảm >=0.25m hủy waypoint C* và khóa IACO 60s."""
    mgr = _MissionManagerHarness(parameter_overrides={"load_existing_heatmap": False})
    mgr.set_sim_time(1.0)
    mgr._odom_cb(_odom_at(2.0, 0.0))
    mgr._tick()
    mgr.set_sim_time(2.6)
    mgr._tick()
    assert mgr.state == STATE_PHASE1_CSTAR

    # 1. Ở C*: gửi goal tới (8.0, 0.0), giữ tàu lượn vòng quanh bán kính cũ suốt 12.5s -> tự hủy goal
    mgr.set_sim_time(3.0)
    mgr._send_nav_goal(8.0, 0.0, 0.0)
    assert mgr._goal_in_flight is True
    mgr.set_sim_time(15.5)
    mgr._tick()
    assert mgr._goal_in_flight is False

    # 2. Ở Stage 2: lượn vòng > 12s -> thoát Stage 2 & gắn vùng cấm UNREACHABLE 60s
    mgr._mount_cb(MountPoseState(pan_angle_rad=0.0, is_pan_moving=False))
    trash = DetectedObject(
        class_id=DetectedObject.CLASS_TRASH,
        track_id=88,
        confidence=0.90,
        x_m=3.0,
        y_m=0.0,
        width_plane_m=0.10,
        range_valid=True,
        size_valid=True,
    )
    for ts in (16.0, 16.1):
        mgr.set_sim_time(ts)
        env = EnvironmentState()
        env.header.stamp = BuiltinTime(sec=int(ts), nanosec=int((ts % 1.0) * 1e9))
        env.objects = [trash]
        mgr._env_cb(env)

    mgr.set_sim_time(16.2)
    mgr._tick()
    mgr._tick()
    assert mgr.state == STATE_STAGE2_COLLECT
    assert mgr._goal_in_flight is True

    mgr.set_sim_time(28.5)
    mgr._tick()
    assert mgr.state == STATE_PHASE1_CSTAR
    assert mgr.trash_registry.get_stage2_targets()[0] == []


def test_stage2_scoop_overshoot_goal_and_blocks_uid23_26_livelock() -> None:
    """
    Tái hiện chuỗi livelock tại (16.20, -1.40) (UID=23->24->25->26):
      1. Đích Stage 2 đặt xuyên qua tâm rác +0.25 m (nếu vướng bờ occ>=99 thì giữ tại tâm).
      2. Instant-succeed (moved < 0.10 m) hoặc quá 2 lần scan360 -> khóa UNREACHABLE 60s,
         thoát dứt điểm về PHASE1_CSTAR_COVERAGE không bị kéo lại.
    """
    from usv_navigation.mission_manager_node import GoalStatus, OccupancyGrid

    mgr = _MissionManagerHarness(parameter_overrides={"load_existing_heatmap": False})
    mgr.set_sim_time(1.0)
    mgr._odom_cb(_odom_at(15.0, -1.40))
    mgr._tick()
    mgr.set_sim_time(2.6)
    mgr._tick()
    assert mgr.state == STATE_PHASE1_CSTAR

    # 1. Kiểm tra đích xuyên qua tâm rác +0.25 m -> (16.45, -1.40)
    gx, gy, _ = mgr._compute_scoop_goal_pose((15.0, -1.40), (16.20, -1.40))
    assert math.isclose(gx, 16.45, abs_tol=1e-6) and math.isclose(gy, -1.40, abs_tol=1e-6)

    # Nếu sau tâm rác có bờ occ=100 -> giữ đúng tâm rác (16.20, -1.40)
    cm = OccupancyGrid()
    cm.info.resolution = 0.25
    cm.info.width = 4
    cm.info.height = 4
    cm.info.origin.position.x = 16.0
    cm.info.origin.position.y = -2.0
    cm.data = [0] * 16
    # ô chứa (16.45, -1.40): ix = floor(0.45/0.25)=1, iy=floor(0.60/0.25)=2 -> idx=9
    cm.data[2 * 4 + 1] = 100
    mgr.latest_costmap = cm
    gx_b, gy_b, _ = mgr._compute_scoop_goal_pose((15.0, -1.40), (16.20, -1.40))
    assert math.isclose(gx_b, 16.20, abs_tol=1e-6) and math.isclose(gy_b, -1.40, abs_tol=1e-6)
    mgr.latest_costmap = None

    # 2. Tái hiện instant-succeed tại (16.20, -1.40) khi tàu đứng yên
    mgr._mount_cb(MountPoseState(pan_angle_rad=0.0, is_pan_moving=False))
    t_now = 3.0
    for track_id in (23, 24, 25, 26):
        env = EnvironmentState()
        env.header.stamp = BuiltinTime(sec=int(t_now), nanosec=0)
        env.objects = [
            DetectedObject(
                class_id=DetectedObject.CLASS_TRASH,
                track_id=track_id,
                confidence=0.90,
                x_m=1.06,  # 15.0 + 0.14 + 1.06 = 16.20
                y_m=0.0,
                width_plane_m=0.10,
                range_valid=True,
                size_valid=True,
            )
        ]
        mgr.set_sim_time(t_now)
        mgr._env_cb(env)
        t_now += 0.2

    mgr.set_sim_time(t_now)
    mgr._tick()
    mgr._tick()
    assert mgr.state == STATE_STAGE2_COLLECT
    assert mgr._goal_in_flight is True

    # Nav2 trả về SUCCEEDED ngay lập tức dù tàu chưa nhúc nhích (moved = 0.0 < 0.10 m)
    mgr._goal_in_flight = False
    mgr._last_goal_status = GoalStatus.STATUS_SUCCEEDED
    mgr.set_sim_time(t_now + 0.1)
    mgr._tick()
    # Phải bị khóa UNREACHABLE 60s -> dù track_id mới (27) xuất hiện vẫn không vào lại Stage 2!
    env_new = EnvironmentState()
    env_new.header.stamp = BuiltinTime(sec=int(t_now + 1.0), nanosec=0)
    env_new.objects = [
        DetectedObject(
            class_id=DetectedObject.CLASS_TRASH,
            track_id=27,
            confidence=0.90,
            x_m=1.06,
            y_m=0.0,
            width_plane_m=0.10,
            range_valid=True,
            size_valid=True,
        )
    ]
    mgr.set_sim_time(t_now + 1.0)
    mgr._env_cb(env_new)
    assert mgr.trash_registry.get_stage2_targets()[0] == []

    # 3. Kiểm tra scan360 quá 2 lần vẫn còn rác -> gắn UNREACHABLE 60s & thoát về C*
    mgr.trash_registry.observe_trash(5.0, 0.0, timestamp_sec=t_now + 2.0, track_id=30)
    mgr._scan360_recheck_count = mgr._max_scan360_rechecks
    mgr._scan360_step_idx = len(mgr._sweep_angles)
    mgr.state = STATE_SCAN_360
    mgr._goal_in_flight = False
    mgr.set_sim_time(t_now + 3.0)
    mgr._tick_scan_360(t_now + 3.0)
    assert mgr.state == STATE_PHASE1_CSTAR
    assert mgr.trash_registry.get_stage2_targets()[0] == []


def test_cstar_skip_waypoint_585_m135_and_reverse_blocked_2_5s() -> None:
    """
    Kiểm chứng:
      1. Khi bỏ qua waypoint kẹt (5.85, -1.35), ô đó bị khóa 60s (không bị sync_costmap mở lại),
         hàng đợi cũ bị xóa và goal C* tiếp theo phải khác (5.85, -1.35).
      2. Khi /usv/reverse_blocked == True liên tục >= 2.5s ở PHASE1_CSTAR_COVERAGE -> tự hủy sớm.
    """
    from usv_navigation.mission_manager_node import Bool

    mgr = _MissionManagerHarness(
        parameter_overrides={
            "load_existing_heatmap": False,
            "mission_x_min": 0.0,
            "mission_x_max": 12.0,
            "mission_y_min": -3.0,
            "mission_y_max": 3.0,
            "coverage_cell_size_m": 0.9,
        }
    )
    mgr.set_sim_time(1.0)
    mgr._odom_cb(_odom_at(4.0, -1.35))
    mgr._tick()
    mgr.set_sim_time(2.6)
    mgr._tick()
    assert mgr.state == STATE_PHASE1_CSTAR

    # Gửi goal đầu tiên tới (5.85, -1.35) và đánh dấu đã bỏ qua do Orbiting/reverse_blocked
    mgr.set_sim_time(3.0)
    mgr._send_nav_goal(5.85, -1.35, 0.0)
    mgr._active_waypoint_queue.append((5.85, -1.35, 0.0))
    mgr._reverse_blocked_cb(Bool(data=True))
    mgr.set_sim_time(5.6)  # >= 2.5s liên tục bị reverse_blocked
    mgr._tick()
    assert mgr._goal_in_flight is False
    assert mgr._active_waypoint_queue == []

    # sync_costmap trống không được phép mở khóa lại ô (5.85, -1.35) trong suốt 60s
    skipped_cell = mgr.cstar.grid.world_to_grid(5.85, -1.35)
    assert skipped_cell is not None and mgr.cstar.grid.is_blocked(skipped_cell)
    mgr.cstar.sync_costmap([[0] * 14 for _ in range(8)], origin_xy=(0.0, -3.0), resolution=0.9)
    assert mgr.cstar.grid.is_blocked(skipped_cell)

    # Goal C* kế tiếp phát sinh phải KHÁC (5.85, -1.35)
    mgr._reverse_blocked_cb(Bool(data=False))
    mgr.set_sim_time(6.0)
    mgr._tick()
    assert mgr._goal_in_flight is True and mgr._active_goal_xy is not None
    assert math.hypot(mgr._active_goal_xy[0] - 5.85, mgr._active_goal_xy[1] - (-1.35)) > 0.45


def test_stage2_early_abort_retries_without_locking_unreachable() -> None:
    """Goal Stage 2 bị hủy/từ chối sớm (< 1.0s) ở lần 1 phải thử lại, không khóa UNREACHABLE 60s."""
    from usv_navigation.mission_manager_node import GoalStatus

    mgr = _MissionManagerHarness(parameter_overrides={"load_existing_heatmap": False})
    mgr.set_sim_time(1.0)
    mgr._odom_cb(_odom_at(2.0, 0.0))
    mgr._tick()
    mgr.set_sim_time(2.6)
    mgr._tick()

    mgr._mount_cb(MountPoseState(pan_angle_rad=0.0, is_pan_moving=False))
    trash = DetectedObject(
        class_id=DetectedObject.CLASS_TRASH,
        track_id=91,
        confidence=0.90,
        x_m=1.5,
        y_m=0.0,
        width_plane_m=0.10,
        range_valid=True,
        size_valid=True,
    )
    for ts in (2.7, 2.8):
        mgr.set_sim_time(ts)
        env = EnvironmentState()
        env.header.stamp = BuiltinTime(sec=int(ts), nanosec=int((ts % 1.0) * 1e9))
        env.objects = [trash]
        mgr._env_cb(env)

    mgr.set_sim_time(2.9)
    mgr._tick()
    mgr._tick()
    assert mgr.state == STATE_STAGE2_COLLECT
    assert mgr._goal_in_flight is True

    # Mô phỏng bt_navigator trả STATUS_ABORTED sớm sau 0.2s (race với cancel C*)
    mgr._goal_in_flight = False
    mgr._last_goal_status = GoalStatus.STATUS_ABORTED
    mgr.set_sim_time(3.1)
    mgr._tick()

    # Lần 1 bị hủy sớm -> vẫn còn trong danh sách mục tiêu và gửi lại goal ngay!
    assert mgr.state == STATE_STAGE2_COLLECT
    assert mgr._goal_in_flight is True
    assert mgr._retry_counts[mgr._active_trash_uid] == 1

    # Lần 2 vẫn bị ABORTED -> mới khóa UNREACHABLE 60s
    mgr._goal_in_flight = False
    mgr._last_goal_status = GoalStatus.STATUS_ABORTED
    mgr.set_sim_time(3.3)
    mgr._tick()
    assert mgr.trash_registry.get_stage2_targets()[0] == []
    assert mgr.state == STATE_SCAN_360


def test_stage2_follow_through_when_stopped_short_by_goal_tolerance() -> None:
    """Khi Nav2 báo SUCCEEDED sớm (cách rác 0.50m, moved >= 0.10m), tự đẩy thêm +0.55m 1 lần."""
    from usv_navigation.mission_manager_node import GoalStatus

    mgr = _MissionManagerHarness(parameter_overrides={"load_existing_heatmap": False})
    mgr.set_sim_time(1.0)
    mgr._odom_cb(_odom_at(2.0, 0.0))
    mgr._tick()
    mgr.set_sim_time(2.6)
    mgr._tick()

    mgr._mount_cb(MountPoseState(pan_angle_rad=0.0, is_pan_moving=False))
    trash = DetectedObject(
        class_id=DetectedObject.CLASS_TRASH,
        track_id=92,
        confidence=0.90,
        x_m=1.36,  # 2.0 + 0.14 + 1.36 = 3.50
        y_m=0.0,
        width_plane_m=0.10,
        range_valid=True,
        size_valid=True,
    )
    for ts in (2.7, 2.8):
        mgr.set_sim_time(ts)
        env = EnvironmentState()
        env.header.stamp = BuiltinTime(sec=int(ts), nanosec=int((ts % 1.0) * 1e9))
        env.objects = [trash]
        mgr._env_cb(env)

    mgr.set_sim_time(2.9)
    mgr._tick()
    mgr._tick()
    assert mgr.state == STATE_STAGE2_COLLECT
    uid = mgr._active_trash_uid
    assert uid is not None

    # Tàu đã đi 1.0 m tới (3.00, 0.0), cách rác (3.50, 0.0) đúng 0.50 m -> Nav2 báo SUCCEEDED sớm
    mgr.set_sim_time(4.0)
    mgr._odom_cb(_odom_at(3.00, 0.0))
    mgr._goal_in_flight = False
    mgr._last_goal_status = GoalStatus.STATUS_SUCCEEDED
    mgr._tick()

    # Phải đẩy 1 goal follow-through xuyên qua (3.50, 0.0) tới (4.05, 0.0) thay vì xóa vội rác
    assert mgr.state == STATE_STAGE2_COLLECT
    assert mgr._goal_in_flight is True
    assert uid in mgr.trash_registry.records
    assert mgr._active_goal_xy is not None
    assert math.isclose(mgr._active_goal_xy[0], 4.05, abs_tol=0.02)

    # Nếu lần follow-through cũng báo SUCCEEDED mà chưa vào khoang mũi -> xóa cứng bình thường
    mgr.set_sim_time(5.0)
    mgr._odom_cb(_odom_at(3.55, 0.0))
    mgr._goal_in_flight = False
    mgr._last_goal_status = GoalStatus.STATUS_SUCCEEDED
    mgr._tick()
    assert mgr.trash_registry.get_stage2_targets()[0] == []
    assert mgr.state == STATE_SCAN_360
