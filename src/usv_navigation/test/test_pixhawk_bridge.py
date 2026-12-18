"""Unit tests bằng Python thuần cho cầu nối MAVLink / MAVROS Pixhawk 6C."""

from __future__ import annotations

import ast
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml

from usv_navigation.pixhawk_mavlink_bridge_node import (
    BridgeConfig,
    PixhawkBridgeCore,
    REASON_CMD_TIMEOUT,
    REASON_FCU_DISCONNECTED,
    REASON_HOLD_STOP,
    REASON_IDLE_NO_CMD,
    REASON_NOT_GUIDED,
    REASON_OK,
    clamp,
    slew_limit,
)

PKG_ROOT = Path(__file__).resolve().parent.parent


def _make_active_core(**cfg_overrides: float | bool) -> PixhawkBridgeCore:
    cfg = BridgeConfig(**cfg_overrides)  # type: ignore[arg-type]
    core = PixhawkBridgeCore(config=cfg)
    core.update_fcu_state(connected=True, armed=True, mode="GUIDED", guided=True)
    return core


def test_velocity_clamping_rep103_flu_and_non_finite() -> None:
    core = _make_active_core()

    # Kẹp biên tiến/lùi [-0.35, +0.80] m/s và quay trái/phải [-1.0, +1.0] rad/s
    vx, wz = core.clamp_velocity(1.45, 2.30)
    assert math.isclose(vx, 0.80, abs_tol=1.0e-9)
    assert math.isclose(wz, 1.00, abs_tol=1.0e-9)

    vx_rev, wz_right = core.clamp_velocity(-0.90, -1.80)
    assert math.isclose(vx_rev, -0.35, abs_tol=1.0e-9)
    assert math.isclose(wz_right, -1.00, abs_tol=1.0e-9)

    # Giá trị hợp lệ trong biên giữ nguyên dấu chuẩn REP-103 FLU (+X tiến, +Yaw rẽ trái)
    vx_ok, wz_ok = core.clamp_velocity(0.42, -0.55)
    assert math.isclose(vx_ok, 0.42, abs_tol=1.0e-9)
    assert math.isclose(wz_ok, -0.55, abs_tol=1.0e-9)

    # Chống số thực NaN / Inf làm vọt ga động cơ
    vx_nan, wz_inf = core.update_cmd_vel(float("nan"), float("inf"), now_sec=1.0)
    assert math.isclose(vx_nan, 0.0, abs_tol=1.0e-9)
    assert math.isclose(wz_inf, 0.0, abs_tol=1.0e-9)
    assert math.isclose(clamp(float("-inf"), -0.35, 0.80), 0.0, abs_tol=1.0e-9)


def test_slew_rate_limiting_20hz_profile() -> None:
    # ax_max = 0.80 m/s^2, az_max = 1.50 rad/s^2 ở 20 Hz (dt = 0.05 s)
    # -> mỗi nhịp tăng tối đa dv = 0.04 m/s, dw = 0.075 rad/s
    core = _make_active_core(ax_max=0.80, az_max=1.50, stream_rate_hz=20.0)

    t = 0.0
    core.update_cmd_vel(1.20, -2.00, now_sec=t)  # kẹp về (0.80, -1.00)

    r1 = core.step(now_sec=t, dt_override=0.05)
    assert r1.reason == REASON_OK
    assert math.isclose(r1.vx, 0.04, abs_tol=1.0e-9)
    assert math.isclose(r1.wz, -0.075, abs_tol=1.0e-9)

    # Chạy thêm 19 nhịp 20 Hz (tổng 1.0 s) để đạt đỉnh 0.80 m/s và -1.00 rad/s
    last_res = r1
    for _ in range(19):
        t = round(t + 0.05, 4)
        core.update_cmd_vel(0.80, -1.00, now_sec=t)
        last_res = core.step(now_sec=t)

    assert math.isclose(last_res.vx, 0.80, abs_tol=1.0e-9)
    assert math.isclose(last_res.wz, -1.00, abs_tol=1.0e-9)

    # Kiểm tra hàm slew_limit biên dt=0 hoặc rate=0
    assert math.isclose(slew_limit(0.3, 0.8, max_rate=0.8, dt=0.0), 0.3, abs_tol=1.0e-9)
    assert math.isclose(slew_limit(0.3, 0.8, max_rate=0.0, dt=0.05), 0.3, abs_tol=1.0e-9)


def test_watchdog_zeros_immediately_after_half_second_timeout() -> None:
    core = _make_active_core(cmd_timeout_sec=0.50, ax_max=2.0, az_max=3.0)

    # Chưa có lệnh nào -> IDLE_NO_CMD = (0, 0)
    idle = core.step(now_sec=0.0, dt_override=0.05)
    assert idle.reason == REASON_IDLE_NO_CMD
    assert idle.vx == 0.0 and idle.wz == 0.0

    # Gửi lệnh tại t = 1.00 s và tăng tốc tới t = 1.45 s (vẫn trong hạn 0.50 s)
    core.update_cmd_vel(0.60, 0.50, now_sec=1.00)
    for k in range(1, 10):
        res_ok = core.step(now_sec=1.00 + 0.05 * k)
        assert res_ok.reason == REASON_OK
        assert res_ok.timed_out is False
        assert res_ok.vx > 0.0

    # Đúng biên 0.50 s (t = 1.50 s) vẫn hợp lệ
    at_limit = core.step(now_sec=1.50)
    assert at_limit.reason == REASON_OK
    assert at_limit.vx > 0.40

    # Quá 0.50 s (t = 1.51 s) -> Watchdog cắt ngay về (0.0, 0.0), không trượt tiếp!
    expired = core.step(now_sec=1.51)
    assert expired.timed_out is True
    assert expired.reason == REASON_CMD_TIMEOUT
    assert expired.vx == 0.0
    assert expired.wz == 0.0
    assert core.current_vx == 0.0 and core.current_wz == 0.0

    # Khi có lệnh mới trở lại tại t = 2.00 s, tàu phải tăng tốc mềm từ 0.0 (không vọt lại vận tốc cũ)
    core.update_cmd_vel(0.60, 0.50, now_sec=2.00)
    resumed = core.step(now_sec=2.00, dt_override=0.05)
    assert resumed.reason == REASON_OK
    assert math.isclose(resumed.vx, 0.10, abs_tol=1.0e-9)


def test_emergency_zeroing_on_disconnect_non_guided_and_hold_stop() -> None:
    core = _make_active_core(ax_max=4.0, az_max=4.0)
    core.update_cmd_vel(0.75, 0.80, now_sec=0.0)
    r_run = core.step(now_sec=0.25, dt_override=0.25)
    assert math.isclose(r_run.vx, 0.75, abs_tol=1.0e-9)

    # 1. Người lái gạt RC sang MANUAL hoặc RTL -> Cắt vận tốc về 0 tức thời
    core.update_fcu_state(connected=True, armed=True, mode="RTL", guided=True)
    assert core.current_vx == 0.0 and core.current_wz == 0.0
    core.update_cmd_vel(0.75, 0.80, now_sec=0.30)
    r_not_guided = core.step(now_sec=0.30, dt_override=0.05)
    assert r_not_guided.reason == REASON_NOT_GUIDED
    assert r_not_guided.emergency_zeroed is True
    assert r_not_guided.vx == 0.0 and r_not_guided.wz == 0.0

    # 2. Vào lại GUIDED -> tăng tốc mềm từ 0
    core.update_fcu_state(connected=True, armed=True, mode="GUIDED", guided=True)
    r_back = core.step(now_sec=0.35, dt_override=0.05)
    assert r_back.reason == REASON_OK
    assert math.isclose(r_back.vx, 0.20, abs_tol=1.0e-9)

    # 3. Mất kết nối cáp MAVLink -> Cắt vận tốc về 0 tức thời
    core.update_fcu_state(connected=False, armed=True, mode="GUIDED", guided=True)
    r_disc = core.step(now_sec=0.40, dt_override=0.05)
    assert r_disc.reason == REASON_FCU_DISCONNECTED
    assert r_disc.emergency_zeroed is True
    assert r_disc.vx == 0.0 and r_disc.wz == 0.0

    # 4. Chốt dừng khẩn cấp HOLD_STOP khóa cứng vận tốc = 0 cho tới khi gọi clear_hold_stop()
    core.update_fcu_state(connected=True, armed=True, mode="GUIDED", guided=True)
    hold_res = core.trigger_hold_stop()
    assert hold_res.reason == REASON_HOLD_STOP
    assert hold_res.vx == 0.0 and hold_res.wz == 0.0

    core.update_cmd_vel(0.60, 0.40, now_sec=0.50)
    while_latched = core.step(now_sec=0.50, dt_override=0.05)
    assert while_latched.reason == REASON_HOLD_STOP
    assert while_latched.vx == 0.0 and while_latched.wz == 0.0

    core.clear_hold_stop()
    unlatched = core.step(now_sec=0.55, dt_override=0.05)
    assert unlatched.reason == REASON_OK
    assert math.isclose(unlatched.vx, 0.20, abs_tol=1.0e-9)


def test_status_json_and_zero_numpy_dependency() -> None:
    core = _make_active_core()
    core.update_cmd_vel(0.50, -0.25, now_sec=1.0)
    core.step(now_sec=1.0, dt_override=0.05)
    payload = json.loads(
        core.build_status_json(mavros_msgs_available=False, odom_rx_count=42, imu_rx_count=108)
    )
    assert payload["connected"] is True
    assert payload["guided"] is True
    assert payload["mode"] == "GUIDED"
    assert payload["active_reason"] == REASON_OK
    assert payload["odom_rx_count"] == 42
    assert payload["imu_rx_count"] == 108

    # Đảm bảo pixhawk_mavlink_bridge_node.py không import numpy
    src_path = PKG_ROOT / "usv_navigation" / "pixhawk_mavlink_bridge_node.py"
    tree = ast.parse(src_path.read_text(encoding="utf-8"), filename=str(src_path))
    imported_modules = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                imported_modules.add(alias.name.split(".")[0])
        elif isinstance(node, ast.ImportFrom) and node.module:
            imported_modules.add(node.module.split(".")[0])
    assert "numpy" not in imported_modules


def test_mavros_pixhawk6c_yaml_validity() -> None:
    yaml_path = PKG_ROOT / "config" / "mavros_pixhawk6c.yaml"
    assert yaml_path.is_file()
    data = yaml.safe_load(yaml_path.read_text(encoding="utf-8"))
    assert isinstance(data, dict)

    mavros_params = data["mavros"]["ros__parameters"]
    assert mavros_params["tgt_system"] == 1
    assert mavros_params["tgt_component"] == 1
    assert mavros_params["fcu_protocol"] == "v2.0"

    expected_plugins = {
        "sys_status",
        "sys_time",
        "command",
        "param",
        "imu",
        "local_position",
        "global_position",
        "setpoint_velocity",
    }
    allowlist = set(mavros_params["plugin_allowlist"])
    assert expected_plugins.issubset(allowlist)

    # Kiểm tra cấu hình TF odom -> base_link của local_position và BODY_NED của setpoint_velocity
    for lp_params in (
        mavros_params["local_position"],
        data["/mavros/local_position"]["ros__parameters"],
    ):
        assert lp_params["frame_id"] == "odom"
        assert lp_params["child_frame_id"] == "base_link"
        assert lp_params["tf"]["send"] is True
        assert lp_params["tf"]["frame_id"] == "odom"
        assert lp_params["tf"]["child_frame_id"] == "base_link"

    assert data["/mavros/setpoint_velocity"]["ros__parameters"]["mav_frame"] == "BODY_NED"
    assert data["/mavros/global_position"]["ros__parameters"]["tf"]["send"] is False

    bridge_params = data["pixhawk_mavlink_bridge"]["ros__parameters"]
    assert bridge_params["auto_arm"] is False
    assert bridge_params["auto_guided"] is False
    assert math.isclose(bridge_params["vx_min"], -0.35, abs_tol=1.0e-9)
    assert math.isclose(bridge_params["vx_max"], 0.80, abs_tol=1.0e-9)
    assert math.isclose(bridge_params["wz_max"], 1.00, abs_tol=1.0e-9)
    assert math.isclose(bridge_params["cmd_timeout_sec"], 0.50, abs_tol=1.0e-9)
    assert math.isclose(bridge_params["stream_rate_hz"], 20.0, abs_tol=1.0e-9)


def test_usv_pixhawk_real_launch_and_package_metadata() -> None:
    launch_path = PKG_ROOT / "launch" / "usv_pixhawk_real.launch.py"
    assert launch_path.is_file()
    launch_src = launch_path.read_text(encoding="utf-8")
    tree = ast.parse(launch_src, filename=str(launch_path))

    func_names = {n.name for n in tree.body if isinstance(n, ast.FunctionDef)}
    assert "generate_launch_description" in func_names

    # Trích xuất DeclareLaunchArgument và Node từ AST để kiểm chứng không cần source ROS 2
    declared_args: dict[str, str] = {}
    node_packages: set[str] = set()
    node_executables: set[str] = set()

    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Name):
            if node.func.id == "DeclareLaunchArgument" and node.args:
                arg_1 = node.args[0]
                if isinstance(arg_1, ast.Constant) and isinstance(arg_1.value, str):
                    default_str = ""
                    for kw in node.keywords:
                        if kw.arg == "default_value" and isinstance(kw.value, ast.Constant):
                            default_str = str(kw.value.value)
                    declared_args[arg_1.value] = default_str
            elif node.func.id == "Node":
                for kw in node.keywords:
                    if kw.arg == "package" and isinstance(kw.value, ast.Constant):
                        node_packages.add(str(kw.value.value))
                    elif kw.arg == "executable" and isinstance(kw.value, ast.Constant):
                        node_executables.add(str(kw.value.value))

    assert declared_args["fcu_url"] == "/dev/ttyACM0:921600"
    assert declared_args["gcs_url"] == ""
    assert declared_args["use_sim_time"] == "false"
    assert declared_args["enable_nav2"] == "true"
    assert declared_args["enable_mission"] == "true"
    assert declared_args["controller_mode"] == "mppi"
    assert declared_args["enable_camera_bridge"] == "true"
    assert declared_args["pan_serial_port"] == "/dev/ttyUSB0"
    assert declared_args["auto_guided"] == "false"

    # Kiểm chứng các node bắt buộc và tuyệt đối không chứa robot_localization / thruster_mixer
    assert {
        "mavros_node",
        "static_transform_publisher",
        "pixhawk_mavlink_bridge",
        "camera_pan_bridge",
        "guidance_node",
    }.issubset(node_executables)
    assert {
        "controller_server",
        "planner_server",
        "behavior_server",
        "bt_navigator",
        "lifecycle_manager",
        "mission_manager",
    }.issubset(node_executables)
    assert "robot_localization" not in node_packages
    assert "thruster_mixer" not in node_executables
    assert "'0.14'" in launch_src and "'0.163'" in launch_src
    assert "/cmd_vel_mppi_unused" in launch_src

    # Kiểm chứng usv_nav_sim.launch.py cũng tích hợp controller_mode & tránh xung đột /cmd_vel
    sim_launch_path = PKG_ROOT / "launch" / "usv_nav_sim.launch.py"
    sim_launch_src = sim_launch_path.read_text(encoding="utf-8")
    sim_tree = ast.parse(sim_launch_src, filename=str(sim_launch_path))
    sim_funcs = {n.name for n in sim_tree.body if isinstance(n, ast.FunctionDef)}
    assert "generate_launch_description" in sim_funcs
    assert "'controller_mode'" in sim_launch_src
    assert "'ilos_mrpp'" in sim_launch_src
    assert "/cmd_vel_mppi_unused" in sim_launch_src
    assert "'guidance_node'" in sim_launch_src

    # Kiểm chứng package.xml và setup.py
    pkg_xml_root = ET.parse(PKG_ROOT / "package.xml").getroot()
    depends = {el.text for el in pkg_xml_root.findall("depend") if el.text}
    exec_depends = {el.text for el in pkg_xml_root.findall("exec_depend") if el.text}
    assert "std_srvs" in depends
    assert {"mavros", "mavros_msgs", "python3-serial"}.issubset(exec_depends)

    setup_src = (PKG_ROOT / "setup.py").read_text(encoding="utf-8")
    assert "pixhawk_mavlink_bridge = usv_navigation.pixhawk_mavlink_bridge_node:main" in setup_src
    assert "camera_pan_bridge = usv_navigation.camera_pan_bridge_node:main" in setup_src
    assert "guidance_node = usv_navigation.guidance_node:main" in setup_src
