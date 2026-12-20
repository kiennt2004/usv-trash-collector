"""Kiểm tra cú pháp & thực thi `generate_launch_description()` cho tất cả file launch."""

from __future__ import annotations

import importlib.util
from pathlib import Path
import sys
import types
from typing import Any, Dict

PKG_ROOT = Path(__file__).resolve().parent.parent
LAUNCH_DIR = PKG_ROOT / "launch"


def _ensure_launch_stubs(monkeypatch: Any) -> Dict[str, Any]:
    """Cài stub nhẹ cho `ament_index_python`, `launch`, `launch_ros` khi chạy ngoài ROS 2."""
    captured_nodes: list[dict[str, Any]] = []

    if "ament_index_python.packages" not in sys.modules:
        ament_mod = types.ModuleType("ament_index_python")
        ament_pkg = types.ModuleType("ament_index_python.packages")

        class PackageNotFoundError(Exception):
            pass

        def get_package_share_directory(pkg_name: str) -> str:
            if pkg_name == "usv_navigation":
                return str(PKG_ROOT)
            return str(PKG_ROOT.parent / pkg_name)

        ament_pkg.PackageNotFoundError = PackageNotFoundError  # type: ignore[attr-defined]
        ament_pkg.get_package_share_directory = get_package_share_directory  # type: ignore[attr-defined]
        monkeypatch.setitem(sys.modules, "ament_index_python", ament_mod)
        monkeypatch.setitem(sys.modules, "ament_index_python.packages", ament_pkg)

    if "launch" not in sys.modules:
        launch_mod = types.ModuleType("launch")
        launch_actions = types.ModuleType("launch.actions")
        launch_conds = types.ModuleType("launch.conditions")
        launch_sources = types.ModuleType("launch.launch_description_sources")
        launch_subs = types.ModuleType("launch.substitutions")
        launch_ros = types.ModuleType("launch_ros")
        launch_ros_actions = types.ModuleType("launch_ros.actions")

        class _BaseObj:
            def __init__(self, *args: Any, **kwargs: Any) -> None:
                self.args = args
                self.kwargs = kwargs

        class LaunchDescription(_BaseObj):
            def __init__(self, entities: Any = None) -> None:
                super().__init__(entities=entities)
                self.entities = list(entities or [])

        class Node(_BaseObj):
            def __init__(self, **kwargs: Any) -> None:
                super().__init__(**kwargs)
                captured_nodes.append(kwargs)

        for name in (
            "DeclareLaunchArgument",
            "IncludeLaunchDescription",
            "SetEnvironmentVariable",
            "TimerAction",
        ):
            setattr(launch_actions, name, type(name, (_BaseObj,), {}))

        launch_conds.IfCondition = type("IfCondition", (_BaseObj,), {})  # type: ignore[attr-defined]
        launch_sources.PythonLaunchDescriptionSource = type(  # type: ignore[attr-defined]
            "PythonLaunchDescriptionSource", (_BaseObj,), {}
        )
        launch_subs.LaunchConfiguration = type("LaunchConfiguration", (_BaseObj,), {})  # type: ignore[attr-defined]
        launch_subs.PythonExpression = type("PythonExpression", (_BaseObj,), {})  # type: ignore[attr-defined]
        launch_mod.LaunchDescription = LaunchDescription  # type: ignore[attr-defined]
        launch_ros_actions.Node = Node  # type: ignore[attr-defined]

        monkeypatch.setitem(sys.modules, "launch", launch_mod)
        monkeypatch.setitem(sys.modules, "launch.actions", launch_actions)
        monkeypatch.setitem(sys.modules, "launch.conditions", launch_conds)
        monkeypatch.setitem(sys.modules, "launch.launch_description_sources", launch_sources)
        monkeypatch.setitem(sys.modules, "launch.substitutions", launch_subs)
        monkeypatch.setitem(sys.modules, "launch_ros", launch_ros)
        monkeypatch.setitem(sys.modules, "launch_ros.actions", launch_ros_actions)

    return {"nodes": captured_nodes}


def _load_launch_module(path: Path, mod_name: str) -> Any:
    spec = importlib.util.spec_from_file_location(mod_name, path)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_generate_launch_descriptions_without_name_errors(monkeypatch: Any) -> None:
    """Thực thi `generate_launch_description()` cho cả sim & real để chặn lỗi NameError."""
    info = _ensure_launch_stubs(monkeypatch)

    for launch_file in sorted(LAUNCH_DIR.glob("*.launch.py")):
        info["nodes"].clear()
        mod = _load_launch_module(launch_file, f"_test_{launch_file.stem}")
        ld = mod.generate_launch_description()
        assert ld is not None

        nodes_by_name = {n.get("name"): n for n in info["nodes"]}
        assert "reverse_gate" in nodes_by_name

        rev_params = {}
        for p in nodes_by_name["reverse_gate"].get("parameters", []):
            if isinstance(p, dict):
                rev_params.update(p)

        if launch_file.name == "usv_nav_sim.launch.py":
            assert rev_params.get("auto_on_start") is True
            assert "use_sim_time" in rev_params
            assert ("cmd_vel", "/cmd_vel_nav") in nodes_by_name["behavior_server"].get("remappings", [])
        elif launch_file.name == "usv_stm32_real.launch.py":
            assert rev_params.get("auto_on_start") is False
            assert ("cmd_vel", "/cmd_vel_nav") in nodes_by_name["behavior_server"].get("remappings", [])
