"""Unit tests cho bảng điều khiển & bản đồ web USV (gps_web_map_node.py)."""

from __future__ import annotations

from http.server import ThreadingHTTPServer
import json
import threading
import urllib.request

from types import SimpleNamespace

from usv_navigation.gps_web_map_node import GpsWebMapNode, TrackerState, make_handler


def test_web_dashboard_state_and_control_endpoints() -> None:
    shared = TrackerState()
    shared.cpu_temp_c = 62.5
    shared.pan_deg = -15.0
    shared.ai_status = "RUNNING (2 rác)"
    actions: list[str] = []

    def on_cmd(action: str):
        actions.append(action)
        return True, f"OK:{action}"

    srv = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(shared, cmd_callback=on_cmd))
    port = srv.server_address[1]
    th = threading.Thread(target=srv.serve_forever, daemon=True)
    th.start()
    try:
        # 1. HTML page has 3 one-click control buttons + on-demand Camera AI panel
        with urllib.request.urlopen(f"http://127.0.0.1:{port}/", timeout=2) as r:
            html = r.read().decode("utf-8")
            assert r.status == 200
            assert "sendCmd('start')" in html
            assert "sendCmd('rc')" in html
            assert "sendCmd('estop')" in html
            assert "toggleCam()" in html
            assert "/stream.mjpg" in html

        # 2. /api/state exposes extended HUD fields + camera_stream_port
        with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/state", timeout=2) as r:
            st = json.loads(r.read().decode("utf-8"))
            assert st["cpu_temp_c"] == 62.5
            assert st["pan_deg"] == -15.0
            assert st["ai_status"] == "RUNNING (2 rác)"
            assert st["estop"] is False
            assert st["camera_stream_port"] == 8089

        # 3. POST /api/cmd/{start,rc,estop}
        for act in ("start", "rc", "estop"):
            req = urllib.request.Request(f"http://127.0.0.1:{port}/api/cmd/{act}", method="POST")
            with urllib.request.urlopen(req, timeout=2) as r:
                res = json.loads(r.read().decode("utf-8"))
                assert r.status == 200
                assert res["ok"] is True
                assert res["message"] == f"OK:{act}"

        assert actions == ["start", "rc", "estop"]
    finally:
        srv.shutdown()
        srv.server_close()


def test_web_bridge_emergency_stop_and_env_class_filtering() -> None:
    dummy = SimpleNamespace(shared=TrackerState())
    GpsWebMapNode._on_bridge(
        dummy,
        SimpleNamespace(data=json.dumps({"armed_req": False, "emergency_stop": True})),
    )
    assert dummy.shared.estop is True
    assert dummy.shared.armed is False

    # 1 trash + 2 obstacles -> must report "1 rác", not "3 rác"
    env_ok = SimpleNamespace(
        system_status=1,
        person_alert=False,
        objects=[
            SimpleNamespace(class_id=0),
            SimpleNamespace(class_id=1),
            SimpleNamespace(class_id=1),
        ],
    )
    GpsWebMapNode._on_env(dummy, env_ok)
    assert dummy.shared.ai_status == "RUNNING (1 rác)"

    env_person = SimpleNamespace(
        system_status=1,
        person_alert=True,
        objects=[SimpleNamespace(class_id=2)],
    )
    GpsWebMapNode._on_env(dummy, env_person)
    assert dummy.shared.ai_status == "RUNNING (CẢNH BÁO NGƯỜI!)"
