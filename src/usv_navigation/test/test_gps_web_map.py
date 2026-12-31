"""Unit tests cho bảng điều khiển & bản đồ web USV (gps_web_map_node.py)."""

from __future__ import annotations

from http.server import ThreadingHTTPServer
import json
import threading
import urllib.request

from usv_navigation.gps_web_map_node import TrackerState, make_handler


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
