"""Unit tests cho máy chủ MJPEG on-demand xem trực tiếp Camera AI (ai_mjpeg_server.py)."""

from __future__ import annotations

import json
import threading
import time
import urllib.request

from usv_navigation.ai_mjpeg_server import MjpegPreviewServer, install_pipeline_hook


class _DummyFrame:
    def __init__(self, tag: str) -> None:
        self.tag = tag
        self.copied = False

    def copy(self) -> "_DummyFrame":
        c = _DummyFrame(self.tag)
        c.copied = True
        return c


class _DummyState:
    def __init__(self, det_ms: float = 40.0, seg_ms: float = 20.0, status: int = 1) -> None:
        self.det_ms = det_ms
        self.seg_ms = seg_ms
        self.system_status = status


class _DummyPipeline:
    def process_frame(self, frame_bgr, **_kwargs):
        return _DummyState()


def test_zero_cpu_overhead_when_no_clients() -> None:
    draw_calls = 0
    encode_calls = 0

    def draw_fn(frame, _state):
        nonlocal draw_calls
        draw_calls += 1
        return frame

    def encode_fn(img, _q):
        nonlocal encode_calls
        encode_calls += 1
        return b"\xff\xd8FAKEJPEG\xff\xd9" if img is not None else b"\xff\xd8EMPTY\xff\xd9"

    srv = MjpegPreviewServer(host="127.0.0.1", port=0, draw_fn=draw_fn, encode_fn=encode_fn)
    assert srv.start()
    try:
        assert not srv.has_clients()
        f = _DummyFrame("idle")
        assert srv.submit(f, _DummyState()) is False
        assert draw_calls == 0
        assert encode_calls == 0

        # /status reports 0 clients and 0 rendered frames
        with urllib.request.urlopen(f"http://127.0.0.1:{srv.bound_port}/status", timeout=2) as r:
            st = json.loads(r.read().decode("utf-8"))
            assert st["ok"] is True
            assert st["clients"] == 0
            assert st["frames_rendered"] == 0
    finally:
        srv.stop()


def test_mjpeg_stream_snapshot_and_pipeline_hook() -> None:
    draw_calls = 0

    def draw_fn(frame, _state):
        nonlocal draw_calls
        draw_calls += 1
        return frame

    def encode_fn(img, _q):
        tag = getattr(img, "tag", "placeholder")
        return f"JPEG:{tag}".encode("ascii")

    srv = MjpegPreviewServer(host="127.0.0.1", port=0, max_fps=30.0, draw_fn=draw_fn, encode_fn=encode_fn)
    assert srv.start()
    uninstall = install_pipeline_hook(_DummyPipeline, srv, latency_warn_ms=350.0)
    pipe = _DummyPipeline()
    try:
        # 1. Standalone HTML page
        with urllib.request.urlopen(f"http://127.0.0.1:{srv.bound_port}/", timeout=2) as r:
            html = r.read().decode("utf-8")
            assert r.status == 200
            assert "/stream.mjpg" in html
            assert "/snapshot.jpg" in html

        # 2. Stream activates clients -> hook forwards frame -> multipart frame delivered
        received = bytearray()

        def reader():
            with urllib.request.urlopen(f"http://127.0.0.1:{srv.bound_port}/stream.mjpg", timeout=3) as resp:
                while len(received) < 512:
                    chunk = resp.read(64)
                    if not chunk:
                        break
                    received.extend(chunk)
                    if b"JPEG:live1" in received:
                        break

        th = threading.Thread(target=reader, daemon=True)
        th.start()

        deadline = time.monotonic() + 2.0
        while not srv.has_clients() and time.monotonic() < deadline:
            time.sleep(0.02)
        assert srv.has_clients()

        pipe.process_frame(_DummyFrame("live1"))
        th.join(timeout=2.5)
        assert b"--frame" in received
        assert b"JPEG:live1" in received
        assert draw_calls >= 1

        # 3. After client disconnects, client count returns to 0
        deadline = time.monotonic() + 2.0
        while srv.active_clients != 0 and time.monotonic() < deadline:
            time.sleep(0.02)
        assert srv.active_clients == 0

        # 4. /snapshot.jpg serves cached latest JPEG immediately
        with urllib.request.urlopen(f"http://127.0.0.1:{srv.bound_port}/snapshot.jpg", timeout=2) as r:
            assert r.status == 200
            assert r.headers.get("Content-Type") == "image/jpeg"
            assert r.read() == b"JPEG:live1"
    finally:
        uninstall()
        srv.stop()
