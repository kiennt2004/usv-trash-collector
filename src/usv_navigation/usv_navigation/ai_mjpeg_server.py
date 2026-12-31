#!/usr/bin/env python3
"""
Máy chủ MJPEG on-demand siêu nhẹ để xem trực tiếp Camera AI (box rác, mặt nạ nước, đường bờ, radar FLU).

Nguyên tắc thiết kế (an toàn cho Raspberry Pi 5 + ROS 2 GNC):
  - 0 client mở trình duyệt = 0% chi phí CPU (không copy ảnh, không gọi draw_usv_overlay, không nén JPEG).
  - Khi có >= 1 người xem: luồng suy luận AI chỉ copy 1 khung hình (~0.3 ms) vào bộ đệm 1 khe rồi trả về ngay,
    KHÔNG chặn callback phát `/usv/env_state`.
  - Việc vẽ overlay và nén JPEG chạy trên luồng HTTP nền và được cache theo `seq` (nhiều tab/điện thoại cùng
    xem vẫn chỉ vẽ & nén đúng 1 lần cho mỗi khung hình AI).
"""

from __future__ import annotations

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import threading
import time
from typing import Any, Callable, Optional, Tuple

try:
    import cv2  # type: ignore[import-not-found]
    import numpy as np  # type: ignore[import-not-found]

    CV2_AVAILABLE = True
except ImportError:  # pragma: no cover
    cv2 = None  # type: ignore[assignment]
    np = None  # type: ignore[assignment]
    CV2_AVAILABLE = False

STANDALONE_HTML = r"""<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>USV Camera AI Live</title>
<style>
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body { background: #0b1220; color: #e2e8f0; font-family: system-ui, -apple-system, sans-serif; min-height: 100dvh; display: flex; flex-direction: column; }
  header { display: flex; align-items: center; justify-content: space-between; padding: 10px 14px; background: #0f172a; border-bottom: 1px solid #1e293b; gap: 8px; flex-wrap: wrap; }
  .title { font-weight: 700; font-size: 14px; color: #38bdf8; }
  .actions { display: flex; gap: 8px; }
  a.btn, button { background: #1e293b; color: #e2e8f0; border: 1px solid #334155; padding: 6px 10px; border-radius: 7px; font-size: 12px; font-weight: 600; text-decoration: none; cursor: pointer; }
  a.btn:hover, button:hover { background: #334155; }
  main { flex: 1; display: flex; align-items: center; justify-content: center; padding: 12px; }
  img { max-width: 100%; max-height: calc(100dvh - 76px); border-radius: 10px; border: 1px solid #334155; background: #020617; }
</style>
</head>
<body>
<header>
  <span class="title">📷 USV Camera AI Live (MJPEG On-Demand)</span>
  <div class="actions">
    <a class="btn" href="/snapshot.jpg" download="usv_camera_ai.jpg">📸 Lưu ảnh</a>
    <a class="btn" id="backMap" href="#">🗺️ Về bản đồ :8088</a>
  </div>
</header>
<main>
  <img src="/stream.mjpg" alt="USV Camera AI Live Stream">
</main>
<script>
  document.getElementById('backMap').href = 'http://' + window.location.hostname + ':8088/';
</script>
</body>
</html>
"""


class _ReuseThreadingHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True


def _fallback_overlay(frame_bgr: Any, state: Any) -> Any:
    """Bộ vẽ dự phòng gọn nhẹ nếu usv_env_pipeline không có draw_usv_overlay."""
    if not CV2_AVAILABLE or frame_bgr is None:
        return frame_bgr
    vis = frame_bgr.copy()
    h, w = vis.shape[:2]

    seg = getattr(state, "seg_result", None)
    if seg is not None:
        water_mask = getattr(seg, "water_mask", None)
        shore_mask = getattr(seg, "shore_mask", None)
        if water_mask is not None and shore_mask is not None:
            tint = np.zeros_like(vis)
            tint[water_mask == 1] = (200, 140, 0)
            tint[shore_mask == 1] = (40, 40, 220)
            vis = cv2.addWeighted(vis, 0.74, tint, 0.26, 0.0)

    for obj in getattr(state, "objects", []) or []:
        bbox = getattr(obj, "bbox", None)
        if not bbox or len(bbox) != 4:
            continue
        x1, y1, x2, y2 = [int(v) for v in bbox]
        cid = int(getattr(obj, "class_id", 0))
        col = (0, 0, 255) if cid == 2 else ((0, 140, 255) if cid == 1 else (40, 225, 90))
        cv2.rectangle(vis, (x1, y1), (x2, y2), col, 2)
        lbl = f"#{getattr(obj, 'track_id', -1)} c={cid} {float(getattr(obj, 'confidence', 0.0)):.2f}"
        if getattr(obj, "range_valid", False):
            lbl += f" x={float(getattr(obj, 'x_m', 0.0)):.2f}m y={float(getattr(obj, 'y_m', 0.0)):+.2f}m"
        cv2.putText(
            vis, lbl, (max(4, x1), max(16, y1 - 6)),
            cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1, cv2.LINE_AA,
        )

    st_names = {0: "READY", 1: "RUNNING", 2: "DEGRADED", 3: "FAULT"}
    st = st_names.get(int(getattr(state, "system_status", -1)), "?")
    fps = float(getattr(state, "fps", 0.0))
    cv2.putText(
        vis, f"/usv/env_state | {st} | {fps:.1f} FPS | obj={len(getattr(state, 'objects', []) or [])}",
        (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 230, 255), 2, cv2.LINE_AA,
    )
    return vis


def _draw_status_badge(vis: Any, note: str) -> Any:
    if not CV2_AVAILABLE or not note or vis is None:
        return vis
    h, w = vis.shape[:2]
    font = cv2.FONT_HERSHEY_SIMPLEX
    (tw, th), _ = cv2.getTextSize(note, font, 0.45, 1)
    y2 = h - 10
    y1 = max(0, y2 - th - 10)
    x1 = 10
    x2 = min(w - 10, x1 + tw + 14)
    is_warn = "WARN" in note or "STALE" in note or "FAULT" in note
    bg = (25, 35, 175) if is_warn else (20, 60, 35)
    cv2.rectangle(vis, (x1, y1), (x2, y2), bg, -1)
    cv2.putText(vis, note, (x1 + 7, y2 - 5), font, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
    return vis


def _default_jpeg_encode(image_bgr: Any, quality: int) -> Optional[bytes]:
    if not CV2_AVAILABLE or image_bgr is None:
        return None
    ok, buf = cv2.imencode(".jpg", image_bgr, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
    return buf.tobytes() if ok else None


class MjpegPreviewServer:
    """Máy chủ HTTP MJPEG chỉ xử lý vẽ & nén JPEG khi có trình duyệt đang kết nối."""

    def __init__(
        self,
        host: str = "0.0.0.0",
        port: int = 8089,
        jpeg_quality: int = 68,
        max_fps: float = 10.0,
        draw_fn: Optional[Callable[[Any, Any], Any]] = None,
        encode_fn: Optional[Callable[[Any, int], Optional[bytes]]] = None,
    ) -> None:
        self.host = host
        self.port = int(port)
        self.jpeg_quality = max(20, min(95, int(jpeg_quality)))
        self.min_interval_s = 1.0 / max(0.5, float(max_fps))
        self.draw_fn = draw_fn
        self.encode_fn = encode_fn or _default_jpeg_encode

        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._render_lock = threading.Lock()
        self._stop_event = threading.Event()

        self._clients: int = 0
        self._snapshot_waiters: int = 0
        self._seq: int = 0
        self._latest: Optional[Tuple[int, Any, Any, str, float]] = None
        self._cached_seq: int = -1
        self._cached_jpeg: Optional[bytes] = None
        self._frames_rendered: int = 0
        self._last_submit_ts: float = 0.0
        self._fps_smooth: float = 0.0

        self._server: Optional[_ReuseThreadingHTTPServer] = None
        self._thread: Optional[threading.Thread] = None

    @property
    def active_clients(self) -> int:
        return self._clients

    @property
    def bound_port(self) -> int:
        if self._server is not None:
            return int(self._server.server_address[1])
        return self.port

    def has_clients(self) -> bool:
        """Kiểm tra siêu nhanh (<1 us): chỉ trả True khi có người đang xem hoặc chụp ảnh."""
        return (self._clients > 0) or (self._snapshot_waiters > 0)

    def submit(self, frame_bgr: Any, state: Any = None, status_note: str = "") -> bool:
        """Nạp khung hình mới từ luồng AI. Trả False và bỏ qua ngay nếu không có ai xem."""
        if not self.has_clients() or frame_bgr is None:
            return False
        frame_copy = frame_bgr.copy() if hasattr(frame_bgr, "copy") else frame_bgr
        now = time.monotonic()
        with self._cond:
            if self._last_submit_ts > 0.0:
                dt = now - self._last_submit_ts
                if dt > 1e-3:
                    inst_fps = 1.0 / dt
                    self._fps_smooth = inst_fps if self._fps_smooth <= 0.0 else (0.75 * self._fps_smooth + 0.25 * inst_fps)
            self._last_submit_ts = now
            self._seq += 1
            self._latest = (self._seq, frame_copy, state, status_note, now)
            self._cond.notify_all()
        return True

    def status_dict(self) -> dict[str, Any]:
        with self._lock:
            return {
                "ok": True,
                "clients": self._clients,
                "seq": self._seq,
                "frames_rendered": self._frames_rendered,
                "fps_stream": round(self._fps_smooth, 2),
                "port": self.bound_port,
            }

    def _make_placeholder(self, text: str = "Dang cho khung hinh Camera AI...") -> Optional[bytes]:
        if CV2_AVAILABLE and np is not None:
            canvas = np.full((360, 640, 3), (28, 18, 11), dtype=np.uint8)
            cv2.putText(
                canvas, "USV CAMERA AI LIVE", (185, 160),
                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (248, 189, 56), 2, cv2.LINE_AA,
            )
            cv2.putText(
                canvas, text, (130, 205),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (226, 232, 240), 1, cv2.LINE_AA,
            )
            return self.encode_fn(canvas, self.jpeg_quality)
        return self.encode_fn(None, self.jpeg_quality)

    def _render_latest(self, last_seq: int, wait_timeout: float) -> Tuple[int, Optional[bytes]]:
        with self._cond:
            if (self._latest is None or self._seq == last_seq) and not self._stop_event.is_set():
                self._cond.wait(timeout=wait_timeout)
            item = self._latest
        if item is None:
            return last_seq, None

        seq, frame, state, note, _ = item
        with self._render_lock:
            if self._cached_seq == seq and self._cached_jpeg is not None:
                return seq, self._cached_jpeg
            vis = frame
            if state is not None:
                if self.draw_fn is not None:
                    try:
                        vis = self.draw_fn(frame, state)
                    except Exception:  # noqa: BLE001
                        vis = _fallback_overlay(frame, state)
                else:
                    vis = _fallback_overlay(frame, state)
            if note:
                vis = _draw_status_badge(vis, note)
            jpeg = self.encode_fn(vis, self.jpeg_quality)
            if jpeg is not None:
                self._cached_seq = seq
                self._cached_jpeg = jpeg
                with self._lock:
                    self._frames_rendered += 1
            return seq, jpeg

    def get_snapshot(self, wait_timeout: float = 1.5) -> Optional[bytes]:
        with self._lock:
            if self._cached_jpeg is not None and (time.monotonic() - self._last_submit_ts) < 2.0:
                return self._cached_jpeg
            self._snapshot_waiters += 1
            prev_seq = self._seq
        try:
            _, jpeg = self._render_latest(prev_seq, wait_timeout=wait_timeout)
            return jpeg if jpeg is not None else self._make_placeholder()
        finally:
            with self._lock:
                self._snapshot_waiters = max(0, self._snapshot_waiters - 1)

    def _make_handler(self):
        srv = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, fmt: str, *args: Any) -> None:  # noqa: ARG002
                return

            def _send_bytes(self, code: int, body: bytes, ctype: str, extra: Optional[dict[str, str]] = None) -> None:
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Access-Control-Allow-Origin", "*")
                self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
                if extra:
                    for k, v in extra.items():
                        self.send_header(k, v)
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self) -> None:
                path = self.path.split("?", 1)[0]
                if path in ("/", "/index.html"):
                    self._send_bytes(200, STANDALONE_HTML.encode("utf-8"), "text/html; charset=utf-8")
                elif path == "/status":
                    body = json.dumps(srv.status_dict()).encode("utf-8")
                    self._send_bytes(200, body, "application/json")
                elif path == "/snapshot.jpg":
                    jpeg = srv.get_snapshot(wait_timeout=1.5)
                    if jpeg is None:
                        self._send_bytes(503, b"No frame available", "text/plain")
                    else:
                        self._send_bytes(200, jpeg, "image/jpeg")
                elif path == "/stream.mjpg":
                    self._serve_mjpeg()
                else:
                    self._send_bytes(404, b"Not found", "text/plain")

            def _serve_mjpeg(self) -> None:
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store, no-cache, must-revalidate, pre-check=0, post-check=0, max-age=0")
                self.send_header("Pragma", "no-cache")
                self.send_header("Access-Control-Allow-Origin", "*")
                self.end_headers()

                with srv._lock:
                    srv._clients += 1
                last_seq = 0
                sent_any = False
                last_sent_ts = 0.0
                try:
                    while not srv._stop_event.is_set():
                        seq, jpeg = srv._render_latest(last_seq, wait_timeout=0.5 if not sent_any else 1.0)
                        if jpeg is None:
                            if not sent_any:
                                placeholder = srv._make_placeholder()
                                if placeholder:
                                    self._write_part(placeholder)
                                    sent_any = True
                            continue
                        last_seq = seq
                        now = time.monotonic()
                        sleep_s = srv.min_interval_s - (now - last_sent_ts)
                        if sleep_s > 0.0:
                            time.sleep(min(sleep_s, 0.2))
                        self._write_part(jpeg)
                        sent_any = True
                        last_sent_ts = time.monotonic()
                except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
                    pass
                finally:
                    with srv._lock:
                        srv._clients = max(0, srv._clients - 1)

            def _write_part(self, jpeg: bytes) -> None:
                header = (
                    b"--frame\r\n"
                    b"Content-Type: image/jpeg\r\n"
                    + f"Content-Length: {len(jpeg)}\r\n\r\n".encode("ascii")
                )
                self.wfile.write(header)
                self.wfile.write(jpeg)
                self.wfile.write(b"\r\n")
                self.wfile.flush()

        return Handler

    def start(self) -> bool:
        """Khởi động HTTP server nền. Trả False nếu bận cổng (không làm dừng node AI)."""
        if self._server is not None:
            return True
        self._stop_event.clear()
        try:
            self._server = _ReuseThreadingHTTPServer((self.host, self.port), self._make_handler())
        except OSError:
            return False
        self._thread = threading.Thread(target=self._server.serve_forever, daemon=True, name="mjpeg-preview")
        self._thread.start()
        return True

    def stop(self) -> None:
        self._stop_event.set()
        with self._cond:
            self._cond.notify_all()
        if self._server is not None:
            try:
                self._server.shutdown()
                self._server.server_close()
            except Exception:  # noqa: BLE001
                pass
            self._server = None
        if self._thread is not None:
            self._thread.join(timeout=1.5)
            self._thread = None


def install_pipeline_hook(
    pipeline_cls: Any,
    server: MjpegPreviewServer,
    latency_warn_ms: float = 350.0,
) -> Callable[[], None]:
    """Gắn hook không xâm lấn vào USVEnvPipeline.process_frame để cấp khung hình cho preview."""
    orig_process = pipeline_cls.process_frame

    def _wrapped_process(self: Any, frame_bgr: Any, *args: Any, **kwargs: Any) -> Any:
        state = orig_process(self, frame_bgr, *args, **kwargs)
        if server.has_clients():
            try:
                det_ms = float(getattr(state, "det_ms", 0.0) or 0.0)
                seg_ms = float(getattr(state, "seg_ms", 0.0) or 0.0)
                total_ms = det_ms + seg_ms
                note = ""
                if total_ms > latency_warn_ms:
                    note = f"WARN: {total_ms:.0f}ms > {latency_warn_ms:.0f}ms (stale risk)"
                elif int(getattr(state, "system_status", 1)) == 2:
                    note = "NAV2: DEGRADED"
                elif int(getattr(state, "system_status", 1)) == 3:
                    note = "NAV2: FAULT"
                server.submit(frame_bgr, state, status_note=note)
            except Exception:  # noqa: BLE001
                pass
        return state

    pipeline_cls.process_frame = _wrapped_process

    def uninstall() -> None:
        pipeline_cls.process_frame = orig_process

    return uninstall
