#!/usr/bin/env python3
"""
Máy chủ bản đồ web trực quan theo dõi GPS thực tế của thuyền USV (thuần Python stdlib).

Mở trình duyệt trên laptop / điện thoại cùng mạng Wi-Fi:
    http://<IP_PI5>:8088   (mặc định http://192.168.100.11:8088)

Hiển thị:
  - Vị trí GPS thực thời trên bản đồ vệ tinh / đường phố (Leaflet + Esri / OSM).
  - Mũi tàu xoay đúng hướng yaw (từ IMU `/usv/imu/data` hoặc course GPS).
  - Vệt di chuyển (breadcrumb polyline), tổng quãng đường (m), vận tốc, số vệ tinh, HDOP.
  - Trạng thái nhiệm vụ (`mission_state`, `guidance_mode`, `ARMED/DISARMED`).
  - Nút xuất file `CSV`, `GeoJSON` (mở thẳng Google Earth / QGIS) và `Xóa vệt`.
  - Hoàn toàn không cần `flask`, `npm` hay `rosbridge_suite`.
"""

from __future__ import annotations

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import threading
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

try:
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Imu, NavSatFix
    from std_msgs.msg import String

    RCLPY_AVAILABLE = True
except ImportError:  # pragma: no cover
    rclpy = None  # type: ignore[assignment]
    Node = object  # type: ignore[assignment,misc]
    Imu = None  # type: ignore[assignment]
    NavSatFix = None  # type: ignore[assignment]
    String = None  # type: ignore[assignment]
    RCLPY_AVAILABLE = False

HTML_PAGE = r"""<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>USV Live GPS Tracker</title>
<link rel="stylesheet" href="https://unpkg.com/leaflet@1.9.4/dist/leaflet.css" />
<script src="https://unpkg.com/leaflet@1.9.4/dist/leaflet.js"></script>
<style>
  :root {
    --bg: #0b1220; --panel: rgba(15, 23, 42, 0.90); --border: #1e293b;
    --text: #e2e8f0; --muted: #94a3b8; --ok: #22c55e; --warn: #f59e0b; --bad: #ef4444;
    --accent: #38bdf8;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body { background: var(--bg); color: var(--text); font-family: system-ui, -apple-system, sans-serif; height: 100vh; display: flex; flex-direction: column; overflow: hidden; }
  header { display: flex; align-items: center; justify-content: space-between; padding: 10px 16px; background: #0f172a; border-bottom: 1px solid var(--border); gap: 12px; flex-wrap: wrap; }
  .title { font-size: 15px; font-weight: 700; display: flex; align-items: center; gap: 8px; }
  .badge { font-size: 11px; padding: 3px 8px; border-radius: 999px; font-weight: 700; background: #334155; }
  .badge.ok { background: rgba(34,197,94,0.2); color: #4ade80; border: 1px solid rgba(34,197,94,0.4); }
  .badge.bad { background: rgba(239,68,68,0.2); color: #f87171; border: 1px solid rgba(239,68,68,0.4); }
  .badge.warn { background: rgba(245,158,11,0.2); color: #fbbf24; border: 1px solid rgba(245,158,11,0.4); }
  .actions { display: flex; gap: 6px; flex-wrap: wrap; }
  button, a.btn { background: #1e293b; color: var(--text); border: 1px solid #334155; padding: 5px 10px; border-radius: 6px; font-size: 12px; cursor: pointer; text-decoration: none; font-weight: 600; }
  button:hover, a.btn:hover { background: #334155; }
  button.primary { background: #0284c7; border-color: #0369a1; }
  #main { flex: 1; position: relative; }
  #map { width: 100%; height: 100%; background: #0d1b2a; }
  #hud { position: absolute; top: 12px; left: 12px; z-index: 1000; width: 270px; background: var(--panel); border: 1px solid var(--border); border-radius: 10px; padding: 12px; backdrop-filter: blur(8px); font-size: 12px; box-shadow: 0 8px 24px rgba(0,0,0,0.45); }
  .row { display: flex; justify-content: space-between; padding: 3px 0; border-bottom: 1px solid rgba(148,163,184,0.12); }
  .row:last-child { border-bottom: none; }
  .lbl { color: var(--muted); }
  .val { font-family: ui-monospace, Consolas, monospace; font-weight: 600; text-align: right; }
  .boat-icon { width: 28px; height: 28px; display: flex; align-items: center; justify-content: center; }
</style>
</head>
<body>
<header>
  <div class="title">
    <span>USV Live GPS Tracker</span>
    <span id="fixBadge" class="badge bad">NO_FIX</span>
    <span id="armBadge" class="badge warn">DISARMED</span>
  </div>
  <div class="actions">
    <button id="btnFollow" class="primary" onclick="toggleFollow()">Bám tàu: BẬT</button>
    <button onclick="switchLayer()">Đổi lớp bản đồ</button>
    <a class="btn" href="/export.csv">Xuất CSV</a>
    <a class="btn" href="/export.geojson">Xuất GeoJSON</a>
    <button onclick="clearTrack()">Xóa vệt</button>
  </div>
</header>
<div id="main">
  <div id="map"></div>
  <div id="hud">
    <div class="row"><span class="lbl">Tọa độ (Lat, Lon)</span><span id="vLatLon" class="val">---</span></div>
    <div class="row"><span class="lbl">Vệ tinh / HDOP</span><span id="vSats" class="val">0 / ---</span></div>
    <div class="row"><span class="lbl">Vận tốc / Hướng</span><span id="vSpd" class="val">0.00 m/s / ---°</span></div>
    <div class="row"><span class="lbl">Quãng đường GPS</span><span id="vDist" class="val">0.0 m</span></div>
    <div class="row"><span class="lbl">Điểm đã ghi</span><span id="vPts" class="val">0</span></div>
    <div class="row"><span class="lbl">Trạng thái FSM</span><span id="vFsm" class="val">---</span></div>
    <div class="row"><span class="lbl">Guidance Mode</span><span id="vGmode" class="val">---</span></div>
    <div class="row"><span class="lbl">Cổng / Nguồn</span><span id="vPort" class="val">---</span></div>
  </div>
</div>
<script>
const osm = L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png', {maxZoom: 21, attribution: '© OSM'});
const sat = L.tileLayer('https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}', {maxZoom: 20, attribution: '© Esri'});
const map = L.map('map', {center: [21.0043, 105.8434], zoom: 18, layers: [sat]});
let useSat = true;
let follow = true;
let centeredOnce = false;

const trackLine = L.polyline([], {color: '#38bdf8', weight: 3.5, opacity: 0.9}).addTo(map);
const boatEl = (deg) => L.divIcon({
  className: 'boat-icon',
  html: `<svg width="28" height="28" viewBox="0 0 28 28" style="transform: rotate(${deg}deg)">
           <polygon points="14,2 23,24 14,19 5,24" fill="#f97316" stroke="#ffffff" stroke-width="2"/>
         </svg>`,
  iconSize: [28, 28], iconAnchor: [14, 14]
});
let boatMarker = null;

function switchLayer() {
  if (useSat) { map.removeLayer(sat); osm.addTo(map); }
  else { map.removeLayer(osm); sat.addTo(map); }
  useSat = !useSat;
}
function toggleFollow() {
  follow = !follow;
  document.getElementById('btnFollow').textContent = follow ? 'Bám tàu: BẬT' : 'Bám tàu: TẮT';
}
async function clearTrack() {
  await fetch('/clear', {method: 'POST'});
  trackLine.setLatLngs([]);
}
async function poll() {
  try {
    const res = await fetch('/api/state', {cache: 'no-store'});
    const d = await res.json();
    const gps = d.gps || {};
    const fixOk = !!gps.fix_ok && gps.lat != null && gps.lon != null;
    const fb = document.getElementById('fixBadge');
    fb.textContent = (gps.dry_run ? 'DRY-RUN ' : '') + (gps.fix_type || 'NO_FIX');
    fb.className = 'badge ' + (fixOk ? 'ok' : 'bad');

    const ab = document.getElementById('armBadge');
    ab.textContent = d.armed ? 'ARMED' : 'DISARMED';
    ab.className = 'badge ' + (d.armed ? 'ok' : 'warn');

    document.getElementById('vLatLon').textContent = fixOk ? `${gps.lat.toFixed(6)}, ${gps.lon.toFixed(6)}` : '---';
    document.getElementById('vSats').textContent = `${gps.sats ?? 0} / ${gps.hdop ?? '---'}`;
    const hdg = d.heading_deg != null ? d.heading_deg.toFixed(1) : (gps.course_deg != null ? gps.course_deg.toFixed(1) : '---');
    document.getElementById('vSpd').textContent = `${(gps.speed_mps ?? 0).toFixed(2)} m/s / ${hdg}°`;
    document.getElementById('vDist').textContent = `${(d.distance_m ?? 0).toFixed(1)} m`;
    document.getElementById('vPts').textContent = `${(d.track || []).length}`;
    document.getElementById('vFsm').textContent = d.mission_state || '---';
    document.getElementById('vGmode').textContent = d.guidance_mode || '---';
    document.getElementById('vPort').textContent = gps.port || '---';

    if (d.track && d.track.length) {
      trackLine.setLatLngs(d.track.map(p => [p[0], p[1]]));
    }
    if (fixOk) {
      const deg = d.heading_deg != null ? d.heading_deg : (gps.course_deg ?? 0);
      if (!boatMarker) boatMarker = L.marker([gps.lat, gps.lon], {icon: boatEl(deg)}).addTo(map);
      else { boatMarker.setLatLng([gps.lat, gps.lon]); boatMarker.setIcon(boatEl(deg)); }
      if (!centeredOnce || follow) {
        map.panTo([gps.lat, gps.lon], {animate: centeredOnce, duration: 0.4});
        centeredOnce = true;
      }
    }
  } catch (e) {}
}
setInterval(poll, 500);
poll();
</script>
</body>
</html>
"""


def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    r = 6371000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = math.sin(0.5 * dp) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(0.5 * dl) ** 2
    return 2.0 * r * math.atan2(math.sqrt(a), math.sqrt(max(0.0, 1.0 - a)))


class TrackerState:
    """Bộ nhớ chia sẻ thread-safe giữa ROS 2 spin thread và HTTP server."""

    def __init__(self, max_points: int = 5000) -> None:
        self.lock = threading.Lock()
        self.max_points = max_points
        self.gps: Dict[str, Any] = {"fix_ok": False, "fix_type": "NO_FIX"}
        self.track: List[Tuple[float, float, float]] = []  # (lat, lon, unix_ts)
        self.distance_m: float = 0.0
        self.heading_deg: Optional[float] = None
        self.mission_state: str = "---"
        self.guidance_mode: str = "---"
        self.armed: bool = False

    def append_fix(self, lat: float, lon: float, now_ts: float) -> None:
        with self.lock:
            if self.track:
                prev_lat, prev_lon, _ = self.track[-1]
                d = haversine_m(prev_lat, prev_lon, lat, lon)
                if d < 0.20:
                    return
                self.distance_m += d
            self.track.append((lat, lon, now_ts))
            if len(self.track) > self.max_points:
                self.track = self.track[-self.max_points:]

    def clear(self) -> None:
        with self.lock:
            self.track.clear()
            self.distance_m = 0.0

    def snapshot(self) -> Dict[str, Any]:
        with self.lock:
            return {
                "gps": dict(self.gps),
                "track": [[p[0], p[1]] for p in self.track],
                "distance_m": self.distance_m,
                "heading_deg": self.heading_deg,
                "mission_state": self.mission_state,
                "guidance_mode": self.guidance_mode,
                "armed": self.armed,
            }

    def to_csv(self) -> str:
        with self.lock:
            lines = ["timestamp_s,lat,lon"]
            for lat, lon, ts in self.track:
                lines.append(f"{ts:.3f},{lat:.7f},{lon:.7f}")
            return "\n".join(lines) + "\n"

    def to_geojson(self) -> str:
        with self.lock:
            coords = [[lon, lat] for lat, lon, _ in self.track]
        doc = {
            "type": "FeatureCollection",
            "features": [
                {
                    "type": "Feature",
                    "properties": {"name": "USV GPS Track"},
                    "geometry": {"type": "LineString", "coordinates": coords},
                }
            ],
        }
        return json.dumps(doc, indent=2)


def make_handler(shared: TrackerState):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt: str, *args: Any) -> None:  # noqa: ARG002
            return

        def _send(self, code: int, body: bytes, content_type: str, extra: Optional[Dict[str, str]] = None) -> None:
            self.send_response(code)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            if extra:
                for k, v in extra.items():
                    self.send_header(k, v)
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self) -> None:
            path = self.path.split("?", 1)[0]
            if path in ("/", "/index.html"):
                self._send(200, HTML_PAGE.encode("utf-8"), "text/html; charset=utf-8")
            elif path == "/api/state":
                data = json.dumps(shared.snapshot()).encode("utf-8")
                self._send(200, data, "application/json")
            elif path == "/export.csv":
                self._send(
                    200,
                    shared.to_csv().encode("utf-8"),
                    "text/csv; charset=utf-8",
                    {"Content-Disposition": 'attachment; filename="usv_gps_track.csv"'},
                )
            elif path == "/export.geojson":
                self._send(
                    200,
                    shared.to_geojson().encode("utf-8"),
                    "application/geo+json",
                    {"Content-Disposition": 'attachment; filename="usv_gps_track.geojson"'},
                )
            else:
                self._send(404, b"Not found", "text/plain")

        def do_POST(self) -> None:
            if self.path.split("?", 1)[0] == "/clear":
                shared.clear()
                self._send(200, b'{"ok":true}', "application/json")
            else:
                self._send(404, b"Not found", "text/plain")

    return Handler


class GpsWebMapNode(Node):  # type: ignore[misc]
    """ROS 2 Node phục vụ bản đồ web theo dõi GPS thực tế qua HTTP."""

    def __init__(self) -> None:
        super().__init__("gps_web_map")
        self.declare_parameter("host", "0.0.0.0")
        self.declare_parameter("port", 8088)
        self.declare_parameter("max_track_points", 5000)

        host = str(self.get_parameter("host").value)
        port = int(self.get_parameter("port").value)
        self.shared = TrackerState(max_points=int(self.get_parameter("max_track_points").value))

        self.create_subscription(String, "/gps/status", self._on_gps_status, 10)
        self.create_subscription(NavSatFix, "/gps/fix", self._on_gps_fix, 10)
        self.create_subscription(Imu, "/usv/imu/data", self._on_imu, 10)
        self.create_subscription(String, "/usv/mission_state", self._on_mstate, 10)
        self.create_subscription(String, "/usv/guidance_mode", self._on_gmode, 10)
        self.create_subscription(String, "/usv/stm32/bridge_status", self._on_bridge, 10)

        self.server = ThreadingHTTPServer((host, port), make_handler(self.shared))
        self.http_thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.http_thread.start()
        self.get_logger().info(f"Bản đồ web GPS đang chạy tại: http://{host}:{port}")

    def _on_gps_status(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
            with self.shared.lock:
                self.shared.gps = d
            if d.get("fix_ok") and d.get("lat") is not None and d.get("lon") is not None:
                self.shared.append_fix(float(d["lat"]), float(d["lon"]), time.time())
        except Exception:  # noqa: BLE001
            pass

    def _on_gps_fix(self, msg: NavSatFix) -> None:
        if msg.status.status < 0 or not (math.isfinite(msg.latitude) and math.isfinite(msg.longitude)):
            return
        with self.shared.lock:
            if not self.shared.gps.get("fix_ok"):
                self.shared.gps["fix_ok"] = True
                self.shared.gps["fix_type"] = "GPS_FIX"
            self.shared.gps["lat"] = float(msg.latitude)
            self.shared.gps["lon"] = float(msg.longitude)
        self.shared.append_fix(float(msg.latitude), float(msg.longitude), time.time())

    def _on_imu(self, msg: Imu) -> None:
        q = msg.orientation
        # ENU yaw (0 = Đông, CCW+) -> Compass bearing (0 = Bắc, CW+)
        yaw_enu_deg = math.degrees(
            math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        )
        bearing = (90.0 - yaw_enu_deg) % 360.0
        with self.shared.lock:
            self.shared.heading_deg = bearing

    def _on_mstate(self, msg: String) -> None:
        with self.shared.lock:
            self.shared.mission_state = msg.data

    def _on_gmode(self, msg: String) -> None:
        with self.shared.lock:
            self.shared.guidance_mode = msg.data

    def _on_bridge(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
            with self.shared.lock:
                self.shared.armed = bool(d.get("armed_req", False))
        except Exception:  # noqa: BLE001
            pass

    def destroy_node(self) -> None:
        try:
            self.server.shutdown()
            self.server.server_close()
        except Exception:  # noqa: BLE001
            pass
        super().destroy_node()


def main(args: Optional[Sequence[str]] = None) -> None:
    if not RCLPY_AVAILABLE:
        raise RuntimeError("rclpy không khả dụng trong môi trường Python này.")
    rclpy.init(args=args)
    node = GpsWebMapNode()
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
