#!/usr/bin/env python3
"""
Bảng điều khiển & Bản đồ Web trực quan cho tàu USV (thuần Python stdlib, thân thiện điện thoại & laptop).

Mở trình duyệt trên điện thoại / laptop cùng Wi-Fi:
    http://<IP_PI5>:8088

Tính năng:
  - Điều khiển 1 chạm: BẬT TỰ HÀNH (Start), LÁI TAY RC, PHANH KHẨN E-STOP.
  - Bản đồ vệ tinh / đường phố (Leaflet + Esri / OSM), mũi tàu xoay theo hướng yaw, vệt di chuyển.
  - HUD trực tiếp: GPS (fix, vệ tinh, HDOP), STM32 (ARM/E-Stop), Camera AI (trạng thái + số rác),
    góc xoay Pan, nhiệt độ CPU Pi 5 (cảnh báo khi >= 78°C), trạng thái FSM & Guidance.
  - Nút xuất CSV, GeoJSON và Xóa vệt; hoàn toàn không cần flask, npm hay rosbridge.
"""

from __future__ import annotations

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import threading
import time
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Imu, NavSatFix
    from std_msgs.msg import Bool, String
    from std_srvs.srv import SetBool

    RCLPY_AVAILABLE = True
except ImportError:  # pragma: no cover
    rclpy = None  # type: ignore[assignment]
    Node = object  # type: ignore[assignment,misc]
    QoSProfile = None  # type: ignore[assignment]
    ReliabilityPolicy = None  # type: ignore[assignment]
    DurabilityPolicy = None  # type: ignore[assignment]
    Imu = None  # type: ignore[assignment]
    NavSatFix = None  # type: ignore[assignment]
    Bool = None  # type: ignore[assignment]
    String = None  # type: ignore[assignment]
    SetBool = None  # type: ignore[assignment]
    RCLPY_AVAILABLE = False

try:
    from usv_interfaces.msg import EnvironmentState, MountPoseState  # type: ignore[import-not-found]

    USV_INTERFACES_AVAILABLE = True
except ImportError:  # pragma: no cover
    EnvironmentState = None  # type: ignore[assignment]
    MountPoseState = None  # type: ignore[assignment]
    USV_INTERFACES_AVAILABLE = False

HTML_PAGE = r"""<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, maximum-scale=1">
<title>USV Control & Live Map</title>
<link rel="stylesheet" href="https://unpkg.com/leaflet@1.9.4/dist/leaflet.css" />
<script src="https://unpkg.com/leaflet@1.9.4/dist/leaflet.js"></script>
<style>
  :root {
    --bg: #0b1220; --panel: rgba(15, 23, 42, 0.92); --border: #1e293b;
    --text: #e2e8f0; --muted: #94a3b8; --ok: #22c55e; --warn: #f59e0b; --bad: #ef4444;
    --accent: #38bdf8;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body { background: var(--bg); color: var(--text); font-family: system-ui, -apple-system, sans-serif; height: 100dvh; display: flex; flex-direction: column; overflow: hidden; }
  header { display: flex; align-items: center; justify-content: space-between; padding: 8px 12px; background: #0f172a; border-bottom: 1px solid var(--border); gap: 8px; flex-wrap: wrap; }
  .title { font-size: 14px; font-weight: 700; display: flex; align-items: center; gap: 6px; flex-wrap: wrap; }
  .badge { font-size: 11px; padding: 3px 8px; border-radius: 999px; font-weight: 700; background: #334155; }
  .badge.ok { background: rgba(34,197,94,0.2); color: #4ade80; border: 1px solid rgba(34,197,94,0.45); }
  .badge.bad { background: rgba(239,68,68,0.22); color: #f87171; border: 1px solid rgba(239,68,68,0.5); }
  .badge.warn { background: rgba(245,158,11,0.2); color: #fbbf24; border: 1px solid rgba(245,158,11,0.45); }
  .actions { display: flex; gap: 6px; flex-wrap: wrap; }
  button, a.btn { background: #1e293b; color: var(--text); border: 1px solid #334155; padding: 5px 10px; border-radius: 7px; font-size: 12px; cursor: pointer; text-decoration: none; font-weight: 600; transition: transform 0.08s ease; }
  button:active { transform: scale(0.97); }
  button:hover, a.btn:hover { background: #334155; }
  button.primary { background: #0284c7; border-color: #0369a1; }
  #main { flex: 1; position: relative; min-height: 0; }
  #map { width: 100%; height: 100%; background: #0d1b2a; }
  #hud { position: absolute; top: 10px; left: 10px; z-index: 1000; width: 268px; max-width: calc(100vw - 20px); background: var(--panel); border: 1px solid var(--border); border-radius: 10px; padding: 10px 12px; backdrop-filter: blur(8px); font-size: 12px; box-shadow: 0 8px 24px rgba(0,0,0,0.45); }
  #hud.collapsed .hud-body { display: none; }
  .hud-head { display: flex; justify-content: space-between; align-items: center; margin-bottom: 6px; font-weight: 700; color: var(--accent); cursor: pointer; }
  #hud.collapsed .hud-head { margin-bottom: 0; }
  .row { display: flex; justify-content: space-between; padding: 3px 0; border-bottom: 1px solid rgba(148,163,184,0.12); gap: 8px; }
  .row:last-child { border-bottom: none; }
  .lbl { color: var(--muted); white-space: nowrap; }
  .val { font-family: ui-monospace, Consolas, monospace; font-weight: 600; text-align: right; overflow: hidden; text-overflow: ellipsis; }
  .val.hot { color: #f87171; }
  .val.ok { color: #4ade80; }
  #ctrlBar { display: grid; grid-template-columns: 1fr 1fr 1fr; gap: 8px; padding: 8px 12px; background: #0f172a; border-top: 1px solid var(--border); }
  .cbtn { padding: 11px 8px; border-radius: 9px; font-size: 13px; font-weight: 800; border: none; color: #fff; cursor: pointer; letter-spacing: 0.2px; }
  .cbtn-start { background: #16a34a; box-shadow: 0 2px 10px rgba(22,163,74,0.35); }
  .cbtn-start:hover { background: #15803d; }
  .cbtn-rc { background: #d97706; box-shadow: 0 2px 10px rgba(217,119,6,0.35); }
  .cbtn-rc:hover { background: #b45309; }
  .cbtn-estop { background: #dc2626; box-shadow: 0 2px 10px rgba(220,38,38,0.45); }
  .cbtn-estop:hover { background: #b91c1c; }
  #toast { position: absolute; bottom: 14px; left: 50%; transform: translateX(-50%); z-index: 1200; background: rgba(15,23,42,0.95); border: 1px solid #38bdf8; color: #f8fafc; padding: 8px 14px; border-radius: 999px; font-size: 12px; font-weight: 600; opacity: 0; pointer-events: none; transition: opacity 0.2s; }
  #toast.show { opacity: 1; }
  .boat-icon { width: 28px; height: 28px; display: flex; align-items: center; justify-content: center; }
  #camPanel { position: absolute; top: 10px; right: 10px; z-index: 1001; width: 400px; max-width: calc(100vw - 20px); background: var(--panel); border: 1px solid #38bdf8; border-radius: 10px; overflow: hidden; box-shadow: 0 10px 28px rgba(0,0,0,0.55); display: none; flex-direction: column; }
  #camPanel.open { display: flex; }
  #camPanel.wide { width: min(760px, calc(100vw - 20px)); }
  .cam-head { display: flex; align-items: center; justify-content: space-between; padding: 6px 10px; background: rgba(15,23,42,0.96); border-bottom: 1px solid var(--border); gap: 6px; font-size: 12px; font-weight: 700; color: var(--accent); }
  .cam-head-btns { display: flex; gap: 4px; align-items: center; }
  .cam-head-btns button, .cam-head-btns a { padding: 3px 7px; font-size: 11px; }
  .cam-body { position: relative; background: #020617; min-height: 210px; display: flex; align-items: center; justify-content: center; }
  #camImg { width: 100%; height: auto; display: block; max-height: 60vh; object-fit: contain; }
  #camErr { display: none; padding: 18px 14px; text-align: center; font-size: 12px; color: #cbd5e1; line-height: 1.5; }
  #camErr.show { display: block; }
  @media (max-width: 720px) {
    #camPanel { left: 10px; right: 10px; width: auto; top: auto; bottom: 10px; }
  }
</style>
</head>
<body>
<header>
  <div class="title">
    <span>USV Dashboard</span>
    <span id="armBadge" class="badge warn">DISARMED</span>
    <span id="fixBadge" class="badge bad">NO_FIX</span>
    <span id="cpuBadge" class="badge">CPU --°C</span>
  </div>
  <div class="actions">
    <button id="btnCam" onclick="toggleCam()">📷 Camera AI: TẮT</button>
    <button id="btnFollow" class="primary" onclick="toggleFollow()">Bám tàu: BẬT</button>
    <button onclick="switchLayer()">Bản đồ</button>
    <a class="btn" href="/export.csv">CSV</a>
    <a class="btn" href="/export.geojson">GeoJSON</a>
    <button onclick="clearTrack()">Xóa vệt</button>
  </div>
</header>
<div id="main">
  <div id="map"></div>
  <div id="hud">
    <div class="hud-head" onclick="toggleHud()">
      <span>Thông số tàu trực tiếp</span>
      <span id="hudToggle">▾</span>
    </div>
    <div class="hud-body">
      <div class="row"><span class="lbl">Trạng thái FSM</span><span id="vFsm" class="val">---</span></div>
      <div class="row"><span class="lbl">Dẫn đường</span><span id="vGmode" class="val">---</span></div>
      <div class="row"><span class="lbl">Camera AI</span><span id="vAi" class="val">---</span></div>
      <div class="row"><span class="lbl">Góc Pan</span><span id="vPan" class="val">---</span></div>
      <div class="row"><span class="lbl">GPS (Lat, Lon)</span><span id="vLatLon" class="val">---</span></div>
      <div class="row"><span class="lbl">Vệ tinh / HDOP</span><span id="vSats" class="val">0 / ---</span></div>
      <div class="row"><span class="lbl">Vận tốc / Hướng</span><span id="vSpd" class="val">0.00 m/s / ---°</span></div>
      <div class="row"><span class="lbl">Quãng đường</span><span id="vDist" class="val">0.0 m</span></div>
      <div class="row"><span class="lbl">E-Stop</span><span id="vEstop" class="val">OFF</span></div>
    </div>
  </div>
  <div id="camPanel">
    <div class="cam-head">
      <span>📷 Camera AI Live <span id="camStateBadge" class="badge">OFF</span></span>
      <div class="cam-head-btns">
        <a id="camSnap" class="btn" href="#" target="_blank" download="usv_camera_ai.jpg" title="Chụp ảnh hiện tại">📸</a>
        <button onclick="toggleCamWide()" title="Phóng to / thu nhỏ">⛶</button>
        <button onclick="setCam(false)" title="Tắt stream (0% CPU)">✕</button>
      </div>
    </div>
    <div class="cam-body">
      <img id="camImg" alt="Camera AI Live Stream" />
      <div id="camErr">Chưa kết nối được luồng Camera AI (cổng <span id="camPortTxt">8089</span>).<br>Đảm bảo đang chạy <code>usv real</code> (không tắt AI) rồi bấm thử lại.</div>
    </div>
  </div>
  <div id="toast"></div>
</div>
<div id="ctrlBar">
  <button class="cbtn cbtn-start" onclick="sendCmd('start')">▶ BẬT TỰ HÀNH</button>
  <button class="cbtn cbtn-rc" onclick="sendCmd('rc')">🎮 LÁI TAY RC</button>
  <button class="cbtn cbtn-estop" onclick="sendCmd('estop')">🛑 PHANH KHẨN</button>
</div>
<script>
const osm = L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png', {maxZoom: 21, attribution: '© OSM'});
const sat = L.tileLayer('https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}', {maxZoom: 20, attribution: '© Esri'});
const map = L.map('map', {center: [21.0043, 105.8434], zoom: 18, layers: [sat]});
let useSat = true;
let follow = true;
let centeredOnce = false;
let toastTimer = null;
let camEnabled = false;
let camPort = 8089;

function camBaseUrl() {
  return `http://${window.location.hostname}:${camPort}`;
}
function attachCamStream() {
  const img = document.getElementById('camImg');
  const err = document.getElementById('camErr');
  const badge = document.getElementById('camStateBadge');
  document.getElementById('camPortTxt').textContent = String(camPort);
  document.getElementById('camSnap').href = `${camBaseUrl()}/snapshot.jpg?t=${Date.now()}`;
  err.classList.remove('show');
  img.style.display = 'block';
  badge.textContent = 'CONNECTING';
  badge.className = 'badge warn';
  img.onload = () => {
    err.classList.remove('show');
    badge.textContent = 'LIVE';
    badge.className = 'badge ok';
  };
  img.onerror = () => {
    if (!camEnabled) return;
    img.style.display = 'none';
    err.classList.add('show');
    badge.textContent = 'OFFLINE';
    badge.className = 'badge bad';
  };
  img.src = `${camBaseUrl()}/stream.mjpg?t=${Date.now()}`;
}
function detachCamStream() {
  const img = document.getElementById('camImg');
  img.onload = null;
  img.onerror = null;
  img.removeAttribute('src');
  const badge = document.getElementById('camStateBadge');
  badge.textContent = 'OFF';
  badge.className = 'badge';
}
function setCam(on) {
  camEnabled = !!on;
  const panel = document.getElementById('camPanel');
  const btn = document.getElementById('btnCam');
  if (camEnabled) {
    panel.classList.add('open');
    btn.textContent = '📷 Camera AI: BẬT';
    btn.classList.add('primary');
    attachCamStream();
  } else {
    panel.classList.remove('open');
    btn.textContent = '📷 Camera AI: TẮT';
    btn.classList.remove('primary');
    detachCamStream();
  }
}
function toggleCam() { setCam(!camEnabled); }
function toggleCamWide() { document.getElementById('camPanel').classList.toggle('wide'); }
document.addEventListener('visibilitychange', () => {
  if (!camEnabled) return;
  if (document.hidden) detachCamStream();
  else attachCamStream();
});
window.addEventListener('beforeunload', detachCamStream);

const trackLine = L.polyline([], {color: '#38bdf8', weight: 3.5, opacity: 0.9}).addTo(map);
const boatEl = (deg) => L.divIcon({
  className: 'boat-icon',
  html: `<svg width="28" height="28" viewBox="0 0 28 28" style="transform: rotate(${deg}deg)">
           <polygon points="14,2 23,24 14,19 5,24" fill="#f97316" stroke="#ffffff" stroke-width="2"/>
         </svg>`,
  iconSize: [28, 28], iconAnchor: [14, 14]
});
let boatMarker = null;

function showToast(msg) {
  const t = document.getElementById('toast');
  t.textContent = msg;
  t.className = 'show';
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => { t.className = ''; }, 2400);
}
function toggleHud() {
  const h = document.getElementById('hud');
  h.classList.toggle('collapsed');
  document.getElementById('hudToggle').textContent = h.classList.contains('collapsed') ? '▸' : '▾';
}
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
  showToast('Đã xóa vệt di chuyển');
}
async function sendCmd(action) {
  try {
    const res = await fetch('/api/cmd/' + action, {method: 'POST'});
    const j = await res.json();
    showToast(j.message || ('Đã gửi lệnh: ' + action.toUpperCase()));
    poll();
  } catch (e) {
    showToast('Lỗi gửi lệnh tới Pi 5!');
  }
}
async function poll() {
  try {
    const res = await fetch('/api/state', {cache: 'no-store'});
    const d = await res.json();
    if (d.camera_stream_port) camPort = Number(d.camera_stream_port);
    const gps = d.gps || {};
    const fixOk = !!gps.fix_ok && gps.lat != null && gps.lon != null;

    const fb = document.getElementById('fixBadge');
    const fixText = gps.fix_type || (fixOk ? ((gps.fix_mode || 0) >= 3 ? '3D_FIX' : '2D_FIX') : 'NO_FIX');
    fb.textContent = (gps.dry_run ? 'DRY ' : '') + fixText;
    fb.className = 'badge ' + (fixOk ? 'ok' : 'bad');

    const ab = document.getElementById('armBadge');
    if (d.estop) { ab.textContent = 'E-STOP'; ab.className = 'badge bad'; }
    else if (d.armed) { ab.textContent = 'AUTO / ARMED'; ab.className = 'badge ok'; }
    else { ab.textContent = 'RC / DISARMED'; ab.className = 'badge warn'; }

    const cb = document.getElementById('cpuBadge');
    if (d.cpu_temp_c != null) {
      cb.textContent = `CPU ${d.cpu_temp_c.toFixed(1)}°C`;
      cb.className = 'badge ' + (d.cpu_temp_c >= 78 ? 'bad' : (d.cpu_temp_c >= 70 ? 'warn' : 'ok'));
    }

    document.getElementById('vLatLon').textContent = fixOk ? `${gps.lat.toFixed(6)}, ${gps.lon.toFixed(6)}` : '---';
    document.getElementById('vSats').textContent = `${gps.sats ?? gps.satellites ?? 0} / ${gps.hdop ?? '---'}`;
    const hdg = d.heading_deg != null ? d.heading_deg.toFixed(1) : (gps.course_deg != null ? gps.course_deg.toFixed(1) : '---');
    document.getElementById('vSpd').textContent = `${(gps.speed_mps ?? 0).toFixed(2)} m/s / ${hdg}°`;
    document.getElementById('vDist').textContent = `${(d.distance_m ?? 0).toFixed(1)} m`;
    document.getElementById('vFsm').textContent = d.mission_state || '---';
    document.getElementById('vGmode').textContent = d.guidance_mode || '---';
    document.getElementById('vPan').textContent = d.pan_deg != null ? `${d.pan_deg.toFixed(1)}°` : '---';
    document.getElementById('vAi').textContent = d.ai_status || '---';
    const ve = document.getElementById('vEstop');
    ve.textContent = d.estop ? 'KÍCH HOẠT' : 'Tắt';
    ve.className = 'val ' + (d.estop ? 'hot' : 'ok');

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


def read_cpu_temp_c() -> Optional[float]:
    try:
        raw = Path("/sys/class/thermal/thermal_zone0/temp").read_text(encoding="utf-8").strip()
        return round(float(raw) / 1000.0, 1)
    except Exception:  # noqa: BLE001
        return None


class TrackerState:
    """Bộ nhớ chia sẻ thread-safe giữa ROS 2 spin thread và HTTP server."""

    def __init__(self, max_points: int = 5000, camera_stream_port: int = 8089) -> None:
        self.lock = threading.Lock()
        self.max_points = max_points
        self.camera_stream_port = int(camera_stream_port)
        self.gps: Dict[str, Any] = {"fix_ok": False, "fix_type": "NO_FIX"}
        self.track: List[Tuple[float, float, float]] = []
        self.distance_m: float = 0.0
        self.heading_deg: Optional[float] = None
        self.mission_state: str = "---"
        self.guidance_mode: str = "---"
        self.armed: bool = False
        self.estop: bool = False
        self.pan_deg: Optional[float] = None
        self.ai_status: str = "---"
        self.cpu_temp_c: Optional[float] = None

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
                "estop": self.estop,
                "pan_deg": self.pan_deg,
                "ai_status": self.ai_status,
                "cpu_temp_c": self.cpu_temp_c,
                "camera_stream_port": self.camera_stream_port,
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


def make_handler(
    shared: TrackerState,
    cmd_callback: Optional[Callable[[str], Tuple[bool, str]]] = None,
):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt: str, *args: Any) -> None:  # noqa: ARG002
            return

        def _send(
            self,
            code: int,
            body: bytes,
            content_type: str,
            extra: Optional[Dict[str, str]] = None,
        ) -> None:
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
            path = self.path.split("?", 1)[0]
            if path == "/clear":
                shared.clear()
                self._send(200, b'{"ok":true}', "application/json")
            elif path in ("/api/cmd/start", "/api/cmd/rc", "/api/cmd/estop"):
                action = path.rsplit("/", 1)[-1]
                if cmd_callback is None:
                    self._send(
                        200,
                        json.dumps({"ok": False, "message": "Chưa gắn bộ điều khiển ROS 2"}).encode("utf-8"),
                        "application/json",
                    )
                else:
                    ok, msg = cmd_callback(action)
                    self._send(
                        200 if ok else 400,
                        json.dumps({"ok": ok, "message": msg}, ensure_ascii=False).encode("utf-8"),
                        "application/json",
                    )
            else:
                self._send(404, b"Not found", "text/plain")

    return Handler


class GpsWebMapNode(Node):  # type: ignore[misc]
    """ROS 2 Node phục vụ bảng điều khiển & bản đồ web USV qua HTTP."""

    def __init__(self) -> None:
        super().__init__("gps_web_map")
        self.declare_parameter("host", "0.0.0.0")
        self.declare_parameter("port", 8088)
        self.declare_parameter("camera_stream_port", 8089)
        self.declare_parameter("max_track_points", 5000)

        host = str(self.get_parameter("host").value)
        port = int(self.get_parameter("port").value)
        cam_port = int(self.get_parameter("camera_stream_port").value)
        self.shared = TrackerState(
            max_points=int(self.get_parameter("max_track_points").value),
            camera_stream_port=cam_port,
        )

        # Publishers & service clients cho 3 nút điều khiển 1 chạm
        volatile_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._auto_pub = self.create_publisher(Bool, "/usv/auto_mode", volatile_qos)
        self._person_pub = self.create_publisher(Bool, "/usv/person_alert", 10)
        self._estop_pub = self.create_publisher(Bool, "/usv/emergency_stop", 10)
        self._k1_pub = self.create_publisher(Bool, "/usv/relay_k1_enable", volatile_qos)
        self._k1_cli = self.create_client(SetBool, "/usv/set_relay_k1")
        self._arm_cli = self.create_client(SetBool, "/usv/set_arm")
        self._burst_lock = threading.Lock()
        self._burst_auto_val: Optional[bool] = None
        self._burst_person_val: Optional[bool] = None
        self._burst_estop_val: Optional[bool] = None
        self._burst_remaining: int = 0

        self.create_subscription(String, "/gps/status", self._on_gps_status, 10)
        self.create_subscription(NavSatFix, "/gps/fix", self._on_gps_fix, 10)
        self.create_subscription(Imu, "/usv/imu/data", self._on_imu, 10)
        self.create_subscription(String, "/usv/mission_state", self._on_mstate, 10)
        self.create_subscription(String, "/usv/guidance_mode", self._on_gmode, 10)
        self.create_subscription(String, "/usv/stm32/bridge_status", self._on_bridge, 10)
        if USV_INTERFACES_AVAILABLE:
            self.create_subscription(MountPoseState, "/usv/camera_mount_state", self._on_mount, 10)
            self.create_subscription(EnvironmentState, "/usv/env_state", self._on_env, 10)

        self.create_timer(2.0, self._poll_cpu_temp)
        self.create_timer(0.15, self._burst_cmd_tick)

        self.server = ThreadingHTTPServer(
            (host, port),
            make_handler(self.shared, cmd_callback=self._handle_web_cmd),
        )
        self.http_thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.http_thread.start()
        self.get_logger().info(f"Bảng điều khiển & bản đồ web USV đang chạy tại: http://{host}:{port}")

    def _call_set_bool_async(self, client: Any, value: bool) -> None:
        if client.service_is_ready():
            req = SetBool.Request()
            req.data = bool(value)
            client.call_async(req)

    def _schedule_cmd_burst(
        self,
        auto_val: bool,
        person_val: Optional[bool] = None,
        estop_val: Optional[bool] = None,
        repeats: int = 4,
    ) -> None:
        with self._burst_lock:
            self._burst_auto_val = bool(auto_val)
            self._burst_person_val = person_val
            self._burst_estop_val = estop_val
            self._burst_remaining = max(1, int(repeats))

    def _burst_cmd_tick(self) -> None:
        with self._burst_lock:
            if self._burst_remaining <= 0 or self._burst_auto_val is None:
                return
            self._burst_remaining -= 1
            auto_v = self._burst_auto_val
            person_v = self._burst_person_val
            estop_v = self._burst_estop_val
        if person_v is not None:
            self._person_pub.publish(Bool(data=person_v))
        if estop_v is not None:
            self._estop_pub.publish(Bool(data=estop_v))
        self._auto_pub.publish(Bool(data=auto_v))

    def _handle_web_cmd(self, action: str) -> Tuple[bool, str]:
        if action == "start":
            self._person_pub.publish(Bool(data=False))
            self._estop_pub.publish(Bool(data=False))
            self._k1_pub.publish(Bool(data=True))
            self._call_set_bool_async(self._k1_cli, True)
            self._call_set_bool_async(self._arm_cli, True)
            self._auto_pub.publish(Bool(data=True))
            self._schedule_cmd_burst(auto_val=True, person_val=False, estop_val=False, repeats=4)
            with self.shared.lock:
                self.shared.estop = False
            return True, "Đã bật TỰ HÀNH (đóng K1 + ARM)"
        if action == "rc":
            self._auto_pub.publish(Bool(data=False))
            self._schedule_cmd_burst(auto_val=False, repeats=3)
            self._call_set_bool_async(self._arm_cli, False)
            self._k1_pub.publish(Bool(data=False))
            self._call_set_bool_async(self._k1_cli, False)
            return True, "Đã trả quyền LÁI TAY RC (nhả K1)"
        if action == "estop":
            self._person_pub.publish(Bool(data=True))
            self._estop_pub.publish(Bool(data=True))
            self._auto_pub.publish(Bool(data=False))
            self._schedule_cmd_burst(auto_val=False, person_val=True, estop_val=True, repeats=4)
            self._call_set_bool_async(self._arm_cli, False)
            self._k1_pub.publish(Bool(data=False))
            self._call_set_bool_async(self._k1_cli, False)
            with self.shared.lock:
                self.shared.estop = True
                self.shared.armed = False
            return True, "PHANH KHẨN E-STOP! Đã ngắt lực đẩy & trả RC"
        return False, f"Lệnh không hợp lệ: {action}"

    def _poll_cpu_temp(self) -> None:
        t = read_cpu_temp_c()
        if t is not None:
            with self.shared.lock:
                self.shared.cpu_temp_c = t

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
                self.shared.estop = bool(
                    d.get("emergency_stop", d.get("estop", self.shared.estop))
                )
        except Exception:  # noqa: BLE001
            pass

    def _on_mount(self, msg: Any) -> None:
        with self.shared.lock:
            self.shared.pan_deg = round(math.degrees(float(msg.pan_angle_rad)), 1)

    def _on_env(self, msg: Any) -> None:
        st_map = {0: "READY", 1: "RUNNING", 2: "DEGRADED", 3: "FAULT"}
        st = st_map.get(int(getattr(msg, "system_status", -1)), "?")
        objs = getattr(msg, "objects", []) or []
        n_trash = sum(1 for o in objs if int(getattr(o, "class_id", 0)) == 0)
        if bool(getattr(msg, "person_alert", False)):
            ai_txt = f"{st} (CẢNH BÁO NGƯỜI!)"
        else:
            ai_txt = f"{st} ({n_trash} rác)"
        with self.shared.lock:
            self.shared.ai_status = ai_txt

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
