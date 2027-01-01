#!/usr/bin/env python3
"""
Node đọc dữ liệu GPS u-blox NEO-M8N trực tiếp qua USB-TTL (tùy chọn dự phòng; đường chính hiện đi qua STM32 USART3 PD8/PD9 -> MAVLink GPS_RAW_INT -> stm32_mavlink_bridge_node).

Hỗ trợ:
  - Tự dò cổng USB/UART (`/dev/ttyUSB*`, `/dev/ttyACM*`) hoặc chỉ định rõ (`gps_port`, `gps_baud`).
  - Kiểm tra checksum XOR chặt chẽ cho các bản tin `$GNGGA/$GPGGA`, `$GNRMC/$GPRMC`, `$GNGSA/$GPGSA`.
  - Xuất `/gps/fix` (`sensor_msgs/NavSatFix`) kèm `position_covariance` tính từ `HDOP`
    để `navsat_transform_node` + `ekf_filter_node` hợp nhất chính xác.
  - Xuất `/gps/status` (`std_msgs/String` JSON) cho bảng HUD `usv status` & bản đồ web.
  - Xuất `/gps/track` (`nav_msgs/Path` trên frame `map`) để hiển thị vệt di chuyển trên RViz2.
  - Chế độ `force_dry_run:=true` giả lập quỹ đạo GPS thử nghiệm khi chưa cắm module NEO-M8N.
"""

from __future__ import annotations

from dataclasses import dataclass
import glob
import json
import math
from pathlib import Path
import time
from typing import List, Optional, Sequence, Tuple

from usv_navigation.mission_utils import latlon_to_enu

try:
    import serial  # type: ignore[import-untyped]

    SERIAL_AVAILABLE = True
except ImportError:  # pragma: no cover
    serial = None  # type: ignore[assignment]
    SERIAL_AVAILABLE = False

try:
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Path as NavPath
    from sensor_msgs.msg import NavSatFix, NavSatStatus
    from std_msgs.msg import String

    RCLPY_AVAILABLE = True
except ImportError:  # pragma: no cover
    rclpy = None  # type: ignore[assignment]
    Node = object  # type: ignore[assignment,misc]
    PoseStamped = None  # type: ignore[assignment]
    NavPath = None  # type: ignore[assignment]
    NavSatFix = None  # type: ignore[assignment]
    NavSatStatus = None  # type: ignore[assignment]
    String = None  # type: ignore[assignment]
    RCLPY_AVAILABLE = False

KNOTS_TO_MPS: float = 0.514444


def verify_nmea_checksum(sentence: str) -> bool:
    """Kiểm tra checksum XOR `*XX` của câu NMEA 0183."""
    line = sentence.strip()
    if not line.startswith("$") or "*" not in line:
        return False
    body, _, csum_str = line[1:].partition("*")
    if len(csum_str) < 2:
        return False
    try:
        expected = int(csum_str[:2], 16)
    except ValueError:
        return False
    calc = 0
    for ch in body:
        calc ^= ord(ch)
    return calc == expected


def parse_nmea_latlon(raw_val: str, hemi: str) -> Optional[float]:
    """Đổi định dạng NMEA `ddmm.mmmm` / `dddmm.mmmm` + `N/S/E/W` sang độ thập phân."""
    if not raw_val or not hemi:
        return None
    h = hemi.strip().upper()
    if h not in ("N", "S", "E", "W"):
        return None
    try:
        val = float(raw_val)
    except ValueError:
        return None
    if not math.isfinite(val) or val < 0.0:
        return None

    deg = int(val // 100)
    minutes = val - deg * 100.0
    if minutes < 0.0 or minutes >= 60.0:
        return None
    dec = float(deg) + minutes / 60.0
    if h in ("S", "W"):
        dec = -dec
    if h in ("N", "S") and abs(dec) > 90.0:
        return None
    if h in ("E", "W") and abs(dec) > 180.0:
        return None
    return dec


@dataclass
class GpsFixState:
    """Trạng thái GPS hợp nhất từ các bản tin GGA / RMC / GSA."""

    lat: Optional[float] = None
    lon: Optional[float] = None
    alt_m: float = 0.0
    fix_quality: int = 0       # GGA: 0=no fix, 1=GPS, 2=DGPS, 4=RTK fixed, 5=RTK float
    fix_mode: int = 1          # GSA: 1=no fix, 2=2D, 3=3D
    satellites: int = 0
    hdop: float = 99.9
    speed_mps: float = 0.0
    course_deg: float = 0.0
    rmc_valid: bool = False
    last_fix_sec: Optional[float] = None
    utc_time: str = ""

    @property
    def has_fix(self) -> bool:
        return (
            self.lat is not None
            and self.lon is not None
            and (self.fix_quality > 0 or self.rmc_valid)
        )

    @property
    def fix_type_label(self) -> str:
        if not self.has_fix:
            return "NO_FIX"
        if self.fix_quality == 4:
            return "RTK_FIX"
        if self.fix_quality == 5:
            return "RTK_FLOAT"
        if self.fix_quality == 2:
            return "DGPS"
        if self.fix_mode == 3:
            return "3D_FIX"
        if self.fix_mode == 2:
            return "2D_FIX"
        return "GPS_FIX"

    def horizontal_variance_m2(self, base_sigma_m: float = 2.5) -> float:
        """Ước lượng phương sai ngang (m^2) từ HDOP cho EKF."""
        if not self.has_fix:
            return 1.0e4
        h = min(50.0, max(0.5, float(self.hdop)))
        sigma = base_sigma_m * h
        return sigma * sigma


class NmeaParserCore:
    """Bộ giải mã NMEA 0183 thuần Python (không phụ thuộc ROS hay pyserial)."""

    def __init__(self) -> None:
        self.state = GpsFixState()
        self.valid_sentences: int = 0
        self.invalid_sentences: int = 0

    def feed_line(self, line: str, now_sec: float = 0.0) -> Optional[str]:
        """Nạp 1 dòng NMEA; trả về loại bản tin (`GGA`/`RMC`/`GSA`) nếu giải mã thành công."""
        s = line.strip()
        if not s:
            return None
        if not verify_nmea_checksum(s):
            self.invalid_sentences += 1
            return None

        fields = s[1:].partition("*")[0].split(",")
        if not fields or len(fields[0]) < 5:
            self.invalid_sentences += 1
            return None

        msg_type = fields[0][-3:].upper()
        if msg_type == "GGA":
            return self._parse_gga(fields, now_sec)
        if msg_type == "RMC":
            return self._parse_rmc(fields, now_sec)
        if msg_type == "GSA":
            return self._parse_gsa(fields)
        return None

    def _parse_gga(self, f: Sequence[str], now_sec: float) -> Optional[str]:
        if len(f) < 10:
            self.invalid_sentences += 1
            return None
        try:
            quality = int(f[6]) if f[6] else 0
            sats = int(f[7]) if f[7] else 0
            hdop = float(f[8]) if f[8] else 99.9
            alt = float(f[9]) if f[9] else 0.0
        except ValueError:
            self.invalid_sentences += 1
            return None

        self.state.utc_time = f[1]
        self.state.fix_quality = quality
        self.state.satellites = max(0, sats)
        self.state.hdop = hdop if math.isfinite(hdop) else 99.9
        self.state.alt_m = alt if math.isfinite(alt) else 0.0

        lat = parse_nmea_latlon(f[2], f[3])
        lon = parse_nmea_latlon(f[4], f[5])
        if quality > 0 and lat is not None and lon is not None:
            self.state.lat = lat
            self.state.lon = lon
            self.state.last_fix_sec = now_sec
        self.valid_sentences += 1
        return "GGA"

    def _parse_rmc(self, f: Sequence[str], now_sec: float) -> Optional[str]:
        if len(f) < 9:
            self.invalid_sentences += 1
            return None
        self.state.utc_time = f[1]
        active = f[2].strip().upper() == "A"
        self.state.rmc_valid = active
        if active:
            lat = parse_nmea_latlon(f[3], f[4])
            lon = parse_nmea_latlon(f[5], f[6])
            if lat is not None and lon is not None:
                self.state.lat = lat
                self.state.lon = lon
                self.state.last_fix_sec = now_sec
            try:
                spd_kn = float(f[7]) if f[7] else 0.0
                if math.isfinite(spd_kn) and spd_kn >= 0.0:
                    self.state.speed_mps = spd_kn * KNOTS_TO_MPS
            except ValueError:
                pass
            try:
                crs = float(f[8]) if f[8] else 0.0
                if math.isfinite(crs):
                    self.state.course_deg = crs % 360.0
            except ValueError:
                pass
        self.valid_sentences += 1
        return "RMC"

    def _parse_gsa(self, f: Sequence[str]) -> Optional[str]:
        if len(f) < 3:
            self.invalid_sentences += 1
            return None
        try:
            mode = int(f[2]) if f[2] else 1
        except ValueError:
            self.invalid_sentences += 1
            return None
        if mode in (1, 2, 3):
            self.state.fix_mode = mode
        if len(f) >= 17 and f[16]:
            try:
                hdop = float(f[16])
                if math.isfinite(hdop) and hdop > 0.0:
                    self.state.hdop = hdop
            except ValueError:
                pass
        self.valid_sentences += 1
        return "GSA"


def auto_detect_gps_port(requested: str = "auto") -> Optional[str]:
    """Tự dò cổng USB-Serial GPS (`ttyUSB*`, `ttyACM*`) nếu `requested == 'auto'`."""
    req = (requested or "").strip()
    if req and req.lower() != "auto":
        return req
    candidates: List[str] = sorted(glob.glob("/dev/ttyACM*")) + sorted(glob.glob("/dev/ttyUSB*"))
    return candidates[0] if candidates else None


def dry_run_gps_point(
    elapsed_sec: float,
    origin_lat: float = 21.00430,
    origin_lon: float = 105.84340,
    radius_m: float = 12.0,
    omega_rad_s: float = 0.12,
) -> Tuple[float, float, float, float]:
    """Sinh quỹ đạo GPS giả lập hình số 8 nhỏ quanh điểm gốc để test bản đồ web khi chưa cắm module."""
    t = elapsed_sec * omega_rad_s
    x_e = radius_m * math.sin(t)
    y_n = 0.5 * radius_m * math.sin(2.0 * t)
    vx = radius_m * omega_rad_s * math.cos(t)
    vy = radius_m * omega_rad_s * math.cos(2.0 * t)
    lat = origin_lat + (y_n / 111320.0)
    cos_lat = max(0.01, math.cos(math.radians(origin_lat)))
    lon = origin_lon + (x_e / (111320.0 * cos_lat))
    speed = math.hypot(vx, vy)
    course = (90.0 - math.degrees(math.atan2(vy, vx))) % 360.0
    return (lat, lon, speed, course)


class GpsNmeaNode(Node):  # type: ignore[misc]
    """ROS 2 Node đọc GPS NMEA từ u-blox NEO-M8N (dự phòng nối thẳng Pi 5) và xuất `/gps/fix`, `/gps/status`, `/gps/track`."""

    def __init__(self) -> None:
        super().__init__("gps_nmea_node")

        self.declare_parameter("port", "auto")
        self.declare_parameter("baud", 9600)
        self.declare_parameter("frame_id", "gps_link")
        self.declare_parameter("publish_rate_hz", 5.0)
        self.declare_parameter("base_sigma_m", 2.5)
        self.declare_parameter("force_dry_run", False)
        self.declare_parameter("dry_run_lat_deg", 21.00430)
        self.declare_parameter("dry_run_lon_deg", 105.84340)
        self.declare_parameter("record_csv", True)
        self.declare_parameter("max_track_points", 2000)
        self.declare_parameter("publish_when_disconnected", False)

        self.requested_port = str(self.get_parameter("port").value).strip()
        self.baud = int(self.get_parameter("baud").value)
        self.frame_id = str(self.get_parameter("frame_id").value)
        self.base_sigma_m = float(self.get_parameter("base_sigma_m").value)
        self.dry_run = bool(self.get_parameter("force_dry_run").value)
        self.dry_lat0 = float(self.get_parameter("dry_run_lat_deg").value)
        self.dry_lon0 = float(self.get_parameter("dry_run_lon_deg").value)
        self.max_track_points = max(10, int(self.get_parameter("max_track_points").value))
        self.publish_when_disconnected = bool(
            self.get_parameter("publish_when_disconnected").value
        )

        self.parser = NmeaParserCore()
        self.ser = None
        self.active_port: str = ""
        self._last_open_attempt_sec: float = 0.0
        self._start_mono = time.monotonic()
        self._datum_latlon: Optional[Tuple[float, float]] = None
        self._track_poses: List[PoseStamped] = []
        self._last_csv_latlon: Optional[Tuple[float, float]] = None

        self.csv_path: Optional[Path] = None
        if bool(self.get_parameter("record_csv").value):
            log_dir = Path.home() / ".ros" / "gps_logs"
            log_dir.mkdir(parents=True, exist_ok=True)
            self.csv_path = log_dir / f"usv_gps_{time.strftime('%Y%m%d_%H%M%S')}.csv"
            self.csv_path.write_text(
                "timestamp_s,lat,lon,alt_m,fix_type,satellites,hdop,speed_mps,course_deg\n",
                encoding="utf-8",
            )

        self.fix_pub = self.create_publisher(NavSatFix, "/gps/fix", 10)
        self.status_pub = self.create_publisher(String, "/gps/status", 10)
        self.track_pub = self.create_publisher(NavPath, "/gps/track", 10)

        self._try_open_serial()

        rate_hz = max(1.0, float(self.get_parameter("publish_rate_hz").value))
        self.rx_timer = self.create_timer(0.05, self._poll_serial)
        self.pub_timer = self.create_timer(1.0 / rate_hz, self._publish_step)

        self.get_logger().info(
            f"GpsNmeaNode khởi tạo: port={self.active_port or self.requested_port}@{self.baud} "
            f"(dry_run={self.dry_run}, csv={self.csv_path})"
        )

    def _try_open_serial(self) -> None:
        if self.dry_run or not SERIAL_AVAILABLE:
            if not self.dry_run and not SERIAL_AVAILABLE:
                self.get_logger().warn("Thiếu pyserial -> tự chuyển sang chế độ dry_run!")
                self.dry_run = True
            return
        port = auto_detect_gps_port(self.requested_port)
        if not port:
            return
        try:
            self.ser = serial.Serial(port, baudrate=self.baud, timeout=0.02)
            self.active_port = port
            self.get_logger().info(f"Đã mở cổng GPS: {port} @ {self.baud} bps")
        except Exception as exc:  # noqa: BLE001
            self.ser = None
            self.active_port = ""
            self.get_logger().warn(f"Không mở được cổng GPS '{port}': {exc}")

    def _poll_serial(self) -> None:
        if self.dry_run:
            now_s = time.monotonic()
            lat, lon, spd, crs = dry_run_gps_point(
                now_s - self._start_mono, self.dry_lat0, self.dry_lon0
            )
            st = self.parser.state
            st.lat, st.lon, st.alt_m = lat, lon, 12.0
            st.fix_quality, st.fix_mode = 1, 3
            st.satellites, st.hdop = 11, 0.9
            st.speed_mps, st.course_deg = spd, crs
            st.rmc_valid = True
            st.last_fix_sec = now_s
            return

        if self.ser is None:
            now_retry = time.monotonic()
            if (now_retry - self._last_open_attempt_sec) >= 3.0:
                self._last_open_attempt_sec = now_retry
                self._try_open_serial()
            if self.ser is None:
                return

        now_s = time.monotonic()
        try:
            for _ in range(16):
                if getattr(self.ser, "in_waiting", 0) <= 0:
                    break
                raw = self.ser.readline()
                if not raw:
                    break
                self.parser.feed_line(raw.decode("ascii", errors="ignore"), now_sec=now_s)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f"Lỗi đọc UART GPS: {exc}")
            try:
                self.ser.close()
            except Exception:  # noqa: BLE001
                pass
            self.ser = None
            self.active_port = ""

    def _publish_step(self) -> None:
        if not self.dry_run and self.ser is None and not self.publish_when_disconnected:
            # Không ghi đè NO_FIX lên /gps/fix và /gps/status của stm32_mavlink_bridge khi không cắm USB GPS
            return
        now_ros = self.get_clock().now().to_msg()
        now_s = time.monotonic()
        st = self.parser.state
        age_sec: Optional[float] = (now_s - st.last_fix_sec) if st.last_fix_sec is not None else None

        # 1. Xuất /gps/fix (NavSatFix)
        fix_msg = NavSatFix()
        fix_msg.header.stamp = now_ros
        fix_msg.header.frame_id = self.frame_id
        if st.has_fix and st.lat is not None and st.lon is not None and (age_sec is None or age_sec < 3.0):
            fix_msg.status.status = (
                NavSatStatus.STATUS_SBAS_FIX if st.fix_quality >= 2 else NavSatStatus.STATUS_FIX
            )
            fix_msg.latitude = float(st.lat)
            fix_msg.longitude = float(st.lon)
            fix_msg.altitude = float(st.alt_m)
            var = st.horizontal_variance_m2(self.base_sigma_m)
            fix_msg.position_covariance = [
                var, 0.0, 0.0,
                0.0, var, 0.0,
                0.0, 0.0, var * 4.0,
            ]
            fix_msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED

            # Cập nhật /gps/track (frame map) & ghi CSV
            if self._datum_latlon is None:
                self._datum_latlon = (st.lat, st.lon)
            enu_x, enu_y = latlon_to_enu(st.lat, st.lon, self._datum_latlon[0], self._datum_latlon[1])
            ps = PoseStamped()
            ps.header.stamp = now_ros
            ps.header.frame_id = "map"
            ps.pose.position.x = float(enu_x)
            ps.pose.position.y = float(enu_y)
            ps.pose.orientation.w = 1.0
            if (
                not self._track_poses
                or math.hypot(
                    enu_x - self._track_poses[-1].pose.position.x,
                    enu_y - self._track_poses[-1].pose.position.y,
                ) >= 0.30
            ):
                self._track_poses.append(ps)
                if len(self._track_poses) > self.max_track_points:
                    self._track_poses = self._track_poses[-self.max_track_points:]
                path_msg = NavPath()
                path_msg.header.stamp = now_ros
                path_msg.header.frame_id = "map"
                path_msg.poses = self._track_poses
                self.track_pub.publish(path_msg)

            if self.csv_path is not None and (
                self._last_csv_latlon is None
                or math.hypot(
                    (st.lat - self._last_csv_latlon[0]) * 111320.0,
                    (st.lon - self._last_csv_latlon[1]) * 111320.0,
                ) >= 0.20
            ):
                self._last_csv_latlon = (st.lat, st.lon)
                with self.csv_path.open("a", encoding="utf-8") as cf:
                    cf.write(
                        f"{time.time():.3f},{st.lat:.7f},{st.lon:.7f},{st.alt_m:.2f},"
                        f"{st.fix_type_label},{st.satellites},{st.hdop:.2f},"
                        f"{st.speed_mps:.3f},{st.course_deg:.1f}\n"
                    )
        else:
            fix_msg.status.status = NavSatStatus.STATUS_NO_FIX
            fix_msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN

        fix_msg.status.service = (
            NavSatStatus.SERVICE_GPS
            | NavSatStatus.SERVICE_GLONASS
            | NavSatStatus.SERVICE_GALILEO
        )
        self.fix_pub.publish(fix_msg)

        # 2. Xuất /gps/status (JSON)
        payload = {
            "fix_ok": bool(st.has_fix),
            "fix_type": st.fix_type_label,
            "lat": round(st.lat, 7) if st.lat is not None else None,
            "lon": round(st.lon, 7) if st.lon is not None else None,
            "alt_m": round(st.alt_m, 2),
            "sats": int(st.satellites),
            "satellites": int(st.satellites),
            "hdop": round(st.hdop, 2),
            "speed_mps": round(st.speed_mps, 3),
            "course_deg": round(st.course_deg, 1),
            "age_sec": round(age_sec, 2) if age_sec is not None else None,
            "port": self.active_port or self.requested_port,
            "dry_run": bool(self.dry_run),
            "valid_nmea": self.parser.valid_sentences,
            "bad_nmea": self.parser.invalid_sentences,
            "csv": str(self.csv_path) if self.csv_path else None,
        }
        self.status_pub.publish(String(data=json.dumps(payload)))

    def destroy_node(self) -> None:
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:  # noqa: BLE001
                pass
        super().destroy_node()


def main(args: Optional[Sequence[str]] = None) -> None:
    if not RCLPY_AVAILABLE:
        raise RuntimeError("rclpy không khả dụng trong môi trường Python này.")
    rclpy.init(args=args)
    node = GpsNmeaNode()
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
