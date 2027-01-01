#!/usr/bin/env python3
"""
Node tự động ghi lại hành trình di chuyển của USV (thuần Python, ZERO numpy)
hoạt động thống nhất cho cả Mô phỏng Gazebo (`sim`) và Chạy thực tế (`real`).

Đầu ra tự động trong `~/usv_data/trips/` (có thể đổi qua tham số `log_dir`):
  - `trip_YYYYMMDD_HHMMSS_<mode>.csv`      : log từng điểm (flush từng dòng — chống mất khi mất điện).
  - `trip_YYYYMMDD_HHMMSS_<mode>.geojson`  : quỹ đạo GPS chuẩn GeoJSON (nếu có fix GPS).
  - `trip_YYYYMMDD_HHMMSS_<mode>_summary.json` : tổng kết quãng đường, thời gian, tốc độ TB/max.

Topic lắng nghe:
  - `/odom` (`nav_msgs/Odometry`)
  - `/gps/fix` (`sensor_msgs/NavSatFix`)
  - `/gps/status` (`std_msgs/String` JSON)
  - `/usv/mission_state` (`std_msgs/String`)
  - `/usv/person_alert` (`std_msgs/Bool`)

Topic xuất:
  - `/usv/trip_summary` (`std_msgs/String` JSON @ 1 Hz)
"""

from __future__ import annotations

import csv
from dataclasses import dataclass
from datetime import datetime
import json
import math
from pathlib import Path
import time
from typing import Dict, List, Optional, Tuple

try:
    import rclpy
    from rclpy.node import Node
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import NavSatFix, NavSatStatus
    from std_msgs.msg import Bool, String

    RCLPY_AVAILABLE = True
except ImportError:  # pragma: no cover
    rclpy = None  # type: ignore[assignment]
    Node = object  # type: ignore[assignment,misc]
    Odometry = None  # type: ignore[assignment]
    NavSatFix = None  # type: ignore[assignment]
    NavSatStatus = None  # type: ignore[assignment]
    Bool = None  # type: ignore[assignment]
    String = None  # type: ignore[assignment]
    RCLPY_AVAILABLE = False

CSV_COLUMNS = (
    "timestamp_unix",
    "elapsed_s",
    "mode",
    "odom_x_m",
    "odom_y_m",
    "yaw_deg",
    "speed_mps",
    "wz_rps",
    "gps_fix",
    "lat",
    "lon",
    "alt_m",
    "sats",
    "hdop",
    "mission_state",
    "person_alert",
)


def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Khoảng cách mặt cầu (m) giữa 2 tọa độ WGS84."""
    r = 6_371_000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp * 0.5) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl * 0.5) ** 2
    return 2.0 * r * math.asin(min(1.0, math.sqrt(a)))


def quat_to_yaw_deg(qx: float, qy: float, qz: float, qw: float) -> float:
    siny = 2.0 * (qw * qz + qx * qy)
    cosy = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.degrees(math.atan2(siny, cosy))


@dataclass
class TripPoint:
    timestamp_unix: float
    elapsed_s: float
    odom_x_m: Optional[float]
    odom_y_m: Optional[float]
    yaw_deg: Optional[float]
    speed_mps: float
    wz_rps: float
    gps_fix: bool
    lat: Optional[float]
    lon: Optional[float]
    alt_m: float
    sats: int
    hdop: float
    mission_state: str
    person_alert: bool


class TripLoggerCore:
    """Lõi ghi hành trình thuần Python (dễ kiểm thử độc lập không cần ROS 2)."""

    def __init__(
        self,
        log_dir: Path | str,
        mode: str = "real",
        min_dist_m: float = 0.15,
        min_interval_s: float = 1.0,
        session_tag: Optional[str] = None,
    ) -> None:
        self.log_dir = Path(log_dir).expanduser()
        self.log_dir.mkdir(parents=True, exist_ok=True)
        self.mode = str(mode).strip().lower() or "real"
        self.min_dist_m = max(0.0, float(min_dist_m))
        self.min_interval_s = max(0.05, float(min_interval_s))

        tag = session_tag or datetime.now().strftime("%Y%m%d_%H%M%S")
        stem = f"trip_{tag}_{self.mode}"
        self.csv_path = self.log_dir / f"{stem}.csv"
        self.geojson_path = self.log_dir / f"{stem}.geojson"
        self.summary_path = self.log_dir / f"{stem}_summary.json"

        self._csv_fp = open(self.csv_path, "w", newline="", encoding="utf-8")
        self._writer = csv.writer(self._csv_fp)
        self._writer.writerow(CSV_COLUMNS)
        self._csv_fp.flush()

        self.start_ts: Optional[float] = None
        self.last_logged_ts: Optional[float] = None
        self.last_odom_xy: Optional[Tuple[float, float]] = None
        self.last_gps_ll: Optional[Tuple[float, float]] = None

        self.points_count: int = 0
        self.gps_points_count: int = 0
        self.gps_coords: List[List[float]] = []  # [lon, lat] for GeoJSON
        self.total_distance_m: float = 0.0
        self.speed_sum_mps: float = 0.0
        self.max_speed_mps: float = 0.0
        self.last_duration_s: float = 0.0
        self._closed: bool = False

    def record(
        self,
        now_ts: float,
        odom_x_m: Optional[float] = None,
        odom_y_m: Optional[float] = None,
        yaw_deg: Optional[float] = None,
        speed_mps: float = 0.0,
        wz_rps: float = 0.0,
        gps_fix: bool = False,
        lat: Optional[float] = None,
        lon: Optional[float] = None,
        alt_m: float = 0.0,
        sats: int = 0,
        hdop: float = 99.9,
        mission_state: str = "",
        person_alert: bool = False,
    ) -> bool:
        """Ghi 1 điểm nếu vượt ngưỡng quãng đường (`min_dist_m`) hoặc thời gian (`min_interval_s`)."""
        if self._closed:
            return False

        has_odom = (
            odom_x_m is not None
            and odom_y_m is not None
            and math.isfinite(odom_x_m)
            and math.isfinite(odom_y_m)
        )
        has_gps = (
            bool(gps_fix)
            and lat is not None
            and lon is not None
            and math.isfinite(lat)
            and math.isfinite(lon)
        )
        if not has_odom and not has_gps:
            return False

        if self.start_ts is None:
            self.start_ts = float(now_ts)

        step_dist_m = 0.0
        if has_gps and self.last_gps_ll is not None:
            step_dist_m = haversine_m(
                self.last_gps_ll[0], self.last_gps_ll[1], float(lat), float(lon)
            )
        elif has_odom and self.last_odom_xy is not None:
            step_dist_m = math.hypot(
                float(odom_x_m) - self.last_odom_xy[0],
                float(odom_y_m) - self.last_odom_xy[1],
            )

        if self.last_logged_ts is not None:
            dt = float(now_ts) - self.last_logged_ts
            if dt < self.min_interval_s and step_dist_m < self.min_dist_m:
                return False

        elapsed = max(0.0, float(now_ts) - self.start_ts)
        spd = abs(float(speed_mps)) if math.isfinite(speed_mps) else 0.0

        self._writer.writerow([
            f"{now_ts:.3f}",
            f"{elapsed:.2f}",
            self.mode,
            f"{odom_x_m:.4f}" if has_odom else "",
            f"{odom_y_m:.4f}" if has_odom else "",
            f"{yaw_deg:.2f}" if (yaw_deg is not None and math.isfinite(yaw_deg)) else "",
            f"{spd:.3f}",
            f"{wz_rps:.3f}" if math.isfinite(wz_rps) else "0.000",
            1 if has_gps else 0,
            f"{lat:.7f}" if has_gps else "",
            f"{lon:.7f}" if has_gps else "",
            f"{alt_m:.2f}" if has_gps else "",
            int(sats),
            f"{hdop:.2f}" if math.isfinite(hdop) else "99.99",
            str(mission_state),
            1 if person_alert else 0,
        ])
        self._csv_fp.flush()

        # Lọc nhiễu nhảy vị trí phi vật lý (> 50 m giữa 2 điểm liên tiếp)
        if 0.0 < step_dist_m < 50.0:
            self.total_distance_m += step_dist_m

        if has_odom:
            self.last_odom_xy = (float(odom_x_m), float(odom_y_m))
        if has_gps:
            self.last_gps_ll = (float(lat), float(lon))
            self.gps_points_count += 1
            self.gps_coords.append([round(float(lon), 7), round(float(lat), 7)])

        self.points_count += 1
        self.speed_sum_mps += spd
        if spd > self.max_speed_mps:
            self.max_speed_mps = spd
        self.last_logged_ts = float(now_ts)
        self.last_duration_s = elapsed
        return True

    def to_summary_dict(self) -> Dict[str, object]:
        avg_spd = (self.speed_sum_mps / self.points_count) if self.points_count > 0 else 0.0
        return {
            "mode": self.mode,
            "points": self.points_count,
            "gps_points": self.gps_points_count,
            "distance_m": round(self.total_distance_m, 2),
            "duration_s": round(self.last_duration_s, 1),
            "avg_speed_mps": round(avg_spd, 3),
            "max_speed_mps": round(self.max_speed_mps, 3),
            "csv_path": str(self.csv_path),
            "geojson_path": str(self.geojson_path) if self.gps_points_count >= 2 else "",
        }

    def flush_artifacts(self) -> None:
        summary = self.to_summary_dict()
        self.summary_path.write_text(
            json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8"
        )
        if len(self.gps_coords) >= 2:
            geojson = {
                "type": "FeatureCollection",
                "features": [
                    {
                        "type": "Feature",
                        "properties": summary,
                        "geometry": {
                            "type": "LineString",
                            "coordinates": self.gps_coords,
                        },
                    }
                ],
            }
            self.geojson_path.write_text(json.dumps(geojson, indent=2), encoding="utf-8")

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        try:
            self._csv_fp.flush()
            self._csv_fp.close()
        finally:
            self.flush_artifacts()


class TripLoggerNode(Node):  # type: ignore[misc]
    """ROS 2 Node tự động ghi hành trình USV (mô phỏng Gazebo & thuyền thật)."""

    def __init__(self) -> None:
        if not RCLPY_AVAILABLE:
            raise RuntimeError("rclpy chưa khả dụng.")
        super().__init__("trip_logger")

        self.declare_parameter("log_dir", str(Path.home() / "usv_data" / "trips"))
        self.declare_parameter("trip_mode", "real")
        self.declare_parameter("min_dist_m", 0.15)
        self.declare_parameter("min_interval_s", 1.0)

        self.core = TripLoggerCore(
            log_dir=str(self.get_parameter("log_dir").value),
            mode=str(self.get_parameter("trip_mode").value),
            min_dist_m=float(self.get_parameter("min_dist_m").value),
            min_interval_s=float(self.get_parameter("min_interval_s").value),
        )

        self._odom_x: Optional[float] = None
        self._odom_y: Optional[float] = None
        self._yaw_deg: Optional[float] = None
        self._speed_mps: float = 0.0
        self._wz_rps: float = 0.0
        self._gps_fix: bool = False
        self._lat: Optional[float] = None
        self._lon: Optional[float] = None
        self._alt_m: float = 0.0
        self._sats: int = 0
        self._hdop: float = 99.9
        self._mission_state: str = ""
        self._person_alert: bool = False

        self.summary_pub = self.create_publisher(String, "/usv/trip_summary", 10)
        self.create_subscription(Odometry, "/odom", self._on_odom, 10)
        self.create_subscription(NavSatFix, "/gps/fix", self._on_gps_fix, 10)
        self.create_subscription(String, "/gps/status", self._on_gps_status, 10)
        self.create_subscription(String, "/usv/mission_state", self._on_mission_state, 10)
        self.create_subscription(Bool, "/usv/person_alert", self._on_person_alert, 10)

        self.create_timer(0.2, self._tick)
        self.create_timer(1.0, self._publish_summary)
        self.get_logger().info(
            f"TripLogger [{self.core.mode}] đang ghi hành trình vào: {self.core.csv_path}"
        )

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self._odom_x = float(p.x)
        self._odom_y = float(p.y)
        self._yaw_deg = quat_to_yaw_deg(float(q.x), float(q.y), float(q.z), float(q.w))
        vx = float(msg.twist.twist.linear.x)
        vy = float(msg.twist.twist.linear.y)
        self._speed_mps = math.hypot(vx, vy)
        self._wz_rps = float(msg.twist.twist.angular.z)

    def _on_gps_fix(self, msg: NavSatFix) -> None:
        ok = int(msg.status.status) >= int(NavSatStatus.STATUS_FIX)
        self._gps_fix = ok
        if ok:
            self._lat = float(msg.latitude)
            self._lon = float(msg.longitude)
            self._alt_m = float(msg.altitude)

    def _on_gps_status(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
            self._sats = int(d.get("sats", d.get("satellites", self._sats)))
            self._hdop = float(d.get("hdop", self._hdop))
        except Exception:  # noqa: BLE001
            pass

    def _on_mission_state(self, msg: String) -> None:
        self._mission_state = str(msg.data)

    def _on_person_alert(self, msg: Bool) -> None:
        self._person_alert = bool(msg.data)

    def _tick(self) -> None:
        self.core.record(
            now_ts=time.time(),
            odom_x_m=self._odom_x,
            odom_y_m=self._odom_y,
            yaw_deg=self._yaw_deg,
            speed_mps=self._speed_mps,
            wz_rps=self._wz_rps,
            gps_fix=self._gps_fix,
            lat=self._lat,
            lon=self._lon,
            alt_m=self._alt_m,
            sats=self._sats,
            hdop=self._hdop,
            mission_state=self._mission_state,
            person_alert=self._person_alert,
        )

    def _publish_summary(self) -> None:
        self.core.flush_artifacts()
        self.summary_pub.publish(String(data=json.dumps(self.core.to_summary_dict())))

    def destroy_node(self) -> bool:
        self.core.close()
        return super().destroy_node()


def main(args: Optional[list[str]] = None) -> None:
    if not RCLPY_AVAILABLE:
        raise RuntimeError("Không thể chạy TripLoggerNode vì thiếu rclpy.")
    rclpy.init(args=args)
    node = TripLoggerNode()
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
