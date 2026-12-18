#!/usr/bin/env python3
"""
Node Giả lập Servo ST3215 + Camera AI (Không LiDAR) chuẩn `usv_interfaces` (15s Memory).
"""

from __future__ import annotations

import math
import struct
from typing import Dict, List, Tuple

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point32, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud2, PointField
from std_msgs.msg import Float32, Header
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

from usv_interfaces.msg import DetectedObject, EnvironmentState, MountPoseState, ShorelineContour


def _quat_to_rpy(qx: float, qy: float, qz: float, qw: float) -> Tuple[float, float, float]:
    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (qw * qy - qz * qx)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return (roll, pitch, yaw)


class SimCameraPerceptionNode(Node):
    def __init__(self) -> None:
        super().__init__("sim_camera_perception")

        self.declare_parameter("min_range_m", 0.25)
        self.declare_parameter("max_range_m", 11.0)
        self.declare_parameter("trash_max_range_m", 1.8)
        self.declare_parameter("camera_hfov_deg", 66.0)
        self.declare_parameter("costmap_half_fov_rad", math.radians(105.0))
        self.declare_parameter("voxel_decay_sec", 15.0)
        self.declare_parameter("grid_cell_m", 0.10)
        self.declare_parameter("camera_x_mount_m", 0.14)
        self.declare_parameter("camera_z_mount_m", 0.143)
        self.declare_parameter("max_pan_deg", 135.0)
        self.declare_parameter("max_pan_speed_rad_s", 2.4)
        self.declare_parameter("publish_rate_hz", 10.0)
        self.declare_parameter("mount_rate_hz", 50.0)
        self.declare_parameter("publish_mount_state", True)
        self.declare_parameter("publish_costmap_cloud", True)
        self.declare_parameter("report_obstacles_as_contours", True)

        self.min_range = float(self.get_parameter("min_range_m").value)
        self.max_range = float(self.get_parameter("max_range_m").value)
        self.trash_max_range = float(self.get_parameter("trash_max_range_m").value)
        self.half_hfov = 0.5 * math.radians(float(self.get_parameter("camera_hfov_deg").value))
        self.costmap_half_fov = float(self.get_parameter("costmap_half_fov_rad").value)
        self.voxel_decay_sec = float(self.get_parameter("voxel_decay_sec").value)
        self.grid_cell = float(self.get_parameter("grid_cell_m").value)
        self.cam_x = float(self.get_parameter("camera_x_mount_m").value)
        self.cam_z = float(self.get_parameter("camera_z_mount_m").value)
        self.max_pan_rad = math.radians(float(self.get_parameter("max_pan_deg").value))
        self.max_pan_speed = float(self.get_parameter("max_pan_speed_rad_s").value)
        self.publish_mount_state = bool(self.get_parameter("publish_mount_state").value)
        self.publish_costmap_cloud = bool(self.get_parameter("publish_costmap_cloud").value)
        self.obstacles_as_contours = bool(
            self.get_parameter("report_obstacles_as_contours").value
        )

        rate_hz = float(self.get_parameter("publish_rate_hz").value)
        mount_hz = float(self.get_parameter("mount_rate_hz").value)

        self.world_points: List[Tuple[float, float]] = self._build_canal_reference_points()
        self.shoreline_points: List[Tuple[float, float]] = self._build_shoreline_points()
        self.sim_obstacles: List[Tuple[int, float, float, float]] = [
            (101, 4.5, 1.50, 0.50),
            (102, 8.0, -1.80, 0.70),
            (103, 8.0, 0.20, 0.60),
            (104, 11.5, 2.20, 0.60),
            (105, 13.0, -2.50, 0.50),
            (106, 15.0, 0.50, 0.70),
        ]
        self.sim_trash: Dict[int, List[float]] = {
            1: [2.80, -1.60, 0.14, 1.0],
            2: [3.35, -2.20, 0.12, 1.0],
            3: [3.70, -1.30, 0.16, 1.0],
            4: [5.80, 2.10, 0.15, 1.0],
            5: [6.30, 1.40, 0.13, 1.0],
            6: [6.60, 2.80, 0.14, 1.0],
            7: [9.80, -1.10, 0.16, 1.0],
            8: [10.30, -2.40, 0.14, 1.0],
            9: [10.60, -0.40, 0.13, 1.0],
            10: [13.50, 2.60, 0.16, 1.0],
            11: [14.20, 1.60, 0.14, 1.0],
            12: [16.20, -1.40, 0.15, 1.0],
        }

        self.temporal_memory: Dict[Tuple[int, int], Tuple[float, float, float]] = {}
        self.latest_odom: Odometry | None = None
        self.roll_rad: float = 0.0
        self.pitch_rad: float = 0.0
        self.pan_angle_rad: float = 0.0
        self.target_pan_rad: float = 0.0
        self.is_pan_moving: bool = False
        self._last_mount_stamp = None
        self._mount_dt = 1.0 / max(mount_hz, 10.0)

        self.static_tf_broadcaster = StaticTransformBroadcaster(self)
        self._publish_static_camera_tf()

        self.odom_sub = self.create_subscription(Odometry, "/odom", self._odom_cb, 10)
        self.imu_sub = self.create_subscription(Imu, "/usv/imu/data", self._imu_cb, 20)
        self.pan_cmd_sub = self.create_subscription(
            Float32, "/usv/mission_pan_cmd", self._pan_cmd_cb, 10
        )

        self.pc_pub = self.create_publisher(PointCloud2, "/camera_obstacles", 10)
        self.mount_pub = self.create_publisher(MountPoseState, "/usv/camera_mount_state", 20)
        self.env_pub = self.create_publisher(EnvironmentState, "/usv/env_state", 10)

        if self.publish_mount_state:
            self.mount_timer = self.create_timer(self._mount_dt, self._mount_loop)
        else:
            self.mount_sub = self.create_subscription(
                MountPoseState, "/usv/camera_mount_state", self._mount_cb, 20
            )
        self.timer = self.create_timer(1.0 / max(rate_hz, 1.0), self._publish_loop)

        self.get_logger().info(
            f"SimCameraPerception started: /camera_obstacles & /usv/env_state @ {rate_hz:.1f} Hz, "
            f"/usv/camera_mount_state @ {mount_hz:.1f} Hz (decay={self.voxel_decay_sec:.1f}s)"
        )

    def _publish_static_camera_tf(self) -> None:
        tf_msg = TransformStamped()
        tf_msg.header.stamp = self.get_clock().now().to_msg()
        tf_msg.header.frame_id = "base_link"
        tf_msg.child_frame_id = "camera_link"
        tf_msg.transform.translation.x = self.cam_x
        tf_msg.transform.translation.y = 0.0
        tf_msg.transform.translation.z = self.cam_z
        tf_msg.transform.rotation.w = 1.0
        self.static_tf_broadcaster.sendTransform(tf_msg)

    @staticmethod
    def _build_shoreline_points() -> List[Tuple[float, float]]:
        pts: List[Tuple[float, float]] = []
        x = -10.0
        while x <= 30.001:
            pts.append((x, 5.00))
            pts.append((x, -5.00))
            x += 0.35
        return pts

    @staticmethod
    def _build_canal_reference_points() -> List[Tuple[float, float]]:
        pts: List[Tuple[float, float]] = []
        x = -10.0
        while x <= 30.001:
            pts.append((x, 5.00))
            pts.append((x, -5.00))
            x += 0.15

        y = -5.0
        while y <= 5.001:
            pts.append((-10.0, y))
            pts.append((30.0, y))
            y += 0.15

        obstacles = [
            (4.5, 1.50, 0.25),
            (8.0, -1.80, 0.35),
            (8.0, 0.20, 0.30),
            (11.5, 2.20, 0.30),
            (13.0, -2.50, 0.25),
            (15.0, 0.50, 0.35),
        ]
        for cx, cy, radius in obstacles:
            for k in range(20):
                ang = 2.0 * math.pi * k / 20.0
                pts.append((cx + radius * math.cos(ang), cy + radius * math.sin(ang)))
        return pts

    def _odom_cb(self, msg: Odometry) -> None:
        self.latest_odom = msg

    def _imu_cb(self, msg: Imu) -> None:
        q = msg.orientation
        r, p, _ = _quat_to_rpy(q.x, q.y, q.z, q.w)
        self.roll_rad = r
        self.pitch_rad = p

    def _pan_cmd_cb(self, msg: Float32) -> None:
        self.target_pan_rad = max(-self.max_pan_rad, min(self.max_pan_rad, float(msg.data)))

    def _mount_cb(self, msg: MountPoseState) -> None:
        self.pan_angle_rad = float(msg.pan_angle_rad)
        self.is_pan_moving = bool(msg.is_pan_moving)
        self._last_mount_stamp = msg.header.stamp

    def _mount_loop(self) -> None:
        err = self.target_pan_rad - self.pan_angle_rad
        max_step = self.max_pan_speed * self._mount_dt
        if abs(err) <= max_step:
            omega = abs(err) / self._mount_dt
            self.pan_angle_rad = self.target_pan_rad
        else:
            step = math.copysign(max_step, err)
            omega = abs(step) / self._mount_dt
            self.pan_angle_rad += step

        self.is_pan_moving = omega > 0.15

        mount_msg = MountPoseState()
        mount_msg.header.stamp = self.get_clock().now().to_msg()
        mount_msg.header.frame_id = "camera_link"
        mount_msg.roll_rad = float(self.roll_rad)
        mount_msg.pitch_rad = float(self.pitch_rad)
        mount_msg.pan_angle_rad = float(self.pan_angle_rad)
        mount_msg.is_pan_moving = bool(self.is_pan_moving)
        self.mount_pub.publish(mount_msg)

    def _world_to_camera(
        self,
        wx: float,
        wy: float,
        bx: float,
        by: float,
        cos_yaw: float,
        sin_yaw: float,
        cos_pan: float,
        sin_pan: float,
    ) -> Tuple[float, float, float, float]:
        dx = wx - bx
        dy = wy - by
        x_base = cos_yaw * dx + sin_yaw * dy
        y_base = -sin_yaw * dx + cos_yaw * dy

        dx_c = x_base - self.cam_x
        dy_c = y_base
        x_cam = cos_pan * dx_c + sin_pan * dy_c
        y_cam = -sin_pan * dx_c + cos_pan * dy_c
        return (x_base, y_base, x_cam, y_cam)

    def _publish_loop(self) -> None:
        if self.latest_odom is None:
            return

        now_clock = self.get_clock().now()
        now_sec = now_clock.nanoseconds * 1.0e-9
        pose = self.latest_odom.pose.pose
        bx = pose.position.x
        by = pose.position.y
        q = pose.orientation
        _, _, yaw = _quat_to_rpy(q.x, q.y, q.z, q.w)

        cos_y = math.cos(yaw)
        sin_y = math.sin(yaw)
        cos_p = math.cos(self.pan_angle_rad)
        sin_p = math.sin(self.pan_angle_rad)

        min_r2 = self.min_range * self.min_range
        max_r2 = self.max_range * self.max_range

        for wx, wy in self.world_points:
            dx = wx - bx
            dy = wy - by
            x_base = cos_y * dx + sin_y * dy
            y_base = -sin_y * dx + cos_y * dy

            xc = x_base - self.cam_x
            yc = y_base
            r2 = xc * xc + yc * yc
            if r2 < min_r2 or r2 > max_r2:
                continue
            bearing = math.atan2(yc, xc)
            if abs(bearing) <= self.costmap_half_fov:
                key = (int(round(wx / self.grid_cell)), int(round(wy / self.grid_cell)))
                self.temporal_memory[key] = (wx, wy, now_sec)

        active_base_pts: List[Tuple[float, float, float]] = []
        expired_keys = []
        keep_r2 = (self.max_range + 2.0) ** 2
        for key, (wx, wy, seen_sec) in self.temporal_memory.items():
            if now_sec - seen_sec > self.voxel_decay_sec:
                expired_keys.append(key)
                continue
            dx = wx - bx
            dy = wy - by
            if dx * dx + dy * dy > keep_r2:
                continue
            x_base = cos_y * dx + sin_y * dy
            y_base = -sin_y * dx + cos_y * dy
            active_base_pts.append((x_base, y_base, 0.10))

        for key in expired_keys:
            del self.temporal_memory[key]

        if self.publish_costmap_cloud:
            self.pc_pub.publish(self._pack_pointcloud2(active_base_pts))

        env_msg = EnvironmentState()
        env_msg.header.stamp = (
            self._last_mount_stamp
            if (not self.publish_mount_state and self._last_mount_stamp is not None)
            else now_clock.to_msg()
        )
        env_msg.header.frame_id = "camera_link"
        env_msg.frame_id = "camera_link"
        env_msg.system_status = EnvironmentState.STATUS_RUNNING
        env_msg.person_alert = False

        valid_flag = not self.is_pan_moving
        inv_reason = "PAN_MOVING" if self.is_pan_moving else ""

        for tid, info in self.sim_trash.items():
            if info[3] < 0.5:
                continue
            wx, wy, w_m = info[0], info[1], info[2]
            xb, yb, x_cam, y_cam = self._world_to_camera(
                wx, wy, bx, by, cos_y, sin_y, cos_p, sin_p
            )
            if 0.04 <= xb <= 0.40 and abs(yb) <= 0.16:
                info[3] = 0.0
                continue

            r2_cam = x_cam * x_cam + y_cam * y_cam
            trash_max_r2 = self.trash_max_range * self.trash_max_range
            if x_cam <= 0.15 or r2_cam > trash_max_r2:
                continue
            ang_cam = math.atan2(y_cam, x_cam)
            if abs(ang_cam) <= self.half_hfov:
                obj = DetectedObject()
                obj.class_id = DetectedObject.CLASS_TRASH
                obj.track_id = int(tid)
                obj.confidence = 0.92
                obj.x_m = float(x_cam)
                obj.y_m = float(y_cam)
                obj.width_plane_m = float(w_m)
                obj.range_valid = valid_flag
                obj.size_valid = valid_flag
                obj.invalid_reason = inv_reason
                obj.norm_x_error = float(
                    max(-1.0, min(1.0, ang_cam / max(self.half_hfov, 1.0e-3)))
                )
                env_msg.objects.append(obj)

        obstacle_contours: List[ShorelineContour] = []
        for tid, wx, wy, w_m in self.sim_obstacles:
            _, _, x_cam, y_cam = self._world_to_camera(
                wx, wy, bx, by, cos_y, sin_y, cos_p, sin_p
            )
            r2_cam = x_cam * x_cam + y_cam * y_cam
            if x_cam <= 0.20 or r2_cam > max_r2:
                continue
            ang_cam = math.atan2(y_cam, x_cam)
            if abs(ang_cam) <= self.half_hfov and self.obstacles_as_contours:
                radius = 0.5 * float(w_m)
                facing = math.atan2(-y_cam, -x_cam)
                arc: List[Point32] = []
                for k in range(-3, 4):
                    th = facing + math.radians(80.0) * (k / 3.0)
                    px = x_cam + radius * math.cos(th)
                    py = y_cam + radius * math.sin(th)
                    if px > 0.15 and abs(math.atan2(py, px)) <= self.half_hfov:
                        arc.append(Point32(x=float(px), y=float(py), z=0.0))
                if len(arc) >= 2:
                    oc = ShorelineContour()
                    oc.contour_type = ShorelineContour.CONTOUR_OBSTACLE
                    oc.boundary_points_m = arc
                    oc.closed = False
                    oc.mask_valid = valid_flag
                    obstacle_contours.append(oc)
                continue
            if abs(ang_cam) <= self.half_hfov:
                obj = DetectedObject()
                obj.class_id = DetectedObject.CLASS_OBSTACLE
                obj.track_id = int(tid)
                obj.confidence = 0.95
                obj.x_m = float(x_cam)
                obj.y_m = float(y_cam)
                obj.width_plane_m = float(w_m)
                obj.range_valid = valid_flag
                obj.size_valid = valid_flag
                obj.invalid_reason = inv_reason
                obj.norm_x_error = float(
                    max(-1.0, min(1.0, ang_cam / max(self.half_hfov, 1.0e-3)))
                )
                env_msg.objects.append(obj)

        for side_sign in (+1.0, -1.0):
            contour_pts: List[Point32] = []
            for wx, wy in self.shoreline_points:
                if wy * side_sign <= 0.0:
                    continue
                _, _, x_cam, y_cam = self._world_to_camera(
                    wx, wy, bx, by, cos_y, sin_y, cos_p, sin_p
                )
                r2_cam = x_cam * x_cam + y_cam * y_cam
                if x_cam <= 0.30 or r2_cam > 64.0:
                    continue
                ang_cam = math.atan2(y_cam, x_cam)
                if abs(ang_cam) <= self.half_hfov:
                    contour_pts.append(Point32(x=float(x_cam), y=float(y_cam), z=0.0))
            contour_pts.sort(key=lambda p: p.x)
            contour_pts = contour_pts[:24]
            if len(contour_pts) >= 2:
                sc = ShorelineContour()
                sc.contour_type = ShorelineContour.CONTOUR_SHORE
                sc.boundary_points_m = contour_pts
                sc.closed = False
                sc.mask_valid = valid_flag
                env_msg.shorelines.append(sc)
        for oc in obstacle_contours:
            env_msg.shorelines.append(oc)

        self.env_pub.publish(env_msg)

    def _pack_pointcloud2(self, pts: List[Tuple[float, float, float]]) -> PointCloud2:
        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = "base_link"

        fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        point_step = 12
        buf = bytearray(point_step * len(pts))
        for i, (px, py, pz) in enumerate(pts):
            struct.pack_into("<fff", buf, i * point_step, px, py, pz)

        msg = PointCloud2()
        msg.header = header
        msg.height = 1
        msg.width = len(pts)
        msg.fields = fields
        msg.is_bigendian = False
        msg.point_step = point_step
        msg.row_step = point_step * len(pts)
        msg.is_dense = True
        msg.data = bytes(buf)
        return msg


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SimCameraPerceptionNode()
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
