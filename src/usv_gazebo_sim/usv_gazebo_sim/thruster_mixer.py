#!/usr/bin/env python3
"""
Thruster Mixer Node for 0.55 x 0.32 x 0.20 m (2.65 kg) Differential-Thruster USV.
"""

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64


class ThrusterMixerNode(Node):
    def __init__(self) -> None:
        super().__init__('thruster_mixer')

        self.declare_parameter('beam_m', 0.22)
        self.declare_parameter('surge_linear_gain', 3.2)
        self.declare_parameter('surge_quad_gain', 4.8)
        self.declare_parameter('yaw_linear_gain', 0.9)
        self.declare_parameter('yaw_quad_gain', 1.6)
        self.declare_parameter('kp_surge', 6.5)
        self.declare_parameter('kp_yaw', 1.4)
        self.declare_parameter('max_thrust_n', 12.0)
        self.declare_parameter('min_thrust_n', -8.0)
        self.declare_parameter('cmd_timeout_sec', 0.5)
        self.declare_parameter('publish_rate_hz', 20.0)

        self.beam_m = float(self.get_parameter('beam_m').value)
        self.k_u1 = float(self.get_parameter('surge_linear_gain').value)
        self.k_u2 = float(self.get_parameter('surge_quad_gain').value)
        self.k_r1 = float(self.get_parameter('yaw_linear_gain').value)
        self.k_r2 = float(self.get_parameter('yaw_quad_gain').value)
        self.kp_surge = float(self.get_parameter('kp_surge').value)
        self.kp_yaw = float(self.get_parameter('kp_yaw').value)
        self.max_thrust = float(self.get_parameter('max_thrust_n').value)
        self.min_thrust = float(self.get_parameter('min_thrust_n').value)
        self.cmd_timeout = float(self.get_parameter('cmd_timeout_sec').value)
        publish_rate = float(self.get_parameter('publish_rate_hz').value)

        self.target_vx = 0.0
        self.target_wz = 0.0
        self.measured_vx = 0.0
        self.measured_wz = 0.0
        self.has_odom = False
        self.last_cmd_time = self.get_clock().now()
        self.has_received_cmd = False

        self.cmd_sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)

        self.left_pub = self.create_publisher(Float64, '/usv/left_thrust', 10)
        self.right_pub = self.create_publisher(Float64, '/usv/right_thrust', 10)

        self.timer = self.create_timer(1.0 / max(publish_rate, 1.0), self.control_loop)

        self.get_logger().info(
            f'ThrusterMixer initialized (B={self.beam_m:.2f}m, '
            f'thrust=[{self.min_thrust:.1f}, {self.max_thrust:.1f}] N, '
            f'kp_surge={self.kp_surge:.1f}, kp_yaw={self.kp_yaw:.1f})'
        )

    def cmd_vel_callback(self, msg: Twist) -> None:
        self.target_vx = float(msg.linear.x)
        self.target_wz = float(msg.angular.z)
        self.last_cmd_time = self.get_clock().now()
        self.has_received_cmd = True

    def odom_callback(self, msg: Odometry) -> None:
        vx = float(msg.twist.twist.linear.x)
        wz = float(msg.twist.twist.angular.z)
        if math.isfinite(vx) and math.isfinite(wz):
            self.measured_vx = vx
            self.measured_wz = wz
            self.has_odom = True

    def clamp(self, val: float) -> float:
        return max(self.min_thrust, min(self.max_thrust, val))

    def control_loop(self) -> None:
        now = self.get_clock().now()
        elapsed_sec = (now - self.last_cmd_time).nanoseconds * 1e-9

        if not self.has_received_cmd or elapsed_sec > self.cmd_timeout:
            vx = 0.0
            wz = 0.0
        else:
            vx = self.target_vx
            wz = self.target_wz

        fx_ff = self.k_u1 * vx + self.k_u2 * vx * abs(vx)
        mz_ff = self.k_r1 * wz + self.k_r2 * wz * abs(wz)

        if self.has_odom and (abs(vx) > 1e-3 or abs(wz) > 1e-3):
            fx_fb = max(-8.0, min(8.0, self.kp_surge * (vx - self.measured_vx)))
            mz_fb = max(-1.5, min(1.5, self.kp_yaw * (wz - self.measured_wz)))
        else:
            fx_fb = 0.0
            mz_fb = 0.0

        fx = fx_ff + fx_fb
        mz = mz_ff + mz_fb

        left_thrust = self.clamp(0.5 * fx - mz / self.beam_m)
        right_thrust = self.clamp(0.5 * fx + mz / self.beam_m)

        left_msg = Float64()
        right_msg = Float64()
        left_msg.data = float(left_thrust if math.isfinite(left_thrust) else 0.0)
        right_msg.data = float(right_thrust if math.isfinite(right_thrust) else 0.0)

        self.left_pub.publish(left_msg)
        self.right_pub.publish(right_msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ThrusterMixerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        zero_msg = Float64(data=0.0)
        node.left_pub.publish(zero_msg)
        node.right_pub.publish(zero_msg)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
