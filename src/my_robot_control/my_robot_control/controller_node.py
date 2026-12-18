import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

class RobotController(Node):
    def __init__(self):
        super().__init__('robot_controller')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.timer = self.create_timer(0.1, self.control_loop)
        self.get_logger().info('Bo dieu khien robot da khoi dong!')

    def control_loop(self):
        msg = Twist()
        msg.linear.x = 0.5   # Tiến thẳng 0.5 m/s
        msg.angular.z = 0.3  # Xoay góc 0.3 rad/s
        self.cmd_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = RobotController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
