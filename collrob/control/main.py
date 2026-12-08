#!/usr/bin/env python3
import rclpy  # type: ignore
from rclpy.node import Node  # type: ignore
from std_msgs.msg import String  # type: ignore


class RobotMain(Node):
    def __init__(self, **kwargs):
        super().__init__('robot_main', **kwargs)

        self.behavior_pub = self.create_publisher(String, 'robot_behavior', 10)

        self.create_subscription(String, 'high_level_cmd', self.cmd_callback, 10)

    def cmd_callback(self, msg: String):
        out = String()
        out.data = msg.data
        self.behavior_pub.publish(out)
        self.get_logger().debug(f'Forwarding command: {out.data}')

def main(args=None):
    rclpy.init(args=args)

    node = RobotMain()
    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()