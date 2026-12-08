#!/usr/bin/env python3
import rclpy  # type: ignore
from rclpy.node import Node  # type: ignore
from std_msgs.msg import String  # type: ignore
from geometry_msgs.msg import Twist  # type: ignore


class MovementController(Node):
    def __init__(self, **kwargs):
        super().__init__("movement_controller", **kwargs)

        self.max_linear_speed = 0.4

        self.cmd_pub = self.create_publisher(Twist, "cmd_vel", 10)

        # relative name: /robot_behavior for a single robot, /<ns>/robot_behavior in a swarm namespace
        self.create_subscription(String, "robot_behavior", self.callback, 10)

        self.get_logger().info("MovementController READY (listens /robot_behavior → publishes /cmd_vel)")

    def callback(self, msg):
        cmd = msg.data.strip()
        twist = Twist()
        
        if cmd == "forward":
            twist.linear.x = 0.8
        elif cmd == "backward":
            twist.linear.x = -0.8
        elif cmd == "left":
            twist.angular.z = 1.0
        elif cmd == "right":
            twist.angular.z = -1.0
        elif cmd == "stop":
            twist.linear.x = 0.0
            twist.angular.z = 0.0            
        elif cmd == "turn_slow_right":
            twist.linear.x = 0.0
            twist.angular.z = -0.5
        elif cmd == "turn_slow_left":
            twist.linear.x = 0.0
            twist.angular.z = 0.5
        else:
            self.get_logger().warn(f"Unknown command: {cmd}")
            return
        
        self.cmd_pub.publish(twist)
        self.get_logger().debug(f"→ Sent TWIST for command: {cmd}")  # 10 Hz per robot: debug, not info
        

def main(args=None):
    rclpy.init(args=args)
    node = MovementController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()