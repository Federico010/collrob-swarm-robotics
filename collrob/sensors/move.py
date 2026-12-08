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
        elif cmd == "veer_left":          # arcs for closed-loop steering (wall following)
            twist.linear.x = 0.35
            twist.angular.z = 0.6
        elif cmd == "veer_right":
            twist.linear.x = 0.35
            twist.angular.z = -0.6
        elif cmd == "turn_fine_left":     # squaring up on a wall
            twist.angular.z = 0.12
        elif cmd == "turn_fine_right":
            twist.angular.z = -0.12
        elif cmd == "trim_left":          # small heading corrections while driving straight
            twist.linear.x = 0.7
            twist.angular.z = 0.15
        elif cmd == "trim_right":
            twist.linear.x = 0.7
            twist.angular.z = -0.15
        else:
            self.get_logger().warn(f"Unknown command: {cmd}")
            return
        
        self.cmd_pub.publish(twist)
        self.get_logger().debug(f"→ Sent TWIST for command: {cmd}")  # 10 Hz per robot: debug, not info
        

def main(args=None):
    rclpy.init(args=args)
    node = MovementController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception:
        if rclpy.ok():   # errors after Ctrl-C / launch shutdown are expected: exit quietly
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()