#!/usr/bin/env python3
import rclpy  # type: ignore
from rclpy.node import Node  # type: ignore
from sensor_msgs.msg import LaserScan  # type: ignore
from std_msgs.msg import String  # type: ignore
import numpy as np
import random


class SwarmRobot(Node):
    def __init__(self, **kwargs):
        super().__init__('swarm_robot', **kwargs)

        self.cmd_pub = self.create_publisher(String, 'high_level_cmd', 10)
        self.create_subscription(LaserScan, 'scan', self.scan_callback, 10)

        self.neighbor_dist = 0.7      
        self.max_stop_time = 3.0      
        self.wakeup_move_time = 1.0   
        self.forward_speed_cmd = "forward"
        self.last_scan = None
        self.state = "FORWARD"        
        self.state_start = self.get_clock().now()

        self.timer = self.create_timer(0.1, self.state_machine)

        self.get_logger().info("SwarmRobot started (aggregation behavior).")

    def scan_callback(self, msg):
        ranges = np.array(msg.ranges)
        ranges[np.isinf(ranges)] = 10.0
        ranges[np.isnan(ranges)] = 10.0
        self.last_scan = ranges

    def close_robot_detected(self):
        """
        a) Fake proximity sensor:
        many short ranges in front likely mean another robot
        """
        if self.last_scan is None:
            return False

        center = len(self.last_scan) // 2
        front = self.last_scan[center - 90:center + 90]
        close_hits = np.sum(front < self.neighbor_dist)

        return close_hits > 5  

    def state_machine(self):
        now = self.get_clock().now()
        elapsed = (now - self.state_start).nanoseconds / 1e9
        cmd = String()

        if self.state == "FORWARD":
            if self.close_robot_detected():
                self.state = "STOP"
                self.state_start = now
                cmd.data = "stop"
            else:
                cmd.data = "forward"

        elif self.state == "STOP":
            cmd.data = "stop"

            if elapsed > self.max_stop_time:
                self.state = "WAKEUP"
                self.state_start = now

        elif self.state == "WAKEUP":
            if elapsed < self.wakeup_move_time:
                cmd.data = random.choice([
                    "forward",
                    "turn_slow_left",
                    "turn_slow_right"
                ])
            else:
                self.state = "FORWARD"
                self.state_start = now
                cmd.data = "forward"

        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = SwarmRobot()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()