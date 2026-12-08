#!/usr/bin/env python3
import rclpy  # type: ignore
from rclpy.node import Node  # type: ignore
from sensor_msgs.msg import LaserScan  # type: ignore
from std_msgs.msg import String  # type: ignore
import numpy as np


class CollisionAvoidance(Node):
    def __init__(self):
        super().__init__('collision_avoidance')

        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )

        self.cmd_pub = self.create_publisher(
            String,
            '/high_level_cmd',
            10
        )

        self.min_dist = 0.6

        self.start_time = self.get_clock().now()
        self.startup_duration = 2.0  

        self.back_time = 1.0  
        self.max_turn_time = 3.0   

        self.turn_time = 1.0 

        self.last_scan = None
        self.angles = None
        self.front_half_angle = np.radians(30.0)   # the cone checked in front of the robot
        self.mode = "forward"   
        self.mode_start = self.get_clock().now()

    def scan_callback(self, msg):
        if self.angles is None or len(self.angles) != len(msg.ranges):
            self.angles = msg.angle_min + msg.angle_increment * np.arange(len(msg.ranges))
        self.last_scan = np.array(msg.ranges)
        self.make_decision()

    def make_decision(self):
        now = self.get_clock().now()

        startup_elapsed = (now - self.start_time).nanoseconds * 1e-9
        if startup_elapsed < self.startup_duration:
            cmd = String()
            cmd.data = "forward"
            self.cmd_pub.publish(cmd)
            return

        if self.last_scan is None:
            return

        # The beams within +-30 deg of the heading, picked by their angle. The first and last 120 samples used before
        # are the two SIDES of this 180 deg lidar (-90..-60 and +60..+90 deg): an obstacle straight ahead was never seen.
        front_samples = self.last_scan[np.abs(self.angles) <= self.front_half_angle]
        front_samples = front_samples[np.isfinite(front_samples)]
        front = float(np.min(front_samples)) if front_samples.size else np.inf

        mode_elapsed = (now - self.mode_start).nanoseconds * 1e-9
        cmd = String()

        if self.mode == "forward":
            if front < self.min_dist:
                self.mode = "backward"
                self.mode_start = now
                cmd.data = "backward"
            else:
                cmd.data = "forward"

        elif self.mode == "backward":
            if mode_elapsed < self.back_time:
                cmd.data = "backward"
            else:
                self.mode = "turn"
                self.mode_start = now
                cmd.data = "left"

        elif self.mode == "turn":
            if mode_elapsed < self.turn_time:
                cmd.data = "left"

            elif mode_elapsed < self.max_turn_time:
                if front < self.min_dist:
                    cmd.data = "left"
                else:
                    self.mode = "forward"
                    self.mode_start = now
                    cmd.data = "forward"

            else:
                self.mode = "backward"
                self.mode_start = now
                self.back_time = 2.0   
                cmd.data = "backward"

        self.cmd_pub.publish(cmd)

def main():
    rclpy.init()
    node = CollisionAvoidance()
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