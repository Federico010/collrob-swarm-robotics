#!/usr/bin/env python3
import rclpy  # type: ignore
from rclpy.node import Node  # type: ignore
from sensor_msgs.msg import LaserScan  # type: ignore
from std_msgs.msg import String  # type: ignore
import numpy as np
import math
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
        self.wakeup_cmd = "forward"   # one random move for the whole WAKEUP phase
        self.front_half_angle = math.radians(22.5)   # the fake proximity sensor's cone
        self.angles = None
        # A wall is not a neighbour: stopping in front of walls made the swarm line the room instead of aggregating.
        # The close points around the heading are grouped; a group wider than a robot (0.2 x 0.4 m) is a wall.
        self.ignore_walls = self.declare_parameter("ignore_walls", True).value
        self.max_robot_width = 0.6
        self.wall_turn = "turn_slow_left"
        self.state_start = self.get_clock().now()

        self.timer = self.create_timer(0.1, self.state_machine)

        self.get_logger().info("SwarmRobot started (aggregation behavior).")

    def scan_callback(self, msg):
        if self.angles is None or len(self.angles) != len(msg.ranges):
            self.angles = msg.angle_min + msg.angle_increment * np.arange(len(msg.ranges))
        ranges = np.array(msg.ranges)
        # +inf: nothing within range_max; -inf: closer than range_min, i.e. touching. Both used to become 10 m, so a robot
        # pressed against a wall saw a free path and kept pushing
        ranges[np.isposinf(ranges)] = 10.0
        ranges[np.isneginf(ranges)] = 0.0
        ranges[np.isnan(ranges)] = 10.0
        self.last_scan = ranges

    def close_robot_detected(self):
        """
        a) Fake proximity sensor:
        many short ranges in front likely mean another robot
        """
        if self.last_scan is None:
            return False

        # the beams within +-22.5 deg of the heading, from the scan's own angles (any field of view or resolution)
        front = self.last_scan[np.abs(self.angles) <= self.front_half_angle]
        close_hits = np.sum(front < self.neighbor_dist)

        return close_hits > 5

    def close_wall_detected(self):
        """The close obstacle in front is wider than a robot: the group of consecutive beams around the heading that
        are closer than 1.5 x neighbor_dist spans more than max_robot_width metres."""
        if not self.ignore_walls or self.last_scan is None:
            return False
        near = self.last_scan < 1.5 * self.neighbor_dist
        mid = int(np.argmin(np.abs(self.angles)))
        if not near[mid]:
            return False
        lo = mid
        while lo > 0 and near[lo - 1]:
            lo -= 1
        hi = mid
        while hi < len(near) - 1 and near[hi + 1]:
            hi += 1
        p = lambda i: np.array([self.last_scan[i] * np.cos(self.angles[i]), self.last_scan[i] * np.sin(self.angles[i])])
        return float(np.linalg.norm(p(hi) - p(lo))) > self.max_robot_width

    def state_machine(self):
        now = self.get_clock().now()
        elapsed = (now - self.state_start).nanoseconds / 1e9
        cmd = String()

        if self.state == "FORWARD":
            if self.close_robot_detected() and self.close_wall_detected():
                self.state = "AVOID_WALL"
                self.state_start = now
                self.wall_turn = random.choice(["turn_slow_left", "turn_slow_right"])
                cmd.data = self.wall_turn
            elif self.close_robot_detected():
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
                # drawn once per wakeup: drawing it again every 0.1 s made the robot jitter in place
                self.wakeup_cmd = random.choice(["forward", "turn_slow_left", "turn_slow_right"])

        elif self.state == "AVOID_WALL":
            # turn on the spot until the wall is out of the front cone, then go on
            if self.close_robot_detected() and elapsed < 6.0:
                cmd.data = self.wall_turn
            else:
                self.state = "FORWARD"
                self.state_start = now
                cmd.data = "forward"

        elif self.state == "WAKEUP":
            if elapsed < self.wakeup_move_time:
                # the random move never drives into what is in front: a turn instead
                if self.wakeup_cmd == "forward" and self.close_robot_detected():
                    self.wakeup_cmd = random.choice(["turn_slow_left", "turn_slow_right"])
                cmd.data = self.wakeup_cmd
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
    except Exception:
        if rclpy.ok():   # errors after Ctrl-C / launch shutdown are expected: exit quietly
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()