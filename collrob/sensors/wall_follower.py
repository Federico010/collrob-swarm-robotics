#!/usr/bin/env python3
"""
Right-hand wall following with the lidar only.

The robot drives forward until it meets a wall, turns left to put it on its right, then keeps it at WALL_DIST:
a line fitted to the right-side beams gives the distance to the wall and its direction, and the node steers
with symbolic commands (veer_left / veer_right / forward). Odometry is not used, so the path cannot drift.
"""
import math

import numpy as np
import rclpy  # type: ignore
from rclpy.node import Node  # type: ignore
from sensor_msgs.msg import LaserScan  # type: ignore
from std_msgs.msg import String  # type: ignore

WALL_DIST = 0.5        # desired distance from the wall [m]
FRONT_STOP = 0.65      # obstacle ahead closer than this: turn left in place [m]
SIDE_RANGE = 1.5       # beyond this the right side counts as open [m]


def fit_wall(ranges: np.ndarray, angles: np.ndarray, lo: float, hi: float, max_range: float):
    """
    Fit a line to the beams with angle in [lo, hi] (robot frame, x forward, y left).
    Returns (distance from the robot to the line, angle of the line direction w.r.t. x) or None.
    """
    sel = (angles >= lo) & (angles <= hi) & np.isfinite(ranges) & (ranges < max_range)
    if np.count_nonzero(sel) < 8:
        return None
    x, y = ranges[sel] * np.cos(angles[sel]), ranges[sel] * np.sin(angles[sel])
    pts = np.stack([x - x.mean(), y - y.mean()])
    _, vecs = np.linalg.eigh(pts @ pts.T)
    d = vecs[:, 1]                                   # main direction of the points
    if d[0] < 0:
        d = -d                                       # pointing forward
    n = np.array([-d[1], d[0]])
    dist = abs(n @ np.array([x.mean(), y.mean()]))
    return float(dist), float(math.atan2(d[1], d[0]))


def steer(dist: float, wall_angle: float) -> str:
    """Wall on the right: positive error = too far or heading away from it -> veer right."""
    u = 1.2 * (dist - WALL_DIST) - 1.0 * wall_angle
    if u > 0.12:
        return 'veer_right'
    if u < -0.12:
        return 'veer_left'
    return 'forward'


class WallFollower(Node):
    def __init__(self):
        super().__init__('wall_follower')
        self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.cmd_pub = self.create_publisher(String, '/high_level_cmd', 10)
        self.scan = None
        self.state = 'SEEK'          # SEEK -> FOLLOW
        self.create_timer(0.1, self.control)
        self.get_logger().info('Lidar wall follower started (right-hand wall).')

    def scan_callback(self, msg: LaserScan):
        r = np.array(msg.ranges, dtype=float)
        r[np.isneginf(r)] = msg.range_min            # closer than the minimum range: contact
        r[np.isnan(r) | np.isposinf(r)] = np.inf
        self.scan = (r, msg.angle_min + msg.angle_increment * np.arange(len(r)))

    def control(self):
        if self.scan is None:
            self.cmd_pub.publish(String(data='stop'))
            return
        r, a = self.scan
        front = r[np.abs(a) < math.radians(20)]
        front_min = float(np.min(front)) if front.size else np.inf

        if front_min < FRONT_STOP:
            cmd = 'left'                              # wall or corner ahead: rotate until the way is clear
            self.state = 'FOLLOW'
        elif self.state == 'SEEK':
            cmd = 'forward'
        else:
            wall = fit_wall(r, a, math.radians(-90), math.radians(-35), SIDE_RANGE)
            cmd = 'veer_right' if wall is None else steer(*wall)   # open on the right: go round the corner
        self.cmd_pub.publish(String(data=cmd))


def main(args=None):
    rclpy.init(args=args)
    node = WallFollower()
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


if __name__ == '__main__':
    main()
