"""Behaviour logic on synthetic laser scans (no Gazebo): run with `python3 -m pytest test` after sourcing ROS 2."""
import importlib.util
import math
from pathlib import Path

import numpy as np
import pytest
import rclpy
from sensor_msgs.msg import LaserScan

PKG = Path(__file__).resolve().parents[1]


def load(rel, name):
    spec = importlib.util.spec_from_file_location(name, PKG / rel)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module", autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def scan(ranges_fn, n=720, fov=math.pi):
    """A 180 deg scan like the robots' lidar (720 beams from -90 to +90 deg)."""
    m = LaserScan()
    m.angle_min, m.angle_max = -fov / 2, fov / 2
    m.angle_increment = fov / (n - 1)
    a = m.angle_min + m.angle_increment * np.arange(n)
    m.ranges = [float(ranges_fn(x)) for x in a]
    return m


def wall_ahead(d):
    return lambda a: d / math.cos(a) if abs(a) < math.radians(85) else 10.0


def box_ahead(d, half_width=0.2):
    return lambda a: d / math.cos(a) if abs(d * math.tan(a)) <= half_width else 10.0


def test_collision_avoidance_sees_an_obstacle_straight_ahead():
    ca = load("sensors/collision_avoidance.py", "ca").CollisionAvoidance()
    ca.scan_callback(scan(box_ahead(0.4, half_width=0.15)))   # a thin pillar in front, nothing on the sides
    front = ca.last_scan[np.abs(ca.angles) <= ca.front_half_angle]
    assert np.min(front) < ca.min_dist
    ca.destroy_node()


def test_swarm_robot_tells_a_wall_from_a_robot():
    sr = load("sensors/swarm_robot.py", "sr").SwarmRobot()
    sr.scan_callback(scan(wall_ahead(0.5)))
    assert sr.close_robot_detected() and sr.close_wall_detected()
    sr.scan_callback(scan(box_ahead(0.5)))
    assert sr.close_robot_detected() and not sr.close_wall_detected()
    sr.scan_callback(scan(lambda a: 10.0))
    assert not sr.close_robot_detected()
    sr.destroy_node()


def test_swarm_robot_keeps_one_move_for_the_whole_wakeup():
    mod = load("sensors/swarm_robot.py", "sr2")
    sr = mod.SwarmRobot()
    sent = []
    sr.cmd_pub.publish = lambda msg: sent.append(msg.data)
    sr.scan_callback(scan(lambda a: 10.0))
    sr.state, sr.state_start = "STOP", sr.get_clock().now() - rclpy.duration.Duration(seconds=sr.max_stop_time + 0.1)
    sr.state_machine()                     # STOP -> WAKEUP, draws the move
    for _ in range(5):
        sr.state_machine()
    wake = [c for c in sent[1:] if c != "stop"]
    assert len(set(wake)) == 1
    sr.destroy_node()


def test_yaw_from_quaternion():
    wf = load("sensors/wall_follower.py", "wf")

    class Q:
        x, y, z, w = 0.0, 0.0, math.sin(0.6), math.cos(0.6)
    assert abs(wf.yaw_from_quaternion(Q) - 1.2) < 1e-9
