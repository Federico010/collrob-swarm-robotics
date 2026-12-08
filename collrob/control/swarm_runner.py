#!/usr/bin/env python3
"""All the robots of the swarm in ONE process.

swarm.launch.py used to start three Python processes per robot (move.py, swarm_robot.py, main.py): 60 processes for
20 robots, each with its own interpreter and DDS participant. This runner creates the same three nodes for every robot,
in the robot's namespace (/robot_<i>), and spins them all in one executor. The node classes are the ones of the
single-robot launch files, unchanged.

  ros2 run collrob swarm_runner.py --ros-args -p num_robots:=20
"""
import importlib.util
import os

import rclpy  # type: ignore
from ament_index_python.packages import get_package_share_directory  # type: ignore
from rclpy.executors import SingleThreadedExecutor  # type: ignore
from rclpy.node import Node  # type: ignore


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def main():
    rclpy.init()
    cfg = Node('swarm_runner')
    n = cfg.declare_parameter('num_robots', 20).value
    share = get_package_share_directory('collrob')
    move = load(os.path.join(share, 'sensors', 'move.py'), 'collrob_move')
    swarm = load(os.path.join(share, 'sensors', 'swarm_robot.py'), 'collrob_swarm_robot')
    relay = load(os.path.join(share, 'control', 'main.py'), 'collrob_main')
    nodes = []
    for i in range(n):
        ns = f'/robot_{i}'
        nodes += [move.MovementController(namespace=ns), swarm.SwarmRobot(namespace=ns), relay.RobotMain(namespace=ns)]
    ex = SingleThreadedExecutor()
    for node in nodes + [cfg]:
        ex.add_node(node)
    cfg.get_logger().info(f'{n} robots, {len(nodes)} nodes in one process')
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    except Exception:
        if rclpy.ok():   # a timer publishing after Ctrl-C / launch shutdown: expected, exit quietly
            raise
    finally:
        for node in nodes + [cfg]:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
