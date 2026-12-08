#!/usr/bin/env python3
import os
import math
import random
import xacro  # type: ignore

from ament_index_python.packages import get_package_share_directory  # type: ignore
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable, ExecuteProcess, TimerAction, GroupAction  # type: ignore
from launch_ros.actions import Node  # type: ignore


def generate_launch_description():

    # NUM_ROBOTS=<n> (default 20, at most 20: the bridge config lists 20), SEED=<int> for repeatable spawn poses,
    # SINGLE_PROCESS=0 for the old layout of three processes per robot
    NUM_ROBOTS = int(os.environ.get("NUM_ROBOTS", "20"))
    SINGLE_PROCESS = os.environ.get("SINGLE_PROCESS", "1") == "1"
    if "SEED" in os.environ:
        random.seed(int(os.environ["SEED"]))
    ROBOT_NODES = ["move.py", "swarm_robot.py", "main.py"]

    # HEADLESS=1: Gazebo server only, the lidars rendered off-screen (EGL, ogre2), e.g. in a container or over SSH
    headless = os.environ.get("HEADLESS", "0") == "1"
    render_engine = "ogre2" if headless else "ogre"
    os.environ["IGN_GAZEBO_RENDER_ENGINE"] = render_engine

    pkg_share = get_package_share_directory("collrob")

    world_path = os.path.join(pkg_share, "worlds", "swarm_world.sdf")
    bridge_params = os.path.join(pkg_share, "config", "gz_bridge_swarm.yaml")

    xacro_file = os.path.join(pkg_share, "robot_body", "robot2.xacro")

    doc = xacro.parse(open(xacro_file))
    xacro.process_doc(doc)
    temp_urdf = "/tmp/robot2_swarm.urdf"
    with open(temp_urdf, "w", encoding="utf-8") as f:
        f.write(doc.toxml())

    urdf_content = open(temp_urdf, "r", encoding="utf-8").read()

    gz_resource_path = (
        f"{pkg_share}:"
        f"{pkg_share}/models:"
        f"{pkg_share}/worlds:"
        f"{pkg_share}/robot_body"
    )

    # ======================================================================
    #  1) START IGNITION GAZEBO
    # ======================================================================
    gz_launch = ExecuteProcess(
        cmd=[
            "ign", "gazebo",
            "-r",
            "-v", "3",
            *(["-s", "--headless-rendering"] if headless else []),
            world_path
        ],
        output="screen",
        additional_env={
            "IGN_GAZEBO_RENDER_ENGINE": render_engine,
            "GZ_SIM_RESOURCE_PATH": gz_resource_path
        }
    )

    # ======================================================================
    #  2) BRIDGE 
    # ======================================================================
    ros_gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        parameters=[{"config_file": bridge_params}],
        output="screen",
    )

    # ======================================================================
    #  5) SPAWN ROBOT 
    # ======================================================================
    launch_elems = [
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", gz_resource_path),
        SetEnvironmentVariable("IGN_GAZEBO_RENDER_ENGINE", render_engine),
        gz_launch,
        ros_gz_bridge,
    ]

    # Random position generation
    positions = []
    for _ in range(NUM_ROBOTS):
        x_pos = random.uniform(-8.0, 8.0)
        y_pos = random.uniform(-4.0, 4.0)
        yaw = random.uniform(-math.pi, math.pi)
        positions.append((x_pos, y_pos, yaw))

    SPAWN_DELAY_BASE = 1.0   
    SPAWN_DELAY_STEP = 0.2
    NODES_DELAY_BASE = 3.0   
    NODES_DELAY_STEP = 0.5

    for i in range(NUM_ROBOTS):
        robot_name = f"robot_{i}"
        robot_ns = f"/{robot_name}"
        x_pos, y_pos, yaw = positions[i]

        spawn_robot = Node(
            package="ros_gz_sim",
            executable="create",
            output="screen",
            arguments=[
                "-string", urdf_content,
                "-name", robot_name,
                "-allow_renaming", "false",
                "-x", str(x_pos),
                "-y", str(y_pos),
                "-z", "0.2",
                "-R", "0",
                "-P", "0",
                "-Y", str(yaw),
            ],
        )

        spawn_delayed = TimerAction(
            period=SPAWN_DELAY_BASE + i * SPAWN_DELAY_STEP,
            actions=[spawn_robot],
        )
        launch_elems.append(spawn_delayed)

        if SINGLE_PROCESS:
            continue
        robot_nodes = []
        for node_exec in ROBOT_NODES:
            node_name = node_exec.replace(".py", "_node")
            robot_nodes.append(
                Node(
                    package="collrob",
                    executable=node_exec,
                    name=node_name,
                    namespace=robot_ns,
                    output="screen",
                    remappings=[
                        ("/odom", f"{robot_ns}/odom"),
                        ("/scan", f"{robot_ns}/scan"),
                        ("/cmd_vel", f"{robot_ns}/cmd_vel"),
                        ("/high_level_cmd", f"{robot_ns}/high_level_cmd"),
                        ("/robot_behavior", f"{robot_ns}/robot_behavior"),
                    ],
                )
            )

        nodes_delayed = TimerAction(
            period=NODES_DELAY_BASE + i * NODES_DELAY_STEP,
            actions=[GroupAction(actions=robot_nodes)],
        )
        launch_elems.append(nodes_delayed)

    if SINGLE_PROCESS:
        # all the robots' nodes in one process (control/swarm_runner.py), started once the last robot is spawned
        launch_elems.append(TimerAction(
            period=SPAWN_DELAY_BASE + NUM_ROBOTS * SPAWN_DELAY_STEP + 2.0,
            actions=[Node(package="collrob", executable="swarm_runner.py", name="swarm_runner", output="screen",
                          parameters=[{"num_robots": NUM_ROBOTS}])],
        ))

    return LaunchDescription(launch_elems)