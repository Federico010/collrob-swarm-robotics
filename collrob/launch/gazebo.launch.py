#!/usr/bin/env python3
import os
import xacro # type: ignore
from ament_index_python.packages import get_package_share_directory  # type: ignore
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable, ExecuteProcess, TimerAction  # type: ignore
from launch_ros.actions import Node  # type: ignore


def generate_launch_description():

    # HEADLESS=1: Gazebo server only, the lidars rendered off-screen (EGL, ogre2), e.g. in a container or over SSH
    headless = os.environ.get("HEADLESS", "0") == "1"
    render_engine = "ogre2" if headless else "ogre"
    os.environ["IGN_GAZEBO_RENDER_ENGINE"] = render_engine

    pkg_share = get_package_share_directory('collrob')
    bridge_params = os.path.join(pkg_share, 'config', 'gz_bridge.yaml')

    world_path = os.path.join(pkg_share, "worlds", "3D_simulation.sdf")

    xacro_file = os.path.join(pkg_share, "robot_body", "single_robot.xacro")
    doc = xacro.parse(open(xacro_file))
    xacro.process_doc(doc)
    temp_urdf = "/tmp/single_robot.urdf"
    with open(temp_urdf, "w", encoding="utf-8") as f:
        f.write(doc.toxml())

    gz_resource_path = (
        f"{pkg_share}:"
        f"{pkg_share}/models:"
        f"{pkg_share}/worlds:"
        f"{pkg_share}/robot_body"
    )

    # ======================================================================
    #  START IGNITION GAZEBO 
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
    #  SPAWN ROBOT
    # ======================================================================
    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-string", open(temp_urdf, "r", encoding="utf-8").read(),
            "-name", "single_robot",
            "-allow_renaming", "false",
        ]
    )

    # ======================================================================
    #  BRIDGE
    # ======================================================================
    ros_gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        parameters=[{"config_file": bridge_params}],
        output="screen"
    )

    # ======================================================================
    #  ROS2 NODES
    # ======================================================================
    move_node = Node(
        package="collrob",
        executable="move.py",
        name="move_node",
        output="screen"
    )

    collision_avoidance_node = Node(
        package="collrob",
        executable="collision_avoidance.py",
        name="collision_avoidance_node",
        output="screen"
    )

    main_node = Node(
        package="collrob",
        executable="main.py",
        name="main_node",
        output="screen"
    )

    # Delay nodes
    delayed_nodes = TimerAction(
        period=3.0,
        actions=[move_node, collision_avoidance_node, main_node]
    )

    return LaunchDescription([
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", gz_resource_path),
        SetEnvironmentVariable("IGN_GAZEBO_RENDER_ENGINE", render_engine),
        gz_launch,
        spawn_robot,
        ros_gz_bridge,
        delayed_nodes
    ])