#!/usr/bin/env python3

import os
import math
import random

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
    OpaqueFunction,
)

from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node

# ==================================================
# SPAWN ROBOTS
# ==================================================


def spawn_robots(context, *args, **kwargs):

    # ==============================================
    # PARAMETERS
    # ==============================================

    num_robots = int(LaunchConfiguration("num_robots").perform(context))
    spawn_radius = float(LaunchConfiguration("spawn_radius").perform(context))
    min_distance = float(LaunchConfiguration("min_distance").perform(context))

    random_orientation = (
        LaunchConfiguration("random_orientation").perform(context).lower() == "true"
    )

    spawn_height = 0.1

    # ==============================================
    # VALIDATION
    # ==============================================

    if num_robots < 1:
        raise ValueError("num_robots must be at least 1")

    if spawn_radius <= 0:
        raise ValueError("spawn_radius must be greater than 0")

    if min_distance < 0:
        raise ValueError("min_distance cannot be negative")

    # ==============================================
    # SPAWN AREA
    # ==============================================

    center_x = 0.0
    center_y = 0.0

    robots = []

    max_attempts = 10000

    # ==============================================
    # GENERATE RANDOM POSITIONS
    # ==============================================

    for i in range(num_robots):
        for attempt in range(max_attempts):
            # Random angle
            angle = random.uniform(0.0, 2.0 * math.pi)

            # Uniform distribution inside circle
            distance = spawn_radius * math.sqrt(random.random())

            # Convert polar coordinates to Cartesian
            x = center_x + distance * math.cos(angle)
            y = center_y + distance * math.sin(angle)

            # Check minimum distance from other robots
            valid_position = all(
                math.hypot(x - robot["x"], y - robot["y"]) >= min_distance
                for robot in robots
            )

            if valid_position:
                break
        else:
            raise RuntimeError(
                "Unable to find valid spawn positions. "
                "Increase spawn_radius or decrease min_distance."
            )

        # ==========================================
        # RANDOM ORIENTATION
        # ==========================================

        yaw = random.uniform(-math.pi, math.pi) if random_orientation else 0.0

        # ==========================================
        # ROBOT CONFIGURATION
        # ==========================================

        robot = {
            "namespace": f"ubot{i + 1}",
            "x": x,
            "y": y,
            "z": spawn_height,
            "yaw": yaw,
        }

        robots.append(robot)

        print(
            f"\n[{robot['namespace']}]"
            f"\n Position: ({x:.2f}, {y:.2f}, {spawn_height:.2f})"
            f"\n Yaw: {math.degrees(yaw):.2f} degrees"
        )

    print("\n")

    # ==============================================
    # INCLUDE ADD_BOT.LAUNCH.PY
    # ==============================================

    pkg_bringup = get_package_share_directory("ubot_bringup")
    add_bot_file = os.path.join(pkg_bringup, "launch", "add_ubot.launch.py")

    robot_launches = []

    for robot in robots:
        robot_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(add_bot_file),
            launch_arguments={
                "robot_namespace": robot["namespace"],
                "x": str(robot["x"]),
                "y": str(robot["y"]),
                "z": str(robot["z"]),
                "yaw": str(robot["yaw"]),
            }.items(),
        )

        robot_launches.append(robot_launch)

    return robot_launches


# ==================================================
# MAIN LAUNCH
# ==================================================


def generate_launch_description():
    pkg_ros_gz_sim = get_package_share_directory("ros_gz_sim")
    pkg_bringup = get_package_share_directory("ubot_bringup")

    # ==============================================
    # GAZEBO
    # ==============================================

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": "-r empty.sdf"}.items(),
    )

    # ==============================================
    # GLOBAL CLOCK BRIDGE
    # ==============================================

    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
        ],
        output="screen",
    )

    # ==============================================
    # MONITOR
    # ==============================================

    config = os.path.join(pkg_bringup, "config", "parameters.yaml")
    monitor = Node(
        package="ubot_monitor",
        executable="monitor.py",
        namespace="swarm",
        output="screen",
        parameters=[config],
    )

    # ==============================================
    # LAUNCH DESCRIPTION
    # ==============================================

    return LaunchDescription(
        [
            # Number of robots
            DeclareLaunchArgument(
                "num_robots", default_value="4", description="Number of robots to spawn"
            ),
            # Circular spawn radius
            DeclareLaunchArgument(
                "spawn_radius",
                default_value="5.0",
                description="Radius of circular spawn area (meters)",
            ),
            # Minimum distance between robots
            DeclareLaunchArgument(
                "min_distance",
                default_value="1.5",
                description="Minimum distance between robots (meters)",
            ),
            # Random orientation
            DeclareLaunchArgument(
                "random_orientation",
                default_value="true",
                description="Enable random yaw orientation",
            ),
            # Start Gazebo
            gz_sim,
            # Global clock bridge
            clock_bridge,
            # Spawn robots after Gazebo starts
            TimerAction(
                period=3.0,
                actions=[OpaqueFunction(function=spawn_robots)],
            ),
            # Monitor
            monitor,
        ]
    )
