#!/usr/bin/env python3

import os
import xacro

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):

    # ==========================================
    # LAUNCH ARGUMENTS
    # ==========================================

    robot_namespace = LaunchConfiguration("robot_namespace").perform(context)

    x = LaunchConfiguration("x")
    y = LaunchConfiguration("y")
    z = LaunchConfiguration("z")

    roll = LaunchConfiguration("roll")
    pitch = LaunchConfiguration("pitch")
    yaw = LaunchConfiguration("yaw")

    # ==========================================
    # YAML PARAMETERS
    # ==========================================

    pkg_bringup = get_package_share_directory("ubot_bringup")
    config = os.path.join(pkg_bringup, "config", "parameters.yaml")

    # ==========================================
    # ROBOT DESCRIPTION
    # ==========================================

    pkg_description = get_package_share_directory("ubot_description")

    xacro_file = os.path.join(pkg_description, "urdf", "ubot.xacro")

    robot_description = xacro.process_file(
        xacro_file, mappings={"robot_namespace": robot_namespace}
    ).toxml()  # type: ignore

    # ==========================================
    # ROBOT STATE PUBLISHER
    # ==========================================

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        namespace=robot_namespace,
        output="screen",
        parameters=[
            {
                "robot_description": robot_description,
                "use_sim_time": True,
                "frame_prefix": f"{robot_namespace}/",
            }
        ],
    )

    # ==========================================
    # SPAWN ROBOT
    # ==========================================

    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        name=f"spawn_{robot_namespace}",
        output="screen",
        arguments=[
            "-topic",
            f"/{robot_namespace}/robot_description",
            "-name",
            robot_namespace,
            "-x",
            x,
            "-y",
            y,
            "-z",
            z,
            "-R",
            roll,
            "-P",
            pitch,
            "-Y",
            yaw,
        ],
    )

    # ==========================================
    # GAZEBO BRIDGES
    # ==========================================

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        namespace=robot_namespace,
        arguments=[
            f"/model/{robot_namespace}/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry",
            f"/model/{robot_namespace}/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
        ],
        remappings=[
            (f"/model/{robot_namespace}/odometry", "/swarm/gz_odom_ground_truth"),
            (f"/model/{robot_namespace}/tf", "tf"),
        ],
        output="screen",
    )

    # ==========================================
    # CONTROLLER MANAGER PATH
    # ==========================================

    controller_manager = f"/{robot_namespace}/controller_manager"

    # ==========================================
    # JOINT STATE BROADCASTER
    # ==========================================

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        namespace=robot_namespace,
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            controller_manager,
        ],
        output="screen",
    )

    # ==========================================
    # DIFF DRIVE CONTROLLER
    # ==========================================

    diff_drive_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        namespace=robot_namespace,
        arguments=[
            "diff_drive_controller",
            "--controller-manager",
            controller_manager,
        ],
        output="screen",
    )

    # ==========================================
    # VELOCITY CONTROLLER
    # ==========================================

    velocity_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        namespace=robot_namespace,
        arguments=[
            "velocity_controller",
            "--inactive",
            "--controller-manager",
            controller_manager,
        ],
        output="screen",
    )

    # ==========================================
    # ROBOT CONTROL NODE
    # ==========================================

    ubot_control_node = Node(
        package="ubot_control",
        executable="ubot.py",
        namespace=robot_namespace,
        output="screen",
        arguments=[
            "--ros-args",
            "--log-level",
            f"{robot_namespace}:=DEBUG",
        ],
        parameters=[
            {
                "idx": int(robot_namespace.replace("ubot", "")),
                "use_sim_time": True,
            },
            config,
        ],
    )

    # ==========================================
    # CONTROLLER STARTUP SEQUENCE
    # ==========================================

    delayed_broadcaster = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_robot,
            on_exit=[joint_state_broadcaster_spawner],
        )
    )

    delayed_diff_drive_controller = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[diff_drive_controller_spawner],
        )
    )

    delayed_velocity_controller = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=diff_drive_controller_spawner,
            on_exit=[velocity_controller_spawner],
        )
    )

    delayed_ubot_control = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=velocity_controller_spawner,
            on_exit=[ubot_control_node],
        )
    )

    return [
        robot_state_publisher,
        spawn_robot,
        bridge,
        delayed_broadcaster,
        delayed_diff_drive_controller,
        delayed_velocity_controller,
        delayed_ubot_control,
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("robot_namespace", default_value="ubot"),
            DeclareLaunchArgument("x", default_value="0.0"),
            DeclareLaunchArgument("y", default_value="0.0"),
            DeclareLaunchArgument("z", default_value="0.0"),
            DeclareLaunchArgument("roll", default_value="0.0"),
            DeclareLaunchArgument("pitch", default_value="0.0"),
            DeclareLaunchArgument("yaw", default_value="0.0"),
            OpaqueFunction(function=launch_setup),
        ]
    )
