#!/usr/bin/env python3

import math
import threading
import time

import rclpy
from rclpy.node import Node

from rclpy.executors import ExternalShutdownException

from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from tf_transformations import euler_from_quaternion
from ubot_interfaces.msg import Monitor, SlotReservation
from ubot_control.formation_reservations import reservation_qos

import pygame

from ubot_monitor.visualizer import PygameVisualizer


class MonitorNode(Node):
    def __init__(self):
        super().__init__("monitor")

        # Parameters
        self.declare_parameter("detected_radius", 1.5)
        self.declare_parameter("influence_distance", 0.5)
        self.declare_parameter("min_separation_distance", 0.18)
        self.declare_parameter("lattice_edge_length", 1.2)
        self.declare_parameter("lattice_yaw", 0.0)

        self.detected_radius = self.get_parameter("detected_radius").value
        self.influence_distance = self.get_parameter("influence_distance").value
        self.min_separation_distance = self.get_parameter(
            "min_separation_distance"
        ).value
        self.lattice_edge_length = self.get_parameter("lattice_edge_length").value
        self.lattice_yaw = self.get_parameter("lattice_yaw").value
        self.robot_timeout = 2.0

        # Robot states
        self.robots = {}
        self.slot_reservations = {}
        self.goal_position = None
        self.lock = threading.Lock()

        # Subscriber
        self.create_subscription(
            Odometry, "/swarm/gz_odom_ground_truth", self._odometry_callback, 10
        )
        self.create_subscription(Monitor, "/swarm/monitor_info", self._monitor_callback, 10)
        self.create_subscription(Point, "/swarm/goal_position", self._goal_callback, 10)
        self.create_subscription(
            SlotReservation,
            "/swarm/slot_reservations",
            self._slot_reservation_callback,
            reservation_qos(),
        )

        self.get_logger().info("Swarm Monitor started")

    def _odometry_callback(self, msg: Odometry):
        robot_id = msg.child_frame_id

        if not robot_id:
            return

        robot_id = robot_id.replace("ubot", "").replace("/body", "")
        position = msg.pose.pose.position
        orientation = msg.pose.pose.orientation

        # Quaternion -> Yaw
        orientation = msg.pose.pose.orientation

        quaternion = (
            orientation.x,
            orientation.y,
            orientation.z,
            orientation.w,
        )

        yaw = euler_from_quaternion(quaternion)[2]

        with self.lock:
            robot = self.robots.get(robot_id)
            if robot is None:
                robot = self.robots[robot_id] = {
                    "force_x": 0.0,
                    "force_y": 0.0,
                }
            robot.update(
                {
                    "x": position.x,
                    "y": position.y,
                    "yaw": yaw,
                    "last_update": time.monotonic(),
                }
            )

    def _monitor_callback(self, msg: Monitor):
        with self.lock:
            robot_id = str(msg.robot_id)
            if robot_id in self.robots.keys():
                self.robots[robot_id]["force_x"] = msg.force_x
                self.robots[robot_id]["force_y"] = msg.force_y

    def _slot_reservation_callback(self, msg: SlotReservation):
        with self.lock:
            reservation = {
                "robot_id": int(msg.robot_id),
                "slot_index": int(msg.slot_index),
                "goal_x": float(msg.goal_x),
                "goal_y": float(msg.goal_y),
                "yaw": float(msg.yaw),
                "request_time_ns": int(msg.request_time_ns),
                "last_update": time.monotonic(),
            }
            current = self.slot_reservations.get(reservation["robot_id"])
            if (
                current is None
                or reservation["request_time_ns"] >= current["request_time_ns"]
            ):
                self.slot_reservations[reservation["robot_id"]] = reservation

    def _goal_callback(self, msg: Point):
        with self.lock:
            self.goal_position = (float(msg.x), float(msg.y))

    def get_robot_positions(self):
        now = time.monotonic()
        with self.lock:
            # Remove stale robots
            stale = [
                robot_id
                for robot_id, data in self.robots.items()
                if now - data["last_update"] > self.robot_timeout
            ]

            for robot_id in stale:
                del self.robots[robot_id]
            return {robot_id: data.copy() for robot_id, data in self.robots.items()}

    def get_slot_reservations(self):
        now = time.monotonic()
        with self.lock:
            stale = [
                robot_id
                for robot_id, data in self.slot_reservations.items()
                if now - data["last_update"] > self.robot_timeout
            ]
            for robot_id in stale:
                del self.slot_reservations[robot_id]

            reservations = {
                robot_id: data.copy()
                for robot_id, data in self.slot_reservations.items()
            }
            goal = self.goal_position

        if goal is None:
            return reservations
        return {
            robot_id: data
            for robot_id, data in reservations.items()
            if math.isclose(data["goal_x"], goal[0], abs_tol=1e-6)
            and math.isclose(data["goal_y"], goal[1], abs_tol=1e-6)
        }


# ============================================================
# MAIN
# ============================================================


def spin_node(node):
    try:
        rclpy.spin(node)
    except ExternalShutdownException:
        pass


def main(args=None):
    rclpy.init(args=args)

    node = MonitorNode()

    ros_thread = threading.Thread(target=spin_node, args=(node,), daemon=True)
    ros_thread.start()

    visualizer = PygameVisualizer()
    try:
        visualizer.run(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()

        ros_thread.join(timeout=2.0)
        node.destroy_node()
        pygame.quit()


if __name__ == "__main__":
    main()
