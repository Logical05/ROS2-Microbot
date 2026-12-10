#!/usr/bin/env python3

import math

from geometry_msgs.msg import Point, Pose, TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from tf_transformations import euler_from_quaternion

from ubot_control.formation_reservations import (
    FormationReservationManager,
    reservation_qos,
)
from ubot_control.neighbor_manager import NeighborManager
from ubot_control.potential_field_controller import PotentialFieldController
from ubot_control.triangular_lattice import TriangularLattice
from ubot_control.ubot_config import UBotConfig
from ubot_interfaces.msg import Monitor, SlotReservation


@staticmethod
def yaw_from_pose(pose: Pose) -> float:
    return euler_from_quaternion(
        (
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w,
        )
    )[2]


class UBotNode(Node):
    """ROS interface for one U-bot and its formation behavior."""

    def __init__(self):
        super().__init__("ubot")

        self._config = UBotConfig.from_node(self)
        self._neighbors = NeighborManager(
            self._config.robot_index,
            self._config.detected_radius,
        )
        self._reservation_manager = FormationReservationManager(
            self._config.robot_index + 1,
            self._config.reservation_lease_seconds,
        )
        self._controller = PotentialFieldController(
            influence_distance=self._config.influence_distance,
            min_separation_distance=self._config.min_separation_distance,
            attractive_gain=self._config.attractive_gain,
            repulsive_gain=self._config.repulsive_gain,
            max_repulsive_force=self._config.max_repulsive_force,
            max_linear_velocity=self._config.max_linear_velocity,
            max_angular_velocity=self._config.max_angular_velocity,
            angular_gain=self._config.angular_gain,
            position_tolerance=self._config.position_tolerance,
            yaw_tolerance=self._config.yaw_tolerance,
        )
        self._lattice = TriangularLattice(
            self._config.lattice_edge_length,
            self._config.lattice_yaw,
        )

        self._pose = Pose()
        self._has_pose = False

        self._goal = (0.0, 0.0)

        self._create_subscribers()
        self._create_publishers()
        self.create_timer(0.02, self._publish_velocity)
        self.create_timer(1.0, self._publish_reservation_heartbeat)

        self.get_logger().info(
            f"UBot initialized for robot {self._config.robot_index + 1} "
            f"with detection radius {self._config.detected_radius:.2f} m."
        )

    def _create_subscribers(self) -> None:
        self.create_subscription(
            Odometry,
            "/swarm/gz_odom_ground_truth",
            self._odometry_callback,
            10,
        )
        self.create_subscription(
            Point,
            "/swarm/goal_position",
            self._goal_callback,
            10,
        )
        self.create_subscription(
            SlotReservation,
            "/swarm/slot_reservations",
            self._reservation_callback,
            reservation_qos(),
        )

    def _create_publishers(self) -> None:
        self._reservation_publisher = self.create_publisher(
            SlotReservation,
            "/swarm/slot_reservations",
            reservation_qos(),
        )
        self._velocity_publisher = self.create_publisher(
            TwistStamped,
            "diff_drive_controller/cmd_vel",
            10,
        )
        self._monitor_publisher = self.create_publisher(
            Monitor,
            "/swarm/monitor_info",
            10,
        )

    def _odometry_callback(self, msg: Odometry) -> None:
        self._neighbors.update(msg)
        robot_index = NeighborManager.robot_index_from_frame_id(msg.header.frame_id)
        if robot_index != self._config.robot_index:
            return

        self._pose = msg.pose.pose
        self._has_pose = True
        if self._distance_to_group() <= self._config.slot_claim_radius:
            self._reserve_slot(yaw_from_pose(self._pose))

    def _goal_callback(self, msg: Point) -> None:
        self._goal = (msg.x, msg.y)
        self._controller.set_goal(msg.x, msg.y)
        self._reservation_manager.set_goal(msg.x, msg.y)

    def _reservation_callback(self, msg: SlotReservation) -> None:
        self._reservation_manager.receive(msg)

    def _publish_velocity(self) -> None:
        if not self._has_pose:
            return

        prior_reservation = self._reservation_manager.own_reservation()
        assignments = self._reservation_manager.assignments()
        current_reservation = self._reservation_manager.own_reservation()
        if (
            current_reservation is not None
            and prior_reservation is not None
            and current_reservation.slot_index != prior_reservation.slot_index
        ):
            self._publish_reservation(current_reservation)

        robot_id = self._config.robot_index + 1
        target_position = self._controller.goal
        target_yaw = None
        if robot_id in assignments:
            leader = self._reservation_manager.leader()
            if leader is not None:
                target_position, target_yaw = self._lattice.target_for_slot(
                    assignments[robot_id],
                    (float(self._controller.goal[0]), float(self._controller.goal[1])),
                    len(assignments),
                    yaw_offset=leader.yaw,
                )

        neighbors = [
            (pose.position.x, pose.position.y)
            for _, pose, _ in self._neighbors.get_neighbor_robots()
        ]
        linear, angular = self._controller.compute_velocity(
            (self._pose.position.x, self._pose.position.y),
            yaw_from_pose(self._pose),
            neighbors,
            target_position,
            target_yaw,
        )

        monitor = Monitor()
        monitor.robot_id = self._config.robot_index + 1
        monitor.force_x = self._controller.force[0]
        monitor.force_y = self._controller.force[1]
        self._monitor_publisher.publish(monitor)

        command = TwistStamped()
        command.header.stamp = self.get_clock().now().to_msg()
        command.twist.linear.x = linear
        command.twist.angular.z = angular
        self._velocity_publisher.publish(command)

    def _reserve_slot(self, yaw: float) -> None:
        reservation = self._reservation_manager.reserve_first_available(
            yaw,
            self.get_clock().now().nanoseconds,
        )
        if reservation is not None:
            self._publish_reservation(reservation)

    def _publish_reservation_heartbeat(self) -> None:
        reservation = self._reservation_manager.own_reservation()
        if reservation is not None:
            self._publish_reservation(reservation)

    def _publish_reservation(self, reservation: SlotReservation) -> None:
        self._reservation_publisher.publish(reservation)

    def _distance_to_group(self) -> float:
        distance = math.hypot(
            self._pose.position.x - self._goal[0], self._pose.position.y - self._goal[1]
        )

        reservations = self._reservation_manager.active_reservations()
        if not reservations:
            return distance

        group_radius = max(
            [
                math.hypot(
                    reservation.goal_x - self._goal[0],
                    reservation.goal_y - self._goal[1],
                )
                for reservation in reservations.values()
            ]
        )
        return distance - group_radius


def main(args=None):
    rclpy.init(args=args)
    node = None

    try:
        node = UBotNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
