from dataclasses import dataclass
import math

from rclpy.node import Node


@dataclass(frozen=True)
class UBotConfig:
    robot_index: int
    detected_radius: float
    slot_claim_radius: float
    reservation_lease_seconds: float
    influence_distance: float
    min_separation_distance: float
    attractive_gain: float
    repulsive_gain: float
    max_repulsive_force: float
    max_linear_velocity: float
    max_angular_velocity: float
    angular_gain: float
    position_tolerance: float
    yaw_tolerance: float
    lattice_edge_length: float
    lattice_yaw: float

    @classmethod
    def from_node(cls, node: Node) -> "UBotConfig":
        config = cls(
            robot_index=cls._integer_parameter(node, "idx", 1) - 1,
            detected_radius=cls._float_parameter(node, "detected_radius", 1.0),
            slot_claim_radius=cls._float_parameter(node, "slot_claim_radius", 0.75),
            reservation_lease_seconds=cls._float_parameter(
                node, "reservation_lease_seconds", 5.0
            ),
            influence_distance=cls._float_parameter(node, "influence_distance", 0.5),
            min_separation_distance=cls._float_parameter(
                node, "min_separation_distance", 0.35
            ),
            attractive_gain=cls._float_parameter(node, "attractive_gain", 0.1),
            repulsive_gain=cls._float_parameter(node, "repulsive_gain", 0.08),
            max_repulsive_force=cls._float_parameter(node, "max_repulsive_force", 5.0),
            max_linear_velocity=cls._float_parameter(node, "max_linear_velocity", 0.3),
            max_angular_velocity=cls._float_parameter(
                node, "max_angular_velocity", 1.5
            ),
            angular_gain=cls._float_parameter(node, "angular_gain", 2.0),
            position_tolerance=cls._float_parameter(node, "position_tolerance", 0.01),
            yaw_tolerance=cls._float_parameter(node, "yaw_tolerance", 0.05),
            lattice_edge_length=cls._float_parameter(node, "lattice_edge_length", 1.2),
            lattice_yaw=cls._float_parameter(node, "lattice_yaw", 0.0),
        )
        config.validate()
        return config

    @staticmethod
    def _integer_parameter(node: Node, name: str, default: int) -> int:
        value = node.declare_parameter(name, default).value
        if isinstance(value, bool) or not isinstance(value, int):
            raise ValueError(f"{name} must be an integer")
        return value

    @staticmethod
    def _float_parameter(node: Node, name: str, default: float) -> float:
        value = node.declare_parameter(name, default).value
        if (
            isinstance(value, bool)
            or not isinstance(value, (int, float))
            or not math.isfinite(value)
        ):
            raise ValueError(f"{name} must be a finite number")
        return float(value)

    def validate(self) -> None:
        if self.robot_index < 0:
            raise ValueError("idx parameter must be greater than 0")
        if self.detected_radius <= 0.0:
            raise ValueError("detected_radius must be positive")
        if self.slot_claim_radius <= 0.0:
            raise ValueError("slot_claim_radius must be positive")
        if self.reservation_lease_seconds <= 1.0:
            raise ValueError("reservation_lease_seconds must be greater than 1.0")
        if not (0.0 < self.influence_distance < self.detected_radius):
            raise ValueError(
                "influence_distance must be between 0.0 and detected_radius"
            )
        if self.min_separation_distance <= 0.0:
            raise ValueError("min_separation_distance must be positive")
        if self.attractive_gain <= 0.0:
            raise ValueError("attractive_gain must be positive")
        if self.repulsive_gain <= 0.0:
            raise ValueError("repulsive_gain must be positive")
        if self.max_repulsive_force <= 0.0:
            raise ValueError("max_repulsive_force must be positive")
        if self.max_linear_velocity <= 0.0:
            raise ValueError("max_linear_velocity must be positive")
        if self.max_angular_velocity <= 0.0:
            raise ValueError("max_angular_velocity must be positive")
        if self.angular_gain <= 0.0:
            raise ValueError("angular_gain must be positive")
        if self.position_tolerance < 0.0:
            raise ValueError("position_tolerance must be positive")
        if self.yaw_tolerance < 0.0:
            raise ValueError("yaw_tolerance must be positive")
        if self.lattice_edge_length <= 0.0:
            raise ValueError("lattice_edge_length must be positive")
        if self.lattice_yaw < 0.0 or self.lattice_yaw > 2 * math.pi:
            raise ValueError("lattice_yaw must be between 0.0 and 2*pi")
