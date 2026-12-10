import math
import numpy as np


class PotentialFieldController:
    def __init__(
        self,
        influence_distance: float = 0.5,
        min_separation_distance: float = 0.35,
        attractive_gain: float = 1.0,
        repulsive_gain: float = 0.08,
        max_repulsive_force: float = 5.0,
        max_linear_velocity: float = 0.3,
        max_angular_velocity: float = 1.5,
        angular_gain: float = 2.0,
        position_tolerance: float = 0.01,
        yaw_tolerance: float = 0.05,
    ):
        self._attractive_gain = attractive_gain
        self._repulsive_gain = repulsive_gain
        self._influence_distance = influence_distance
        self._min_separation_distance = min_separation_distance
        self._max_repulsive_force = max_repulsive_force
        self._max_linear_velocity = max_linear_velocity
        self._max_angular_velocity = max_angular_velocity
        self._angular_gain = angular_gain
        self._position_tolerance = position_tolerance
        self._yaw_tolerance = yaw_tolerance
        self._goal = np.array([0.0, 0.0])
        self._force = np.zeros(2)

    @property
    def goal(self) -> np.ndarray:
        return self._goal.copy()

    @property
    def force(self) -> np.ndarray:
        return self._force.copy()

    def set_goal(self, x: float, y: float) -> None:
        self._goal = np.array([x, y], dtype=float)

    def compute_velocity(
        self,
        position: tuple[float, float],
        yaw: float,
        neighbors: list[tuple[float, float]],
        target_position: tuple[float, float] | np.ndarray | None = None,
        target_yaw: float | None = None,
    ) -> tuple[float, float]:
        position_array = np.asarray(position, dtype=float)
        target: np.ndarray = (
            self._goal
            if target_position is None
            else np.asarray(target_position, dtype=float)
        )
        position_error = target - position_array

        if (
            target_yaw is not None
            and np.linalg.norm(position_error) <= self._position_tolerance
        ):
            target_yaw -= math.pi / 2
            heading_error = (
                math.atan2(
                    math.sin(2.0 * (target_yaw - yaw)),
                    math.cos(2.0 * (target_yaw - yaw)),
                )
                / 2.0
            )
            if abs(heading_error) <= self._yaw_tolerance:
                return 0.0, 0.0
            angular = self._angular_gain * heading_error
            angular = np.clip(
                angular,
                -self._max_angular_velocity,
                self._max_angular_velocity,
            )
            return 0.0, float(angular)

        self._force = self.compute_force(position_array, neighbors, target)
        force_magnitude = np.linalg.norm(self._force)

        if force_magnitude < 1e-6:
            return 0.0, 0.0

        desired_yaw = math.atan2(self._force[1], self._force[0])

        heading_error = math.atan2(
            math.sin(desired_yaw - yaw), math.cos(desired_yaw - yaw)
        )

        angular = self._angular_gain * heading_error
        angular = np.clip(
            angular,
            -self._max_angular_velocity,
            self._max_angular_velocity,
        )

        linear = min(self._max_linear_velocity, force_magnitude)
        linear *= max(0.0, math.cos(heading_error))

        return float(linear), float(angular)

    def compute_force(
        self,
        position: np.ndarray,
        neighbors: list[tuple[float, float]],
        target: np.ndarray | None = None,
    ) -> np.ndarray:
        # Attractive force toward this robot's assigned target
        target = self._goal if target is None else target
        attractive = self._attractive_gain * (target - position)

        # Repulsive force from nearby Microbots
        repulsive = np.zeros(2)

        for neighbor in neighbors:
            neighbor = np.array(neighbor, dtype=float)

            delta = position - neighbor
            distance = np.linalg.norm(delta)

            if distance < 1e-6:
                continue

            # Repulsion is active only inside influence distance
            if distance < self._influence_distance:
                effective_distance = max(distance, self._min_separation_distance)

                magnitude = (
                    self._repulsive_gain
                    * (1.0 / effective_distance - 1.0 / self._influence_distance)
                    / (effective_distance**2)
                )
                direction = delta / distance

                repulsive += magnitude * direction

        # Limit total repulsive force
        repulsive_magnitude = np.linalg.norm(repulsive)

        if repulsive_magnitude > self._max_repulsive_force:
            repulsive = (repulsive / repulsive_magnitude) * self._max_repulsive_force

        return attractive + repulsive
