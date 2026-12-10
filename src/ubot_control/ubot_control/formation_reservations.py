import math
import time
from typing import Callable
from ubot_interfaces.msg import SlotReservation
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy


def reservation_qos() -> QoSProfile:
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=20,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )


class FormationReservationManager:
    """Track formation slot claims and resolve concurrent reservations."""

    def __init__(
        self,
        own_robot_id: int,
        lease_seconds: float,
        monotonic_clock: Callable[[], float] = time.monotonic,
    ):
        if own_robot_id < 1:
            raise ValueError("own_robot_id must be positive")
        if lease_seconds <= 1.0:
            raise ValueError("lease_seconds must be greater than 1.0")

        self._own_robot_id = own_robot_id
        self._lease_seconds = lease_seconds
        self._clock = monotonic_clock
        self._goal = (0.0, 0.0)
        self._reservations: dict[int, SlotReservation] = {}
        self._last_seen: dict[int, float] = {}

    @property
    def goal(self) -> tuple[float, float]:
        return self._goal

    def set_goal(self, x: float, y: float) -> None:
        if math.dist(self._goal, (x, y)) <= 1e-6:
            return

        self._goal = (x, y)
        self._reservations.clear()
        self._last_seen.clear()

    def receive(self, reservation: SlotReservation) -> None:
        if reservation.robot_id == self._own_robot_id:
            return

        current = self._reservations.get(reservation.robot_id)
        if current is None or reservation.request_time_ns >= current.request_time_ns:
            self._reservations[reservation.robot_id] = reservation
            self._last_seen[reservation.robot_id] = self._clock()

    def reserve_first_available(
        self, yaw: float, request_time_ns: int
    ) -> SlotReservation | None:
        reservations = self.active_reservations()
        if self._own_robot_id in reservations:
            return None

        assignments = self.resolve(reservations)
        occupied_slots = set(assignments.values())
        slot_index = 0
        while slot_index in occupied_slots:
            slot_index += 1

        reservation = SlotReservation(
            robot_id=self._own_robot_id,
            slot_index=slot_index,
            goal_x=self._goal[0],
            goal_y=self._goal[1],
            request_time_ns=request_time_ns,
            yaw=yaw,
        )
        self._reservations[self._own_robot_id] = reservation
        self._last_seen[self._own_robot_id] = self._clock()
        return reservation

    def active_reservations(self) -> dict[int, SlotReservation]:
        self._expire_remote_reservations()
        return {
            robot_id: reservation
            for robot_id, reservation in self._reservations.items()
            if math.isclose(reservation.goal_x, self._goal[0], abs_tol=1e-6)
            and math.isclose(reservation.goal_y, self._goal[1], abs_tol=1e-6)
        }

    def assignments(self) -> dict[int, int]:
        reservations = self.active_reservations()
        assignments = self.resolve(reservations)
        self._update_own_assignment(reservations, assignments)
        return assignments

    def leader(self) -> SlotReservation | None:
        reservations = self.active_reservations()
        if not reservations:
            return None
        return min(
            reservations.values(),
            key=lambda reservation: (
                reservation.request_time_ns,
                reservation.robot_id,
            ),
        )

    def own_reservation(self) -> SlotReservation | None:
        return self.active_reservations().get(self._own_robot_id)

    def resolve(self, reservations: dict[int, SlotReservation]) -> dict[int, int]:
        ordered = sorted(
            reservations.values(),
            key=lambda reservation: (
                reservation.request_time_ns,
                reservation.robot_id,
            ),
        )
        assignments: dict[int, int] = {}
        occupied: set[int] = set()

        for reservation in ordered:
            slot = reservation.slot_index
            while slot in occupied:
                slot += 1
            assignments[reservation.robot_id] = slot
            occupied.add(slot)

        return assignments

    def _expire_remote_reservations(self) -> None:
        now = self._clock()
        expired_robots = [
            robot_id
            for robot_id, last_seen in self._last_seen.items()
            if robot_id != self._own_robot_id and now - last_seen > self._lease_seconds
        ]
        for robot_id in expired_robots:
            self._last_seen.pop(robot_id, None)
            self._reservations.pop(robot_id, None)

    def _update_own_assignment(
        self,
        reservations: dict[int, SlotReservation],
        assignments: dict[int, int],
    ) -> None:
        reservation = reservations.get(self._own_robot_id)
        assigned_slot = assignments.get(self._own_robot_id)
        if reservation is None or assigned_slot is None:
            return
        if reservation.slot_index == assigned_slot:
            return

        self._reservations[self._own_robot_id] = SlotReservation(
            robot_id=reservation.robot_id,
            slot_index=assigned_slot,
            goal_x=reservation.goal_x,
            goal_y=reservation.goal_y,
            request_time_ns=reservation.request_time_ns,
            yaw=reservation.yaw,
        )
        self._last_seen[self._own_robot_id] = self._clock()
