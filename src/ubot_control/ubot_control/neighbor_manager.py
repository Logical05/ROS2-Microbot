from geometry_msgs.msg import Pose, Twist
from nav_msgs.msg import Odometry


class NeighborManager:
    """Track robot odometry and nearby robots."""

    def __init__(self, idx: int, detected_radius: float):
        self._idx = idx
        self._detected_radius = detected_radius

        # Precompute squared detection radius
        self._detected_radius_sq = self._detected_radius**2

        self._name: dict[int, str] = {}
        self._pose: dict[int, Pose] = {}
        self._twist: dict[int, Twist] = {}

        self._neighbor_robots: list[tuple[int, Pose, Twist]] = []

    # ---------------------------- PUBLIC ----------------------------

    @staticmethod
    def robot_index_from_frame_id(frame_id: str) -> int | None:
        if not frame_id.endswith('/odom'):
            return None

        robot_name = frame_id[:-5].strip('/')
        if not robot_name.startswith('ubot'):
            return None

        try:
            idx = int(robot_name.removeprefix('ubot')) - 1
        except ValueError:
            return None

        return idx if idx >= 0 else None

    def update(self, msg: Odometry) -> None:
        """Update a robot's recorded odometry state."""
        idx = self.robot_index_from_frame_id(msg.header.frame_id)
        if idx is None:
            return

        self._name[idx] = f'ubot{idx + 1}'
        self._pose[idx] = msg.pose.pose
        self._twist[idx] = msg.twist.twist

    def get_neighbor_robots(self) -> list[tuple[int, Pose, Twist]]:
        """Return robots within the configured detection radius."""
        self._scan()
        return self._neighbor_robots

    def get_my_robot_state(self) -> tuple[Pose, Twist] | None:
        """Return this robot's pose and twist, if it has been registered."""
        return self._get_robot_state(self._idx)

    def get_all_robots(self) -> list[tuple[str, Pose, Twist]]:
        """Return all registered robot names and their latest states."""
        return [
            (self._name[idx], self._pose[idx], self._twist[idx])
            for idx in sorted(self._name)
        ]

    # ---------------------------- PRIVATE ----------------------------

    def _get_robot_state(self, idx: int) -> tuple[Pose, Twist] | None:
        """Return a robot's pose and twist, if it has been registered."""
        if idx not in self._pose:
            return None
        return self._pose[idx], self._twist[idx]

    def _scan(self) -> None:
        """Refresh the list of robots within the detection radius."""
        if self._idx not in self._pose:
            return

        # Update own robot kinematics
        robot_state = self.get_my_robot_state()
        if robot_state is None:
            return

        my_pose, _ = robot_state

        # Clear previous detections
        self._neighbor_robots.clear()

        for i in sorted(self._pose):
            if i == self._idx:
                continue

            robot_state = self._get_robot_state(i)
            if robot_state is None:
                continue

            pose, twist = robot_state

            dx = my_pose.position.x - pose.position.x
            dy = my_pose.position.y - pose.position.y

            if dx * dx + dy * dy <= self._detected_radius_sq:
                self._neighbor_robots.append((i, pose, twist))
