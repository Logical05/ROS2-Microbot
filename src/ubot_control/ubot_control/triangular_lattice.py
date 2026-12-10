import math
import numpy as np


class TriangularLattice:
    """Generate edge-midpoint targets for a growing triangular strip."""

    def __init__(self, edge_length: float, yaw_offset: float = 0.0):
        if edge_length <= 0.0:
            raise ValueError("edge_length must be positive")

        self._edge_length = edge_length
        self._yaw_offset = yaw_offset

    def target_for_slot(
        self,
        slot_index: int,
        center: tuple[float, float],
        participant_count: int,
        yaw_offset: float = 0.0,
    ) -> tuple[tuple[float, float], float | None]:
        if slot_index < 0:
            print(f"Warning: slot_index must not be negative ({slot_index})")
            return ((center[0], center[1]), None)
        if participant_count <= slot_index:
            print(
                f"Warning: participant_count must be greater than slot_index ({participant_count} <= {slot_index})"
            )
            return ((center[0], center[1]), None)

        geometries = self._edge_geometries(participant_count)
        midpoint, edge_yaw = geometries[slot_index]
        centroid = np.mean([point for point, _ in geometries], axis=0)
        midpoint -= centroid

        yaw_offset += self._yaw_offset
        cosine = math.cos(yaw_offset)
        sine = math.sin(yaw_offset)
        rotated_midpoint = np.array(
            [
                cosine * midpoint[0] - sine * midpoint[1],
                sine * midpoint[0] + cosine * midpoint[1],
            ]
        )
        target = rotated_midpoint + np.asarray(center, dtype=float)

        return (
            (float(target[0]), float(target[1])),
            edge_yaw + yaw_offset,
        )

    def _edge_geometries(self, robot_count: int) -> list[tuple[np.ndarray, float]]:
        height = self._edge_length * math.sqrt(3.0) / 2.0
        vertices = [
            np.array([-self._edge_length / 2.0, -height / 3.0]),
            np.array([self._edge_length / 2.0, -height / 3.0]),
            np.array([0.0, 2.0 * height / 3.0]),
        ]
        edges = [(0, 1), (1, 2), (2, 0)]
        triangle_index = 1

        while len(edges) < robot_count:
            vertices.append(
                vertices[triangle_index]
                + vertices[triangle_index + 1]
                - vertices[triangle_index - 1]
            )
            edges.append((triangle_index, triangle_index + 2))
            if len(edges) < robot_count:
                edges.append((triangle_index + 1, triangle_index + 2))
            triangle_index += 1

        return [
            (
                (vertices[start] + vertices[end]) / 2.0,
                math.atan2(
                    vertices[end][1] - vertices[start][1],
                    vertices[end][0] - vertices[start][0],
                ),
            )
            for start, end in edges[:robot_count]
        ]
