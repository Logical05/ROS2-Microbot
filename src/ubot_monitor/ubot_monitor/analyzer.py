import math


class SwarmAnalyzer:

    @staticmethod
    def calculate_centroid(robots):
        if not robots:
            return None

        count = len(robots)
        cx = sum(robot["x"] for robot in robots.values()) / count
        cy = sum(robot["y"] for robot in robots.values()) / count

        return cx, cy

    @staticmethod
    def calculate_pairwise_distances(robots):
        distances = []

        robot_ids = list(robots.keys())
        for i in range(len(robot_ids)):
            for j in range(i + 1, len(robot_ids)):
                id_a = robot_ids[i]
                id_b = robot_ids[j]

                a = robots[id_a]
                b = robots[id_b]

                distance = math.hypot(a["x"] - b["x"], a["y"] - b["y"])
                distances.append(
                    {"robot_a": id_a, "robot_b": id_b, "distance": distance}
                )

        return distances

    @staticmethod
    def calculate_centroid_distances(robots, centroid):
        if centroid is None:
            return {}

        cx, cy = centroid
        return {
            robot_id: math.hypot(data["x"] - cx, data["y"] - cy)
            for robot_id, data in robots.items()
        }

    @staticmethod
    def calculate_statistics(distances):
        if not distances:
            return {"min": None, "max": None, "avg": None}

        values = [item["distance"] for item in distances]
        return {
            "min": min(values),
            "max": max(values),
            "avg": sum(values) / len(values),
        }
