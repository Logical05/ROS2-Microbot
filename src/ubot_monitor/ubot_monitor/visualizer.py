import pygame
import math
import rclpy

from ubot_monitor.analyzer import SwarmAnalyzer
from ubot_control.triangular_lattice import TriangularLattice


class PygameVisualizer:
    WIDTH = 1200
    HEIGHT = 800

    MAP_WIDTH = 800
    PANEL_WIDTH = WIDTH - MAP_WIDTH

    BACKGROUND = (20, 23, 29)
    GRID = (40, 44, 52)
    WHITE = (235, 235, 235)
    BLACK = (0, 0, 0)
    MUTED = (150, 155, 165)

    BLUE = (50, 170, 255)
    GREEN = (50, 210, 130)
    YELLOW = (255, 190, 50)
    RED = (255, 65, 75)
    PURPLE = (190, 120, 255)
    ORANGE = (255, 145, 65)
    CYAN = (70, 230, 230)

    def __init__(self):
        pygame.init()
        self.screen = pygame.display.set_mode((self.WIDTH, self.HEIGHT))
        pygame.display.set_caption("UBOT - Swarm Robotics Monitor")

        self.clock = pygame.time.Clock()

        self.font = pygame.font.SysFont("Arial", 17)
        self.small_font = pygame.font.SysFont("Arial", 13)
        self.heading_font = pygame.font.SysFont("Arial", 15, bold=True)
        self.title_font = pygame.font.SysFont("Arial", 22, bold=True)

        self.running = True

        self.view_center = (0.0, 0.0)
        self.scale = 50.0
        self.panel_scroll_offset = 0
        self.panel_content_height = self.HEIGHT
        self.text_target = self.screen
        self.panel_surface = pygame.Surface((self.PANEL_WIDTH, self.HEIGHT))

    # --------------------------------------------------------
    # COLLISION DETECTION
    # --------------------------------------------------------
    def detect_collisions(self, distances, min_separation_distance):
        collision_robots = set()
        for item in distances:
            if item["distance"] < min_separation_distance:
                collision_robots.add(item["robot_a"])
                collision_robots.add(item["robot_b"])
        return collision_robots

    # --------------------------------------------------------
    # COORDINATE TRANSFORMATION
    # --------------------------------------------------------

    def update_view(self, robots, detected_radius, slot_positions=None):
        slot_positions = slot_positions or []
        if not robots and not slot_positions:
            self.view_center = (0.0, 0.0)
            self.scale = 50.0
            return

        xs = [robot["x"] for robot in robots.values()]
        ys = [robot["y"] for robot in robots.values()]
        xs.extend(slot["x"] for slot in slot_positions)
        ys.extend(slot["y"] for slot in slot_positions)

        min_x = min(xs)
        max_x = max(xs)

        min_y = min(ys)
        max_y = max(ys)

        padding = max(detected_radius, 1.0) + 0.5

        min_x -= padding
        max_x += padding

        min_y -= padding
        max_y += padding

        world_width = max(max_x - min_x, 1.0)
        world_height = max(max_y - min_y, 1.0)

        self.view_center = ((min_x + max_x) / 2.0, (min_y + max_y) / 2.0)
        self.scale = min(
            (self.MAP_WIDTH - 80) / world_width, (self.HEIGHT - 80) / world_height
        )

    def get_slot_positions(self, reservations, edge_length, yaw_offset):
        if not reservations:
            return []

        participant_count = len(reservations)
        leader = min(
            reservations.values(),
            key=lambda reservation: (
                reservation["request_time_ns"],
                reservation["robot_id"],
            ),
        )
        lattice = TriangularLattice(edge_length, yaw_offset)
        positions = []
        for reservation in reservations.values():
            slot_index = reservation["slot_index"]
            if slot_index >= participant_count:
                continue
            (x, y), _ = lattice.target_for_slot(
                slot_index,
                (reservation["goal_x"], reservation["goal_y"]),
                participant_count,
                yaw_offset=leader["yaw"],
            )
            positions.append(
                {
                    "robot_id": reservation["robot_id"],
                    "slot_index": slot_index,
                    "x": x,
                    "y": y,
                }
            )
        return positions

    def draw_slot_positions(self, slot_positions):
        for slot in slot_positions:
            sx, sy = self.world_to_screen(slot["x"], slot["y"])
            pygame.draw.circle(self.screen, self.CYAN, (sx, sy), 13, 2)
            pygame.draw.circle(self.screen, self.CYAN, (sx, sy), 3)
            label = self.small_font.render(
                f'R{slot["robot_id"]} S{slot["slot_index"]}',
                True,
                self.CYAN,
            )
            self.screen.blit(label, (sx + 15, sy - 9))

    def world_to_screen(self, x, y):
        cx, cy = self.view_center
        sx = self.MAP_WIDTH / 2 + (x - cx) * self.scale
        sy = self.HEIGHT / 2 - (y - cy) * self.scale
        return int(sx), int(sy)

    # --------------------------------------------------------
    # GRID
    # --------------------------------------------------------

    def draw_grid(self):
        for x in range(0, self.MAP_WIDTH, 50):
            pygame.draw.line(self.screen, self.GRID, (x, 0), (x, self.HEIGHT))

        for y in range(0, self.HEIGHT, 50):
            pygame.draw.line(self.screen, self.GRID, (0, y), (self.MAP_WIDTH, y))

        # World origin
        ox, oy = self.world_to_screen(0, 0)
        pygame.draw.line(self.screen, (100, 100, 110), (ox - 10, oy), (ox + 10, oy), 2)
        pygame.draw.line(self.screen, (100, 100, 110), (ox, oy - 10), (ox, oy + 10), 2)

    # --------------------------------------------------------
    # COMMUNICATION AND INFLUENCE RADIUS
    # --------------------------------------------------------

    def draw_radii(self, robots, detected_radius, influence_distance):
        for robot_id, robot in robots.items():
            sx, sy = self.world_to_screen(robot["x"], robot["y"])

            # Communication radius
            radius = int(detected_radius * self.scale)
            pygame.draw.circle(self.screen, (45, 95, 140), (sx, sy), radius, 1)

            # Influence radius
            influence_radius = int(influence_distance * self.scale)
            pygame.draw.circle(self.screen, self.ORANGE, (sx, sy), influence_radius, 1)

    # --------------------------------------------------------
    # CENTROID
    # --------------------------------------------------------

    def draw_centroid(self, robots, centroid):
        if centroid is None:
            return

        cx, cy = centroid
        sx, sy = self.world_to_screen(cx, cy)

        # Lines between robots and centroid
        for robot_id, robot in robots.items():
            rx, ry = self.world_to_screen(robot["x"], robot["y"])
            pygame.draw.line(self.screen, self.PURPLE, (rx, ry), (sx, sy), 1)

        # Centroid marker
        pygame.draw.circle(self.screen, self.PURPLE, (sx, sy), 9)
        pygame.draw.circle(self.screen, self.WHITE, (sx, sy), 9, 2)

        label = self.font.render("CENTROID", True, self.PURPLE)
        self.screen.blit(label, (sx + 12, sy - 20))

    # --------------------------------------------------------
    # ROBOT CONNECTIONS AND COLLISION WARNINGS
    # --------------------------------------------------------

    def draw_connections(self, robots, distances, min_separation_distance):
        for item in distances:
            a = robots[item["robot_a"]]
            b = robots[item["robot_b"]]

            ax, ay = self.world_to_screen(a["x"], a["y"])
            bx, by = self.world_to_screen(b["x"], b["y"])

            distance = item["distance"]
            if distance >= min_separation_distance:
                continue

            color = self.RED
            width = 3
            pygame.draw.line(self.screen, color, (ax, ay), (bx, by), width)

    # --------------------------------------------------------
    # ROBOTS AND ORIENTATION
    # --------------------------------------------------------

    def draw_arrow(
        self, x, y, yaw, color=WHITE, length=25.0, arrow_size=11.0, arrow_width=3
    ):
        end_x = x + math.cos(yaw) * length
        end_y = y - math.sin(yaw) * length

        pygame.draw.line(
            self.screen, color, (x, y), (int(end_x), int(end_y)), arrow_width
        )

        # Arrowhead
        angle = yaw
        left = (
            end_x - arrow_size * math.cos(angle - 0.5),
            end_y + arrow_size * math.sin(angle - 0.5),
        )
        right = (
            end_x - arrow_size * math.cos(angle + 0.5),
            end_y + arrow_size * math.sin(angle + 0.5),
        )
        pygame.draw.polygon(
            self.screen,
            color,
            [
                (int(end_x), int(end_y)),
                (int(left[0]), int(left[1])),
                (int(right[0]), int(right[1])),
            ],
        )

    def draw_robots(self, robots, distances, min_separation_distance):
        # Identify robots involved in collisions
        collision_robots = self.detect_collisions(distances, min_separation_distance)

        for robot_id, robot in robots.items():
            sx, sy = self.world_to_screen(robot["x"], robot["y"])

            # Orientation
            self.draw_arrow(sx, sy, robot["yaw"])

            # Robot color
            if robot_id in collision_robots:
                color = self.RED
            else:
                color = self.BLUE

            pygame.draw.circle(self.screen, color, (sx, sy), 11)
            pygame.draw.circle(self.screen, self.WHITE, (sx, sy), 11, 2)

            # Force vector
            fx = robot["force_x"]
            fy = robot["force_y"]

            force_magnitude = min(3.0, math.sqrt(fx**2 + fy**2))
            if force_magnitude > 1e-6:
                force_yaw = math.atan2(fy, fx)
                arrow_length = force_magnitude * self.scale
                self.draw_arrow(
                    sx,
                    sy,
                    force_yaw,
                    color=(255, 220, 0),
                    length=arrow_length,
                    arrow_size=15.0,
                    arrow_width=4,
                )

            # Robot ID
            display_id = robot_id
            label = self.heading_font.render(display_id, True, self.BLACK)
            label_rect = label.get_rect(center=(sx, sy))
            self.screen.blit(label, label_rect)

    # --------------------------------------------------------
    # RIGHT PANEL
    # --------------------------------------------------------

    def draw_panel_background(self):
        pygame.draw.rect(
            self.screen,
            (29, 33, 42),
            (self.MAP_WIDTH, 0, self.PANEL_WIDTH, self.HEIGHT),
        )
        pygame.draw.line(
            self.screen,
            (70, 75, 90),
            (self.MAP_WIDTH, 0),
            (self.MAP_WIDTH, self.HEIGHT),
            2,
        )

    def draw_text(self, text, x, y, color=None, font=None):
        if color is None:
            color = self.WHITE
        if font is None:
            font = self.font
        label = font.render(str(text), True, color)
        self.text_target.blit(label, (x, y))

    def draw_statistics(self, robots, statistics):
        x = 20
        y = 24

        self.draw_text("SWARM STATISTICS", x, y, self.WHITE, self.title_font)

        y += 42
        self.draw_text(f"Robots: {len(robots)}", x, y, self.BLUE)

        y += 28
        for name in ["min", "max", "avg"]:
            value = statistics[name]
            if value is None:
                value_text = "N/A"
            else:
                value_text = f"{value:.3f} m"

            self.draw_text(
                f"{name.upper()} DISTANCE: {value_text}",
                x,
                y,
                self.WHITE,
                self.small_font,
            )
            y += 25
        self.draw_text(
            "Scroll: mouse wheel or Page Up / Page Down",
            x,
            y + 3,
            self.MUTED,
            self.small_font,
        )
        return y + 25

    def draw_formation(self, centroid, centroid_distances, y):
        x = 20

        pygame.draw.line(
            self.panel_surface, (70, 75, 90), (x, y), (self.PANEL_WIDTH - 20, y)
        )
        y += 14
        self.draw_text("FORMATION", x, y, self.PURPLE, self.heading_font)

        y += 28
        if centroid is None:
            self.draw_text("Waiting for robots...", x, y, self.MUTED, self.small_font)
            return y + 20
        self.draw_text(
            f"Centroid X: {centroid[0]:.3f} m", x, y, self.WHITE, self.small_font
        )

        y += 23
        self.draw_text(
            f"Centroid Y: {centroid[1]:.3f} m", x, y, self.WHITE, self.small_font
        )

        # Formation distances
        y += 29
        self.draw_text("ROBOT DISTANCE TO CENTROID", x, y, self.MUTED, self.small_font)

        y += 23
        for robot_id, distance in centroid_distances.items():
            self.draw_text(
                f"Ubot{robot_id}: {distance:.3f} m", x, y, self.WHITE, self.small_font
            )

            y += 21
        return y + 12

    def draw_proximity_panel(self, distances, min_separation_distance, y):
        x = 20

        pygame.draw.line(
            self.panel_surface, (70, 75, 90), (x, y), (self.PANEL_WIDTH - 20, y)
        )
        y += 14

        self.draw_text("ROBOT PROXIMITY", x, y, self.YELLOW, self.heading_font)

        collision_pairs = [
            item for item in distances if item["distance"] < min_separation_distance
        ]

        y += 28
        if collision_pairs:
            self.draw_text(
                f"COLLISION DETECTED: {len(collision_pairs)}",
                x,
                y,
                self.RED,
                self.small_font,
            )
        else:
            self.draw_text("ALL PAIRS SAFE", x, y, self.GREEN, self.small_font)

        y += 25
        self.draw_text("ROBOT PAIR DISTANCES", x, y, self.MUTED, self.small_font)

        y += 22
        if not distances:
            self.draw_text(
                "Waiting for robot pairs...", x, y, self.MUTED, self.small_font
            )
            return y + 24

        for item in distances:
            robot_a = item["robot_a"]
            robot_b = item["robot_b"]
            distance = item["distance"]

            is_collision = distance < min_separation_distance
            color = self.RED if is_collision else self.GREEN
            status = "COLLISION" if is_collision else "SAFE"

            self.draw_text(
                f"Ubot{robot_a} <-> Ubot{robot_b}", x, y, self.WHITE, self.small_font
            )
            self.draw_text(
                f"{distance:.3f} m [{status}]", x + 190, y, color, self.small_font
            )

            y += 21
        return y + 12

    def draw_legend(self, detected_radius, influence_distance, min_separation_distance):
        x = 20
        y = 15

        self.draw_text("SWARM MAP", x, y, self.WHITE, self.title_font)

        y += 40
        self.draw_text(
            f"Communication: {detected_radius:.2f} m", x, y, self.BLUE, self.small_font
        )

        y += 20
        self.draw_text(
            f"Influence: {influence_distance:.2f} m", x, y, self.ORANGE, self.small_font
        )

        y += 20
        self.draw_text(
            f"Min separation: {min_separation_distance:.2f} m",
            x,
            y,
            self.RED,
            self.small_font,
        )

    def draw_panel(
        self,
        robots,
        statistics,
        centroid,
        centroid_distances,
        distances,
        min_separation_distance,
    ):
        self.panel_content_height = max(
            self.HEIGHT,
            520 + 24 * (len(robots) + len(distances)),
        )
        if self.panel_surface.get_height() != self.panel_content_height:
            self.panel_surface = pygame.Surface(
                (self.PANEL_WIDTH, self.panel_content_height)
            )
        self.panel_surface.fill((29, 33, 42))

        previous_target = self.text_target
        self.text_target = self.panel_surface
        try:
            y = self.draw_statistics(robots, statistics)
            y = self.draw_formation(centroid, centroid_distances, y + 16)
            self.draw_proximity_panel(distances, min_separation_distance, y + 16)
        finally:
            self.text_target = previous_target

        max_scroll = max(0, self.panel_content_height - self.HEIGHT)
        self.panel_scroll_offset = min(self.panel_scroll_offset, max_scroll)
        self.screen.blit(
            self.panel_surface,
            (self.MAP_WIDTH, 0),
            (0, self.panel_scroll_offset, self.PANEL_WIDTH, self.HEIGHT),
        )
        self.draw_panel_scrollbar()

    def draw_panel_scrollbar(self):
        if self.panel_content_height <= self.HEIGHT:
            return

        track_height = self.HEIGHT - 16
        track_y = 8
        thumb_height = max(
            32,
            int(track_height * self.HEIGHT / self.panel_content_height),
        )
        max_scroll = self.panel_content_height - self.HEIGHT
        thumb_y = track_y + int(
            (track_height - thumb_height) * self.panel_scroll_offset / max_scroll
        )
        track_x = self.WIDTH - 7

        pygame.draw.rect(self.screen, (48, 53, 64), (track_x, track_y, 3, track_height))
        pygame.draw.rect(
            self.screen,
            (145, 153, 170),
            (track_x - 2, thumb_y, 7, thumb_height),
            border_radius=3,
        )

    def scroll_panel(self, amount):
        max_scroll = max(0, self.panel_content_height - self.HEIGHT)
        self.panel_scroll_offset = max(
            0, min(self.panel_scroll_offset + amount, max_scroll)
        )

    def handle_panel_event(self, event):
        mouse_x, _ = pygame.mouse.get_pos()
        if mouse_x < self.MAP_WIDTH:
            return

        if event.type == pygame.MOUSEWHEEL:
            self.scroll_panel(-event.y * 48)
        elif event.type == pygame.KEYDOWN:
            if event.key == pygame.K_PAGEUP:
                self.scroll_panel(-self.HEIGHT // 2)
            elif event.key == pygame.K_PAGEDOWN:
                self.scroll_panel(self.HEIGHT // 2)
            elif event.key == pygame.K_HOME:
                self.scroll_panel(-self.panel_content_height)
            elif event.key == pygame.K_END:
                self.scroll_panel(self.panel_content_height)

    # --------------------------------------------------------
    # MAIN RENDER LOOP
    # --------------------------------------------------------

    def run(self, node):
        while self.running and rclpy.ok():
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    self.running = False
                else:
                    self.handle_panel_event(event)

            robots = node.get_robot_positions()
            slot_positions = self.get_slot_positions(
                node.get_slot_reservations(),
                node.lattice_edge_length,
                node.lattice_yaw,
            )

            distances = SwarmAnalyzer.calculate_pairwise_distances(robots)
            centroid = SwarmAnalyzer.calculate_centroid(robots)
            centroid_distances = SwarmAnalyzer.calculate_centroid_distances(
                robots, centroid
            )
            statistics = SwarmAnalyzer.calculate_statistics(distances)

            # Update map scale
            self.update_view(robots, node.detected_radius, slot_positions)
            self.screen.fill(self.BACKGROUND)

            # Draw map
            self.draw_grid()
            self.draw_radii(robots, node.detected_radius, node.influence_distance)
            self.draw_centroid(robots, centroid)
            self.draw_connections(robots, distances, node.min_separation_distance)
            self.draw_robots(robots, distances, node.min_separation_distance)
            self.draw_slot_positions(slot_positions)
            self.draw_legend(
                node.detected_radius,
                node.influence_distance,
                node.min_separation_distance,
            )

            # Draw information panel
            self.draw_panel_background()
            self.draw_panel(
                robots,
                statistics,
                centroid,
                centroid_distances,
                distances,
                node.min_separation_distance,
            )
            pygame.display.flip()

            self.clock.tick(30)

        self.running = False
