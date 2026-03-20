import pygame
from robot import Robot


class Stats:
    BG_COLOR = (40, 40, 40)
    TEXT_COLOR = (255, 255, 255)
    HEADER_COLOR = (100, 180, 255)
    SENSOR_ON = (0, 255, 0)
    SENSOR_OFF = (255, 0, 0)

    def __init__(self):
        self.font = None
        self.small_font = None

    def _ensure_fonts(self):
        if self.font is None:
            self.font = pygame.font.Font(None, 24)
            self.small_font = pygame.font.Font(None, 20)

    def render_panel(
        self,
        screen: pygame.Surface,
        robot: Robot,
        name: str,
        x: int,
        y: int,
        width: int,
        height: int,
    ) -> None:
        self._ensure_fonts()

        # background
        pygame.draw.rect(screen, self.BG_COLOR, (x, y, width, height))
        pygame.draw.rect(screen, self.HEADER_COLOR, (x, y, width, height), 2)

        # header
        pygame.draw.circle(screen, robot.BODY_COLOR, (x + 18, y + 18), 8)
        header = self.font.render(name, True, self.HEADER_COLOR)
        screen.blit(header, (x + 32, y + 10))

        # sensor config
        config_text = self.small_font.render(
            f"Sensors: {robot.sensor_config_name}", True, self.TEXT_COLOR
        )
        screen.blit(config_text, (x + 10, y + 35))

        # live sensor readings
        sensor_y = y + 55
        readings_text = self.small_font.render("Readings:", True, self.TEXT_COLOR)
        screen.blit(readings_text, (x + 10, sensor_y))

        if robot.sensor_offsets:
            min_x = min(s[0] for s in robot.sensor_offsets)
            max_x = max(s[0] for s in robot.sensor_offsets)
            min_y = min(s[1] for s in robot.sensor_offsets)
            max_y = max(s[1] for s in robot.sensor_offsets)
            center_x = (min_x + max_x) / 2
            center_y = (min_y + max_y) / 2
        else:
            center_x, center_y = 0, 0

        display_cx = x + 170
        display_cy = sensor_y + 30
        display_scale = 4

        for i, (dx, dy) in enumerate(robot.sensor_offsets):
            is_on = robot.read_sensor_data(i)
            color = self.SENSOR_ON if is_on else self.SENSOR_OFF
            # Map sensor local coords to screen, centered around sensor centroid
            screen_x = int(display_cx + (dx - center_x) * display_scale)
            screen_y = int(display_cy + (dy - center_y) * display_scale)
            pygame.draw.circle(screen, color, (screen_x, screen_y), 6)

        # live wheel speeds
        wheel_y = y + 105
        wheel_text = self.small_font.render("Wheels:", True, self.TEXT_COLOR)
        screen.blit(wheel_text, (x + 10, wheel_y))

        bar_max_width = 60
        bar_height = 12
        bar_x = x + 80

        for i, (label, speed) in enumerate(
            [("L", robot.l_speed), ("R", robot.r_speed)]
        ):
            bar_y = wheel_y + i * 18

            label_text = self.small_font.render(label, True, self.TEXT_COLOR)
            screen.blit(label_text, (x + 65, bar_y))

            # background
            pygame.draw.rect(
                screen, (80, 80, 80), (bar_x, bar_y, bar_max_width, bar_height)
            )

            # filled portion based on speed
            fill_width = int(bar_max_width * speed)
            if fill_width > 0:
                intensity = int(100 + 155 * speed)
                fill_color = (intensity, intensity, 50)
                pygame.draw.rect(
                    screen, fill_color, (bar_x, bar_y, fill_width, bar_height)
                )

            # border
            pygame.draw.rect(
                screen, self.TEXT_COLOR, (bar_x, bar_y, bar_max_width, bar_height), 1
            )

            speed_text = self.small_font.render(f"{speed:.2f}", True, self.TEXT_COLOR)
            screen.blit(speed_text, (bar_x + bar_max_width + 5, bar_y))

        stats_y = y + 150
        line_height = 22

        stats = [
            f"Distance: {robot.distance_travelled:.1f} px",
            f"Resets: {robot.collision_count}",
            f"Time: {robot.time_since_reset:.1f}s",
            f"Best run: {robot.longest_run:.1f}s",
        ]

        for i, stat in enumerate(stats):
            text = self.small_font.render(stat, True, self.TEXT_COLOR)
            screen.blit(text, (x + 10, stats_y + i * line_height))
