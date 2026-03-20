import math
import pygame

from config import PANEL_WIDTH, FPS, SENSOR_CONFIGS, START_DIR, START_NODE, START_POS
from map import Map
from robot import Robot
from controllers.front_controller import FrontController
from stats import Stats
import utils


class Simulation:
    BG_COLOR = (30, 30, 30)
    TOOLBAR_COLOR = (50, 50, 50)
    BUTTON_COLOR = (80, 80, 80)
    BUTTON_HOVER = (100, 100, 100)
    BUTTON_ACTIVE = (60, 120, 60)
    TEXT_COLOR = (255, 255, 255)

    def __init__(self):
        pygame.init()

        self.map = Map()

        self.toolbar_height = 40
        self.screen_width = self.map.width + PANEL_WIDTH
        self.screen_height = self.map.height + self.toolbar_height

        self.screen = pygame.display.set_mode((self.screen_width, self.screen_height))
        pygame.display.set_caption("robot line following simulation")

        self.clock = pygame.time.Clock()
        self.font = pygame.font.Font(None, 24)

        global START_POS
        if START_POS is None:
            START_POS = self.map.get_node_position(START_NODE)

        self.robot = Robot(
            self.map,
            START_POS[0],
            START_POS[1],
            sensor_config="front",
            start_angle=(START_DIR - 1) * math.pi / 2,
        )
        self.controller = FrontController(self.robot, START_NODE, START_DIR)

        # self.robot_a = Robot(self.map, start_pos[0], start_pos[1])
        # self.robot_b = Robot(self.map, start_pos[0], start_pos[1])

        # self.robot_a.BODY_COLOR = (50, 150, 255)  # blue
        # self.robot_b.BODY_COLOR = (255, 150, 50)  # orange

        # self.controller_a = PIDController(self.robot_a)
        # self.controller_b = BangBangController(self.robot_b)

        self.stats = Stats()

        self.pygame_running = True
        self.simulation_paused = False

        self.buttons = self._create_buttons()

        self.config_options = list(SENSOR_CONFIGS.keys())
        # self.dropdown_open_a = False
        # self.dropdown_open_b = False
        self.dropdown_open = False

    def _create_buttons(self):
        buttons = []
        button_width = 80
        button_height = 30
        spacing = 10
        y = 5

        buttons.append(
            {
                "rect": pygame.Rect(spacing, y, button_width, button_height),
                "text": "Run",
                "action": "toggle_pause",
            }
        )
        buttons.append(
            {
                "rect": pygame.Rect(
                    spacing * 2 + button_width, y, button_width, button_height
                ),
                "text": "Reset All",
                "action": "reset_all",
            }
        )

        return buttons

    def handle_events(self):
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                print(utils.master_log)
                self.pygame_running = False
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_SPACE:
                    self.simulation_paused = not self.simulation_paused
                elif event.key == pygame.K_r:
                    self._reset_all()
                elif event.key == pygame.K_ESCAPE:
                    self.pygame_running = False
            elif event.type == pygame.MOUSEBUTTONDOWN:
                self._handle_click(event.pos)

    def _handle_click(self, pos) -> None:
        for button in self.buttons:
            if button["rect"].collidepoint(pos):
                if button["action"] == "toggle_pause":
                    self.simulation_paused = not self.simulation_paused
                elif button["action"] == "reset_all":
                    self._reset_all()
                return

        panel_x = self.map.width

        config_rect = pygame.Rect(panel_x + 10, self.toolbar_height + 35, 200, 20)
        if config_rect.collidepoint(pos):
            self.dropdown_open = not self.dropdown_open
            return

        # Robot A config area (click on "Sensors: xxx" text)
        # config_rect_a = pygame.Rect(panel_x + 10, self.toolbar_height + 35, 200, 20)
        # if config_rect_a.collidepoint(pos):
        #     self.dropdown_open_a = not self.dropdown_open_a
        #     self.dropdown_open_b = False
        #     return

        # Robot B config area
        # panel_b_y = self.toolbar_height + self.map.height // 2
        # config_rect_b = pygame.Rect(panel_x + 10, panel_b_y + 35, 200, 20)
        # if config_rect_b.collidepoint(pos):
        #     self.dropdown_open_b = not self.dropdown_open_b
        #     self.dropdown_open_a = False
        #     return

        if self.dropdown_open:
            for i, config_name in enumerate(self.config_options):
                option_rect = pygame.Rect(
                    panel_x + 10, self.toolbar_height + 55 + i * 20, 200, 20
                )
                if option_rect.collidepoint(pos):
                    self.robot.set_sensor_config(config_name)
                    self.dropdown_open = False
                    return

        # Handle dropdown selection
        # if self.dropdown_open_a:
        #     for i, config_name in enumerate(self.config_options):
        #         option_rect = pygame.Rect(
        #             panel_x + 10, self.toolbar_height + 55 + i * 20, 200, 20
        #         )
        #         if option_rect.collidepoint(pos):
        #             self.robot_a.set_sensor_config(config_name)
        #             self.dropdown_open_a = False
        #             return

        # if self.dropdown_open_b:
        #     for i, config_name in enumerate(self.config_options):
        #         option_rect = pygame.Rect(
        #             panel_x + 10, panel_b_y + 55 + i * 20, 200, 20
        #         )
        #         if option_rect.collidepoint(pos):
        #             self.robot_b.set_sensor_config(config_name)
        #             self.dropdown_open_b = False
        #             return

        # Close dropdowns if clicking elsewhere
        # self.dropdown_open_a = False
        # self.dropdown_open_b = False
        self.dropdown_open = False

    def _reset_all(self):
        start_pos = self.map.get_node_position(START_NODE)
        if start_pos:
            self.robot.start_x = start_pos[0]
            self.robot.start_y = start_pos[1]
            # self.robot_a.start_x = start_pos[0]
            # self.robot_a.start_y = start_pos[1]
            # self.robot_b.start_x = start_pos[0]
            # self.robot_b.start_y = start_pos[1]

        # self.robot_a.distance_travelled = 0
        # self.robot_a.collision_count = 0
        # self.robot_a.longest_run = 0
        # self.robot_b.distance_travelled = 0
        # self.robot_b.collision_count = 0
        # self.robot_b.longest_run = 0

        # self.robot_a.reset()
        # self.robot_b.reset()

        # self.controller_a.reset()
        # self.controller_b.reset()

        self.robot.distance_travelled = 0
        self.robot.collision_count = 0
        self.robot.longest_run = 0
        self.robot.reset()
        self.controller.reset()

    def update(self, dt: float):
        if not self.simulation_paused:
            try:
                self.controller.step()
                self.robot.update(dt)
            except Exception as e:
                print(utils.master_log)
                raise e
            # self.controller_a.step()
            # self.controller_b.step()
            # self.robot_a.update(dt)
            # self.robot_b.update(dt)

    def render(self):
        self.screen.fill(self.BG_COLOR)

        # toolbar
        pygame.draw.rect(
            self.screen,
            self.TOOLBAR_COLOR,
            (0, 0, self.screen_width, self.toolbar_height),
        )

        for button in self.buttons:
            color = (
                self.BUTTON_ACTIVE
                if (button["action"] == "toggle_pause" and not self.simulation_paused)
                else self.BUTTON_COLOR
            )
            pygame.draw.rect(self.screen, color, button["rect"])
            pygame.draw.rect(self.screen, self.TEXT_COLOR, button["rect"], 1)

            text = button["text"]
            if button["action"] == "toggle_pause":
                text = "Pause" if not self.simulation_paused else "Run"

            text_surf = self.font.render(text, True, self.TEXT_COLOR)
            text_rect = text_surf.get_rect(center=button["rect"].center)
            self.screen.blit(text_surf, text_rect)

        # map
        self.map.render(self.screen, (0, self.toolbar_height))

        # robots
        # self.robot_a.render(self.screen, (0, self.toolbar_height))
        # self.robot_b.render(self.screen, (0, self.toolbar_height))
        self.robot.render(self.screen, (0, self.toolbar_height))

        # stats panel
        panel_x = self.map.width
        panel_height = (self.screen_height - self.toolbar_height) // 2

        self.stats.render_panel(
            self.screen,
            self.robot,
            "",
            panel_x,
            self.toolbar_height,
            PANEL_WIDTH,
            panel_height,
        )
        # self.stats.render_panel(
        #     self.screen,
        #     self.robot_a,
        #     "",
        #     panel_x,
        #     self.toolbar_height,
        #     PANEL_WIDTH,
        #     panel_height,
        # )
        # self.stats.render_panel(
        #     self.screen,
        #     self.robot_b,
        #     "",
        #     panel_x,
        #     self.toolbar_height + panel_height,
        #     PANEL_WIDTH,
        #     panel_height,
        # )

        # dropdowns
        if self.dropdown_open:
            self._render_dropdown(panel_x + 10, self.toolbar_height + 55)
        # if self.dropdown_open_a:
        #     self._render_dropdown(panel_x + 10, self.toolbar_height + 55)
        # if self.dropdown_open_b:
        #     panel_b_y = self.toolbar_height + panel_height
        #     self._render_dropdown(panel_x + 10, panel_b_y + 55)

        pygame.display.flip()

    def _render_dropdown(self, x: int, y: int):
        for i, config_name in enumerate(self.config_options):
            rect = pygame.Rect(x, y + i * 20, 200, 20)
            pygame.draw.rect(self.screen, self.BUTTON_COLOR, rect)
            pygame.draw.rect(self.screen, self.TEXT_COLOR, rect, 1)
            text = self.font.render(config_name, True, self.TEXT_COLOR)
            self.screen.blit(text, (x + 5, y + i * 20 + 2))

    def run(self):
        while self.pygame_running:
            dt = self.clock.tick(FPS) / 1000.0

            self.handle_events()
            self.update(dt)
            self.render()

        pygame.quit()


def main():
    sim = Simulation()
    sim.run()


if __name__ == "__main__":
    main()
