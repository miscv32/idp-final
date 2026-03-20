import math
import random
import pygame
import numpy as np
from config import (
    ROBOT_RADIUS,
    WHEELBASE,
    V_MAX,
    COLLISION_SAMPLES,
    SENSOR_CONFIGS,
    DEFAULT_SENSOR_CONFIG,
    L_BIAS,
    R_BIAS,
    NOISE_AMPLITUDE,
    R,
    THETA
)
from map import Map
import utils


class Robot:
    BODY_COLOR = (50, 150, 255)
    DIRECTION_COLOR = (255, 255, 0)
    SENSOR_ON_COLOR = (0, 255, 0)
    SENSOR_OFF_COLOR = (255, 0, 0)

    def __init__(
        self,
        map_obj: Map,
        start_x: float,
        start_y: float,
        start_angle: float = math.pi / 2,
        sensor_config: str = DEFAULT_SENSOR_CONFIG,
    ):
        self.map = map_obj

        self.start_x = start_x
        self.start_y = start_y
        self.start_angle = start_angle

        self.x = start_x
        self.y = start_y
        self.angle = start_angle  # radians, 0 = right, pi/2 = down

        self.l_speed = 0.0
        self.r_speed = 0.0

        self.sensor_config_name = sensor_config
        self.sensor_offsets = list(
            SENSOR_CONFIGS.get(sensor_config, SENSOR_CONFIGS[DEFAULT_SENSOR_CONFIG])
        )

        self.distance_travelled = 0.0
        self.collision_count = 0
        self.time_since_reset = 0.0
        self.longest_run = 0.0

        self.box_holding = None

        print(self.map.box_coords)
    
    def set_l_speed(self, speed: float) -> None:
        """Set the speed of the left wheel, clamped to the range [-1, 1]"""
        speed += utils.noise()
        speed += L_BIAS
        if speed == 0:
            self.l_speed = 0
        else:
            sign = speed / abs(speed)
            magnitude = min(1.0, abs(speed))
            self.l_speed = magnitude * sign

    def set_r_speed(self, speed: float) -> None:
        """Set the speed of the right wheel, clamped to the range [-1, 1]"""
        speed += utils.noise()
        speed += R_BIAS
        if speed == 0:
            self.r_speed = 0
        else:
            sign = speed / abs(speed)
            magnitude = min(1.0, abs(speed))
            self.r_speed = magnitude * sign

    def read_sensor_data(self, n: int) -> bool:
        """Read sensor n. Returns True for white (track), False for black (not track)."""
        if n < 0 or n >= len(self.sensor_offsets):
            return False

        dx, dy = self.sensor_offsets[n]

        # Rotate offset by robot's heading
        # Local frame: +x = right, -y = forward
        cos_a = math.cos(self.angle)
        sin_a = math.sin(self.angle)
        world_dx = -dx * sin_a - dy * cos_a
        world_dy = dx * cos_a - dy * sin_a

        # Sample map at world position
        world_x = self.x + world_dx
        world_y = self.y + world_dy

        return self.map.is_track(world_x, world_y)

    def detected_box(self):
        # TODO replace this in physical robot
        # if the current robot position has a box within the FoV of the sensor, return True
        for box_coord in self.map.box_coords:
            if self._in_tof_fov(box_coord):
                # print("detected box - robot position:", self.x, self.y, "robot heading:", self.angle, "box coord: ", box_coord)
                return True
        return False
        

    def _in_tof_fov(self, r_box):
        # SIMULATOR ONLY!
        # Returns True if (x, y) is within the field-of-view of the time-of-flight sensor of the robot
        # Currently this is the sector within +-12.5 degrees of E in the robot's local frame
        r_bx, r_by = r_box
        r_0x, r_0y = tof_sensor_position = (self.x + ROBOT_RADIUS*math.cos(self.angle), self.y + ROBOT_RADIUS*math.sin(self.angle))
        within_distance = math.dist(r_box, tof_sensor_position) < R 
        within_angle = ((-3*math.pi/2) - THETA) < math.atan2(r_by-r_0y, r_bx-r_0x) - self.angle < ((-3*math.pi/2) +THETA)
        return within_distance and within_angle
    
    def grab(self):
        # TODO reimplement for physical. This method will assume you are in the correct orientation to grab a box.
        # Get the robot's current position
        # Get the robot's nearest node
        c = (self.x, self.y)
        closest_node = np.argmin([math.dist(c, self.map.get_node_position(x)) for x in range(76)])
        # If the node has a box in it, update box coords to None and deposited state to 1. throw error if try to pick up more than 1
        if closest_node in self.map.nodes_containing_boxes:
            if self.box_holding is not None:
                raise Exception("Tried to grab a box while holding another :P")
            self.box_holding = self.map.nodes_containing_boxes.index(closest_node)
            self.map.nodes_containing_boxes[self.box_holding] = None # TODO refactor so we just use nodes_containing_boxes everywhere instead of box coords
            self.map.box_coords[self.box_holding] = None
            self.map.deposited_box[self.box_holding] = 1
        else:
            raise Exception("Tried to grab a box at a node where there is no box!")

    
    def drop(self):
        # TODO reimplement for physical.
        # Get the robot's current position
        # Get the robot's nearest node
        c = (self.x, self.y)
        closest_node = np.argmin([math.dist(c, self.map.get_node_position(x)) for x in range(76)])
        # update box coords to those of the node and deposited state to 2 iff in the correct depot
        if self.box_holding is None:
            raise Exception("Tried to drop a box when not holding a box :P")
        
        self.map.nodes_containing_boxes[self.box_holding] = closest_node # TODO refactor so we just use nodes_containing_boxes everywhere instead of box coords
        self.map.box_coords[self.box_holding] = self.map.get_node_position(closest_node)
        
        if closest_node != self.map.depot_nodes[self.box_holding]:
            self.map.deposited_box[self.box_holding] = 1
            self.box_holding = None
            raise Exception("Tried to drop a box somewhere other than the correct depot")
        
        self.map.deposited_box[self.box_holding] = 2
        self.box_holding = None

    def _check_collision(self) -> bool:
        """Returns true if the robot has collided with the outer edges of the map, False otherwise"""
        if self.detected_box(): # TODO remove me!
            print("Detected Box!!")
        for i in range(COLLISION_SAMPLES):
            angle = 2 * math.pi * i / COLLISION_SAMPLES
            px = self.x + ROBOT_RADIUS * math.cos(angle)
            py = self.y + ROBOT_RADIUS * math.sin(angle)
            if not (px > 0 and px < self.map.width and py > 0 and py < self.map.height):
                return True
        return False

    def reset(self) -> None:
        """Reset robot physics variables and run summary statistics"""
        if self.time_since_reset > self.longest_run:
            self.longest_run = self.time_since_reset

        self.x = self.start_x
        self.y = self.start_y
        self.angle = self.start_angle
        self.l_speed = 0.0
        self.r_speed = 0.0
        self.time_since_reset = 0.0
        self.collision_count += 1

    def update(self, dt: float) -> None:
        """Update robot physics variables. This is called at every physics tick of the simulation."""
        # Differential drive kinematics equations
        v = (self.r_speed + self.l_speed) / 2 * V_MAX
        omega = -(self.r_speed - self.l_speed) / WHEELBASE * V_MAX

        old_x, old_y = self.x, self.y

        self.x += v * math.cos(self.angle) * dt
        self.y += v * math.sin(self.angle) * dt
        self.angle += omega * dt

        self.angle = self.angle % (2 * math.pi)

        if self._check_collision():
            self.reset()
            return

        dx = self.x - old_x
        dy = self.y - old_y
        self.distance_travelled += math.sqrt(dx * dx + dy * dy)
        self.time_since_reset += dt

    def get_sensor_world_positions(self) -> list[tuple[float, float]]:
        """Returns the world (absolute) coordinates of the sensors. This is dependent on the world coordinates of the robot, the orientation of the robot and the sensor offsets."""
        positions = []
        cos_a = math.cos(self.angle)
        sin_a = math.sin(self.angle)

        for dx, dy in self.sensor_offsets:
            # Local frame: +x = right, -y = forward
            world_dx = -dx * sin_a - dy * cos_a
            world_dy = dx * cos_a - dy * sin_a
            positions.append((self.x + world_dx, self.y + world_dy))

        return positions

    def render(self, screen: pygame.Surface, offset: tuple[int, int] = (0, 0)):
        """Render the robot to the screen."""
        ox, oy = offset

        # robot body
        pygame.draw.circle(
            screen, self.BODY_COLOR, (int(self.x + ox), int(self.y + oy)), ROBOT_RADIUS
        )

        # direction indicator
        dir_x = self.x + ROBOT_RADIUS * 0.8 * math.cos(self.angle)
        dir_y = self.y + ROBOT_RADIUS * 0.8 * math.sin(self.angle)
        pygame.draw.line(
            screen,
            self.DIRECTION_COLOR,
            (int(self.x + ox), int(self.y + oy)),
            (int(dir_x + ox), int(dir_y + oy)),
            3,
        )

        # sensors
        sensor_positions = self.get_sensor_world_positions()
        for i, (sx, sy) in enumerate(sensor_positions):
            is_on = self.read_sensor_data(i)
            color = self.SENSOR_ON_COLOR if is_on else self.SENSOR_OFF_COLOR
            pygame.draw.circle(screen, color, (int(sx + ox), int(sy + oy)), 4)
        
        # ToF FoV
        tof_sensor_position = (self.x + ROBOT_RADIUS*math.cos(self.angle), self.y + ROBOT_RADIUS*math.sin(self.angle))
        
        pygame.draw.arc(screen, (255,255,255), pygame.Rect(tof_sensor_position[0]-R,tof_sensor_position[1]-R/2,2*R,2*R), -self.angle-math.pi/2-THETA, -self.angle-math.pi/2+THETA)
