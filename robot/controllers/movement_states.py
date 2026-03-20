from controllers.front_controller import State, FrontController
import time

from config import (
    FLIP_SPEED,
    FLIP_REVERSE_ADJUST,
    MIN_TURN_TIME,
    REALIGN_MIN_SPEED,
    REVERSE_STRAIGHT_SPEED,
    STRAIGHT_SPEED,
    TURN_INNER_SPEED,
    TURN_OUTER_SPEED,
    TURN_STRAIGHT_TIME,
    JUNCTION_DEBOUNCE_TIME,
    DEAD_REVERSE_TIME,
    FLIP_DETECTION_TIME,
    PARK_STRAIGHT_TIME,
    PARK_TIME,
    PARK_TURN_TIME,
)


class Park(State):
    """
    From node 7, park in parking bay in three stages:
        1. PARK_STRAIGHT_TIME which tries to align wheels with the junction.
        2. PARK_TURN_TIME which turns for the correct amount of time to line up with the junction.
        3. PARK_TIME which moves into the bay.
    """

    start_time = None

    def run(self, controller: "FrontController"):
        if self.start_time is None:
            self.start_time = time.ticks_ms()

        if controller.direction not in {1, 3}:
            raise Exception("Trying to park from wrong direction")

        # Direction to turn based on whether coming from the left or right
        sign = [1, -1][controller.direction != 1]

        # Move straight to align wheels with junction
        if time.ticks_diff(time.ticks_ms(), self.start_time) < PARK_STRAIGHT_TIME:
            controller.set_r_speed(0.6)
            controller.set_l_speed(0.6)
        # Turn into parking bay
        elif (
            time.ticks_diff(time.ticks_ms(), self.start_time)
            < PARK_TURN_TIME + PARK_STRAIGHT_TIME
        ):
            controller.set_r_speed(sign * 0.6)
            controller.set_l_speed(sign * -0.4)
        # Move into parking bay
        elif (
            time.ticks_diff(time.ticks_ms(), self.start_time)
            < PARK_TIME + PARK_TURN_TIME + PARK_STRAIGHT_TIME
        ):
            controller.set_l_speed(0.4)  # TODO why are these different??
            controller.set_r_speed(0.6)
        # Stop parking
        else:
            controller.stop()
            raise Exception("Finished")
        return self


class Turn(State):
    """
    What to do at a junction - turn left or right or progress straight
    """

    def __init__(self, direction, start_time=None):
        # left, right or straight
        self.direction = direction
        self.start_time = start_time

    def run(self, controller: "FrontController"):
        # Initialise start time
        if self.start_time is None:
            self.start_time = time.ticks_ms()

        sensor_data = controller.sensor_data()

        # If going straight and still at the junction go past it
        if (
            self.direction == "straight"
            and sensor_data.on_line()
            and sensor_data.at_junction()
        ):
            controller.set_l_speed(STRAIGHT_SPEED)
            controller.set_r_speed(STRAIGHT_SPEED)
            return self
        # If going straight and not on the line, realign
        elif self.direction == "straight" and not sensor_data.on_line():
            return [Realign(), self]
        # If going straight and past the junction
        elif self.direction == "straight" and not sensor_data.at_junction():
            return []

        # If MIN_TURN_TIME and TURN_STRAIGHT_TIME elapsed and now on line exit turn
        if (
            time.ticks_diff(time.ticks_ms(), self.start_time)
            > MIN_TURN_TIME + TURN_STRAIGHT_TIME
            and sensor_data.on_line()
        ):
            # Update direction
            if self.direction == "left":
                controller.direction = (controller.direction - 1) % 4
            elif self.direction == "right":
                controller.direction = (controller.direction + 1) % 4
            return []
        # If only TURN_STRAIGHT_TIME elapsed, start actual turn
        if time.ticks_diff(time.ticks_ms(), self.start_time) > TURN_STRAIGHT_TIME:
            # Turn right
            if self.direction == "right":
                controller.set_l_speed(TURN_OUTER_SPEED)
                controller.set_r_speed(TURN_INNER_SPEED)
            # Turn left
            elif self.direction == "left":
                controller.set_l_speed(TURN_INNER_SPEED)
                controller.set_r_speed(TURN_OUTER_SPEED)
            return self

        # If TURN_STRAIGHT_TIME not elapsed yet, go straight
        # This is to try get wheels to align with junction
        controller.set_l_speed(STRAIGHT_SPEED)
        controller.set_r_speed(STRAIGHT_SPEED)
        return self


class Straight(State):
    """
    State for moving in a straight line. Assumes the robot is past the previous
    junction, and will update position (node, junction) once reached the next.
    """

    # The junction ahead, that controller.position will be updated to
    # new_pos: int

    def __init__(self, new_pos):
        self.new_pos = new_pos

    def run(self, controller: "FrontController"):
        sensor_data = controller.sensor_data()

        # If at junction and past the junction debounce time
        if (sensor_data.at_junction() or sensor_data.at_rib(self.new_pos)) and (
            time.ticks_diff(time.ticks_ms(), controller.junction_timer)
            > JUNCTION_DEBOUNCE_TIME
        ):
            # Update position
            controller.position = self.new_pos
            # Update last seen junction time
            controller.junction_timer = time.ticks_ms()
            return []

        # If not on the line
        if not sensor_data.on_line():
            # Realign and restart state
            return [Realign(self.new_pos), Straight(self.new_pos)]

        # Go straight and restart state
        controller.set_l_speed(STRAIGHT_SPEED)
        controller.set_r_speed(STRAIGHT_SPEED)
        return Straight(self.new_pos)


class Realign(State):
    """
    State entered when not aligned - i.e. one of the centre sensors are not on the line
    """

    def __init__(self, going_to=None):
        self.going_to = going_to

    def run(self, controller: "FrontController"):
        sensor_data = controller.sensor_data()
        # Exit state if on the line (realigned)
        if sensor_data.on_line() or (
            self.going_to is not None and sensor_data.at_rib(self.going_to)
        ):
            return []

        # Set inner wheel speed to REALIGN_MIN_SPEED and increase
        # outer wheel speed to correct position.
        left_speed = REALIGN_MIN_SPEED
        right_speed = REALIGN_MIN_SPEED
        if controller.pid.correction > 0:
            left_speed += abs(controller.pid.correction)
        else:
            right_speed += abs(controller.pid.correction)

        controller.set_l_speed(left_speed)
        controller.set_r_speed(right_speed)
        return self


class DeadReverse(State):
    """
    Reverse along line for DEAD_REVERSE_TIME after picking up reel
    """

    def __init__(self, length, start_time=None):
        self.length = length
        self.start_time = start_time

    def run(self, controller: "FrontController"):
        # Init start time
        if self.start_time is None:
            self.start_time = time.ticks_ms()

        # If enough time has passed stop
        if time.ticks_diff(time.ticks_ms(), self.start_time) > self.length:
            return []

        # Reverse along line
        sensor_data = controller.sensor_data()
        # Default straight reverse speed
        left_speed = REVERSE_STRAIGHT_SPEED
        right_speed = REVERSE_STRAIGHT_SPEED
        # If not on line must readjust
        #         if not sensor_data.on_line():
        #             # if too far left, decrease magnitude of right speed
        #             # (i.e -1 and -0.1 for left and right) to get back on
        #             # line whilst reversing (and vice versa).
        #             if controller.pid.correction > 0:
        #                 right_speed += abs(controller.pid.correction)
        #             else:
        #                 left_speed += abs(controller.pid.correction)

        # Set speeds
        controller.set_l_speed(left_speed)
        controller.set_r_speed(right_speed)
        return self


class Flip(State):
    """
    After picking up a reel, rotate blindly for FLIP_DETECTION_TIME then
    continue rotating until back on the line (i.e. flipped 180deg on the line).
    """

    def __init__(self, start_time=None):
        self.start_time = start_time

    def run(self, controller: "FrontController"):
        # Initialise start time
        if self.start_time is None:
            self.start_time = time.ticks_ms()

        sensor_data = controller.sensor_data()

        # If FLIP_DETECTION_TIME elapsed and now on line exit flip
        if (
            time.ticks_diff(time.ticks_ms(), self.start_time) > FLIP_DETECTION_TIME
            and (sensor_data.on_line())
        ):
            # Update direction
            controller.direction = (controller.direction + 2) % 4

            # Update position for flips that skip nodes
            # TODO: test whether need to update at depos
            if controller.position == 62:
                controller.position = 57
            elif controller.position == 61:
                controller.position = 56
            # Stop robot (resets moving average speeds to make sudden stop)
            controller.stop()
            return []

        # Set speeds to do flip, anticlockwise
        # TODO tune speeds and turn time for clockwise turn
        if controller.position == 62 or controller.position == 4:
            controller.set_r_speed(FLIP_SPEED-FLIP_REVERSE_ADJUST)
            controller.set_l_speed(-FLIP_SPEED)
        else:
            controller.set_l_speed(FLIP_SPEED-FLIP_REVERSE_ADJUST)
            controller.set_r_speed(-FLIP_SPEED)

        return self
