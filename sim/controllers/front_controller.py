import time
from typing import Dict, List, Literal, Self, Tuple

from dataclasses import dataclass
from abc import ABC, abstractmethod

from controller import BaseController
from robot import Robot
from map import layout
import utils

# Time (in seconds) to debounce detecting nodes.
# Prevents repeatedly detecting a single junction as more than one.
JUNCTION_DEBOUNCE_TIME = 1

# Time (in seconds) to reverse after picking up a reel
DEAD_REVERSE_TIME = 0

# Time (in seconds) to ignore sensor inputs whilst turning 180deg
# after picking up a reel
FLIP_DETECTION_TIME = 0.1

# Number of samples to use in moving average of each wheel speed.
SPEED_MOVING_AVERAGE_SAMPLES = 10

# Nodes representing ribs
RIBS = {
    14,
    15,
    18,
    19,
    22,
    23,
    26,
    27,
    30,
    31,
    34,
    35,
    38,
    39,
    42,
    43,
    46,
    47,
    50,
    51,
    54,
    55,
    58,
    59,
}


@dataclass
class SensorData:
    leftest: bool
    left: bool
    right: bool
    rightest: bool

    def on_line(self) -> bool:
        """
        Determines whether robot is on the line
        """
        return self.left and self.right

    def at_junction(self) -> bool:
        """
        Determines whether robot is at a junction
        """
        return self.on_line() and (self.leftest or self.rightest)

    def at_rib(self, going_to: int) -> bool:
        """
        Determines whether you're at a rib yet (i.e. you are heading
        towards one, and all the sensors are off).
        """
        return going_to in RIBS and not any(
            [self.leftest, self.left, self.right, self.rightest]
        )


def shortest_path(source: int, sink: int) -> List[int]:
    """
    Uses BFS to determine shortest path from source to sink.
    Returns a list of every node on the path excluding the source
    but including the sink.
    """

    # Queue for canonical BFS. Stores the next nodes to be visited
    # as tuples of (node, neighbour that was visited before it)
    queue = [(source, -1)]
    # Dictionary from visited node to its neighbour which was visited before it
    store = {}

    while True:
        # Get next node to visit
        node, prev = queue.pop(0)
        # If at goal
        if node == sink:
            # List to collect nodes to be returned
            collect = []
            # Until source node is reached
            while prev != -1:
                # Add current node
                collect.insert(0, node)
                # Set current node to previous node
                node = prev
                # Set previous node to the current node's previous
                prev = store[node]
            return collect
        # If new node discovered, add to store
        if node not in store:
            store[node] = prev
        # Get adjacent nodes to the newly discovered nodes
        neighbours = [i for (i, _) in layout[node]]
        # Add undiscovered adjacent nodes to queue
        queue.extend([(i, node) for i in neighbours if i not in store])


# Abstract State Class
class State(ABC):
    @abstractmethod
    def run(self, controller: "FrontController") -> List[Self] | Self:
        """
        Run the function of the state
        """
        pass


@dataclass
class FollowPath(State):
    """
    Initial Class, mainly for testing
    """

    goal_node: int = 27

    def run(self, controller: "FrontController") -> List[State]:
        start = [7, 8, 9, 20, 28, 36, 44, 52, 51]
        end = [
            52,
            60,
            64,
            67,
            66,
            65,
            63,
            53,
            45,
            37,
            29,
            21,
            13,
            5,
            6,
            7,
            2,
        ]
        # path = shortest_path(controller.position, self.goal_node)
        # utils.log(path)
        # Move to each of the nodes in path
        return (
            [MoveToAdjacentNode(node) for node in start]
            + [DeadReverse(), Flip()]
            + [MoveToAdjacentNode(node) for node in end]
        )  # type: ignore


@dataclass
class StartingBay(State):
    """
    Code to exit the starting bay
    """

    def run(self, controller: "FrontController") -> State:
        sensor_data = controller.sensor_data()
        if sensor_data.on_line():
            return FollowPath()
        controller.set_l_speed(0.5)
        controller.set_r_speed(0.5)
        return self


@dataclass
class Park(State):
    at_node_2: bool = True

    def run(self, controller: "FrontController"):
        sensor_data = controller.sensor_data()
        if not self.at_node_2 and sensor_data.on_line():
            controller.stop()
            raise Exception("Finished")
        controller.set_l_speed(0.8)
        controller.set_r_speed(0.8)

        if not sensor_data.on_line():
            utils.log("started park")
            self.at_node_2 = False
        return self


@dataclass
class MoveToAdjacentNode(State):
    """
    Takes an adjacent_node to the robot's current position and goes there
    """

    adjacent_node: int

    def run(self, controller: "FrontController") -> List[State]:
        # Get the cardinal direction of the next node relative to the robot.
        direction_of_next_node: Literal[0, 1, 2, 3] = next(
            (
                direction
                for (node, direction) in layout[controller.position]
                if node == self.adjacent_node
            )
        )

        # Set direction to turn (left, right or straight)
        if controller.direction == direction_of_next_node:
            direction_to_turn = "straight"
        elif controller.direction + 1 == direction_of_next_node or (
            controller.direction == 3 and direction_of_next_node == 0
        ):
            direction_to_turn = "right"
        else:
            direction_to_turn = "left"

        # Number of turns to make (i.e. 1 or 2)
        # Straight has number of turns 1, since the turning state leaves
        # the junction, which is necessary for the straight state
        if (
            direction_to_turn == "straight"
            or (controller.direction - direction_of_next_node) % 2 == 1
        ):
            num_of_turns = 1
        else:
            num_of_turns = 2

        utils.log(controller.position, self.adjacent_node, direction_of_next_node)

        # The number of turns necessary, then go straight to the next junction.
        return [
            *[Turn(direction_to_turn) for _ in range(num_of_turns)],
            Straight(self.adjacent_node),
        ]


MIN_TURN_TIME = 0.4
TURN_STRAIGHT_TIME = 0.25


class Turn(State):
    def __init__(self, direction, start_time=None):
        self.direction = direction
        self.start_time = start_time

    def run(self, controller: "FrontController"):
        # Initialise start time
        if self.start_time is None:
            self.start_time = time.time()

        sensor_data = controller.sensor_data()
        if (
            self.direction == "straight"
            and sensor_data.on_line()
            and sensor_data.at_junction()
        ):
            controller.set_l_speed(0.6)
            controller.set_r_speed(0.6)
            return self
        elif self.direction == "straight" and not sensor_data.on_line():
            return [Realign(), self]
        elif self.direction == "straight" and not sensor_data.at_junction():
            return []

        # If FLIP_DETECTION_TIME elapsed and now on line exit flip
        if (
            time.time() - self.start_time > MIN_TURN_TIME + TURN_STRAIGHT_TIME
            and sensor_data.on_line()
        ):
            # Update direction
            if self.direction == "left":
                controller.direction = (controller.direction - 1) % 4
            elif self.direction == "right":
                controller.direction = (controller.direction + 1) % 4
            return []
        if time.time() - self.start_time > TURN_STRAIGHT_TIME:
            #             # Turn right
            if self.direction == "right":
                controller.set_l_speed(1)
                controller.set_r_speed(0)
            # Turn left
            elif self.direction == "left":
                controller.set_l_speed(0)
                controller.set_r_speed(1)
            return self

        controller.set_l_speed(0.7)
        controller.set_r_speed(0.7)
        return self


@dataclass
class Turn2(State):
    """
    State for turning 90 deg left or right. Also puts the robot in a state where it is
    past a junction (that is why straight is an option.)
    """

    # The direction to turn
    direction: Literal["right", "left", "straight"]
    # The states the outermost sensor must go through to have offically finished a turn.
    outer_sensor_turn_states: List[bool] | None = None
    # The states the innermost sensor must go through to have officially finished a turn.
    inner_sensor_turn_states: List[bool] | None = None

    def _init_sensor_turn_states(
        self, controller: "FrontController"
    ) -> Tuple[List[bool], List[bool]]:
        """
        Initialises sensor_turn_states at the start of a turn at a junction.
        This computes what the outermost sensor would see. i.e. if turning right, what paths would the
        leftest sensor have to cross to have finished the turn and vice versa.
        If travelling straight, it sets sensor_turn_states to [].

        This returns the list to set sensor_turn_states to, mainly for flow typing purposes.
        """
        # For the current position, each of the adjacent nodes in the 4 directions.
        surrounding_nodes: Dict[Literal[0, 1, 2, 3], int] = {
            direction: node for node, direction in layout[controller.position]
        }
        # If going straight, return [] otherwise compute
        if self.direction != "straight":
            # Direction of path ahead relative to robot
            ahead_direction = controller.direction
            # Direction of left or right path the outer sensor would cross
            if self.direction == "left":
                outer_direction = (controller.direction + 1) % 4
            else:
                outer_direction = (controller.direction - 1) % 4

            # Get the paths if they exist, or None otherwise
            ahead_path = surrounding_nodes.get(ahead_direction)
            outer_path = surrounding_nodes.get(outer_direction)

            sensor_data = controller.sensor_data()
            outer_sensor_turn_states = []

            # If there is a path ahead, the outer sensor would cross
            # from 0 to 1 (on the path) to 0.
            if ahead_path is not None:
                outer_sensor_turn_states.extend([False, True, False])

            # If there is a path on the outside (i.e. left if turning
            # right and right if turning left).
            if outer_path is not None:
                # Get the appropriate outer sensor reading
                outer_sensor = (
                    sensor_data.leftest
                    if self.direction == "right"
                    else sensor_data.rightest
                )
                # if outer sensor is on the line and there was a path ahead
                # sensor_turn_states = [True, False, True, False]
                if outer_sensor and ahead_path is not None:
                    outer_sensor_turn_states.insert(0, True)
                # if outer sensor is on the line and there was no path ahead
                # sensor_turn_states = [True, False]
                elif outer_sensor and ahead_path is None:
                    outer_sensor_turn_states.insert(0, True)
                    outer_sensor_turn_states.insert(1, False)
                # if outer sensor is before the line and there was a path ahead
                # sensor_turn_states = [False, True, False, True, False]
                elif not outer_sensor and ahead_path is not None:
                    outer_sensor_turn_states.insert(0, False)
                    outer_sensor_turn_states.insert(1, True)
                # if outer sensor is before the line and there was no path ahead
                # sensor_turn_states = [False, True, False]
                elif not outer_sensor and ahead_path is None:
                    outer_sensor_turn_states.insert(0, False)
                    outer_sensor_turn_states.insert(1, True)
                    outer_sensor_turn_states.insert(2, False)
            # The innermost sensor for the turn
            inner_sensor = (
                sensor_data.rightest
                if self.direction == "right"
                else sensor_data.leftest
            )
            # If the sensor is currently not on the line, it should stay off the line
            if not inner_sensor:
                inner_sensor_turn_states = [False]
            # If the sensor is currently on the line, it should stay on the line then go off
            else:
                inner_sensor_turn_states = [True, False]

            return (outer_sensor_turn_states, inner_sensor_turn_states)
        else:
            return ([], [])

    def run(self, controller: "FrontController") -> List[State] | State:
        # Initialise sensor_turn_states
        if (
            self.outer_sensor_turn_states is None
            or self.inner_sensor_turn_states is None
        ):
            self.outer_sensor_turn_states, self.inner_sensor_turn_states = (
                self._init_sensor_turn_states(controller)
            )

        sensor_data = controller.sensor_data()

        # If sensor_turn_states is empty, must have seen all the expected values, so turn has happened.
        if self.outer_sensor_turn_states == [] and self.inner_sensor_turn_states == []:
            # if on the line and not at a junction, must have finished.
            if sensor_data.on_line() and not sensor_data.at_junction():
                # Update controller direction state
                if self.direction == "left":
                    controller.direction = (controller.direction - 1) % 4
                elif self.direction == "right":
                    controller.direction = (controller.direction + 1) % 4
                return []
            # if on the line, but still at the junction, move straight to get past
            elif sensor_data.on_line() and sensor_data.at_junction():
                controller.set_l_speed(0.6)
                controller.set_r_speed(0.6)
                return Turn(
                    self.direction,
                    self.outer_sensor_turn_states,
                    self.inner_sensor_turn_states,
                )
            else:
                # if not on the line, realign then restart state
                return [Realign(), self]

        outer_sensor = (
            sensor_data.leftest if self.direction == "right" else sensor_data.rightest
        )
        inner_sensor = (
            sensor_data.rightest if self.direction == "right" else sensor_data.leftest
        )

        # outer_sensor_turn_states is not empty, check if current state is same
        # as first in list. This means it has reached that position so remove from the turn states.
        if (
            self.outer_sensor_turn_states != []
            and outer_sensor == self.outer_sensor_turn_states[0]
        ):
            self.outer_sensor_turn_states.pop(0)
        # inner_sensor_turn_states is not empty, check if current state is same
        # as first in list. This means it has reached that position so remove from the turn states.
        if (
            self.inner_sensor_turn_states != []
            and inner_sensor == self.inner_sensor_turn_states[0]
        ):
            self.inner_sensor_turn_states.pop(0)

        # Turn right
        if self.direction == "right":
            controller.set_l_speed(0.7)
            controller.set_r_speed(0.1)
        # Turn left
        elif self.direction == "left":
            controller.set_l_speed(0.1)
            controller.set_r_speed(0.7)

        # Restart state with same data for next step
        return self


@dataclass
class Straight(State):
    """
    State for moving in a straight line. Assumes the robot is past the previous
    junction, and will update position (node, junction) once reached the next.
    """

    # The junction ahead, that controller.position will be updated to
    new_pos: int

    def run(self, controller: "FrontController") -> List[State] | State:
        sensor_data = controller.sensor_data()

        # If at junction and past the junction debounce time
        if (sensor_data.at_junction() or sensor_data.at_rib(self.new_pos)) and (
            time.time() - controller.junction_timer > JUNCTION_DEBOUNCE_TIME
        ):
            # Update position
            controller.position = self.new_pos
            # Update last seen junction time
            controller.junction_timer = time.time()
            return []

        # If not on the line
        if not sensor_data.on_line():
            # Realign and restart state
            return [Realign(self.new_pos), self]

        # Go straight and restart state
        controller.set_l_speed(0.8)
        controller.set_r_speed(0.8)
        return self


@dataclass
class Realign(State):
    """
    State entered when not aligned - i.e. one of the centre sensors are not on the line
    """

    going_to: int | None = None

    def run(self, controller: "FrontController") -> State | List[State]:
        sensor_data = controller.sensor_data()

        # Exit state if on the line (realigned)
        if sensor_data.on_line() or (
            self.going_to is not None and sensor_data.at_rib(self.going_to)
        ):
            return []

        # Default speed
        left_speed = 0.1
        right_speed = 0.1

        # If too far left, increase left speed otherwise increase right
        if controller.pid.correction > 0:
            left_speed += abs(controller.pid.correction)
        else:
            right_speed += abs(controller.pid.correction)

        controller.set_l_speed(left_speed)
        controller.set_r_speed(right_speed)

        return self


@dataclass
class DeadReverse(State):
    """
    Reverse along line for DEAD_REVERSE_TIME after picking up reel
    """

    # Time started reversing
    start_time = None

    def run(self, controller: "FrontController") -> State | List[State]:
        # Init start time
        if self.start_time is None:
            self.start_time = time.time()

        # If enough time has passed stop
        if time.time() - self.start_time > DEAD_REVERSE_TIME:
            return []

        # Reverse along line
        sensor_data = controller.sensor_data()
        # Default straight reverse speed
        left_speed = -1
        right_speed = -1
        # If not on line must readjust
        if not sensor_data.on_line():
            # if too far left, decrease magnitude of right speed
            # (i.e -1 and -0.1 for left and right) to get back on
            # line whilst reversing (and vice versa).
            if controller.pid.correction > 0:
                right_speed += abs(controller.pid.correction)
            else:
                left_speed += abs(controller.pid.correction)

        # Set speeds
        controller.set_l_speed(left_speed)
        controller.set_r_speed(right_speed)
        return self


@dataclass
class Flip(State):
    """
    After picking up a reel, rotate blindly for FLIP_DETECTION_TIME then
    continue rotating until back on the line (i.e. flipped 180deg on the line).
    """

    start_time = None

    def run(self, controller: "FrontController") -> State | List[State]:
        # Initialise start time
        if self.start_time is None:
            self.start_time = time.time()

        sensor_data = controller.sensor_data()

        # If FLIP_DETECTION_TIME elapsed and now on line exit flip
        if (
            time.time() - self.start_time > FLIP_DETECTION_TIME
            and sensor_data.on_line()
        ):
            # Update direction
            controller.direction = (controller.direction + 2) % 4
            # Stop robot (resets moving average speeds to make sudden stop)
            controller.stop()
            return []

        # Set speeds to do flip
        controller.set_l_speed(0.6)
        controller.set_r_speed(-0.6)

        return self


class PID:
    """
    Generic PID Controller
    """

    prev = 0
    total = 0
    # The value to get
    correction: float = 0

    def __init__(self, sp: float, p: float = 0, i: float = 0, d: float = 0):
        self.sp = sp
        self.p = p
        self.i = i
        self.d = d

    def update(self, pv: float):
        """
        Update error
        """
        error = self.sp - pv
        self.total += error
        self.correction = (
            (self.p * error) + (self.i * self.total) + (self.d * (error - self.prev))
        )
        self.prev = error

    def reset(
        self,
        sp: float | None = None,
        p: float | None = None,
        i: float | None = None,
        d: float | None = None,
    ):
        self.prev = 0
        self.total = 0
        if sp is not None:
            self.sp = sp
        if p is not None:
            self.p = p
        if i is not None:
            self.i = i
        if d is not None:
            self.d = d


class FrontController(BaseController):
    """
    Controller for robot with sensor config in line at the front.
    """

    pid = PID(0, p=0.2, i=0, d=0.1)

    # Current node the robot is at
    position: int
    # Current direction robot is facing
    direction: Literal[0, 1, 2, 3]
    # States stack, storing the next states to run
    states: List[State] = [StartingBay()]
    # Timer for junction debouncing
    junction_timer: float = -1

    # Past SPEED_MOVING_AVERAGE_SAMPLES number of speeds
    l_speeds = [0.0] * SPEED_MOVING_AVERAGE_SAMPLES
    r_speeds = [0.0] * SPEED_MOVING_AVERAGE_SAMPLES

    # Initiate position
    def __init__(self, robot: Robot, position: int, direction: Literal[0, 1, 2, 3]):
        super().__init__(robot)
        self.position = position
        self.direction = direction

    def set_l_speed(self, speed: float):
        """
        Update l_speed moving average and set robot l_speed
        """
        self.l_speeds.append(speed)
        self.l_speeds.pop(0)
        self.robot.set_l_speed(sum(self.l_speeds) / len(self.l_speeds))

    def set_r_speed(self, speed: float):
        """
        Update r_speed moving average and set robot r_speed
        """
        self.r_speeds.append(speed)
        self.r_speeds.pop(0)
        self.robot.set_r_speed(sum(self.r_speeds) / len(self.r_speeds))

    def stop(self):
        """
        Stop robot suddenly, by reseting moving average to 0
        """
        self.l_speeds = [0.0] * SPEED_MOVING_AVERAGE_SAMPLES
        self.r_speeds = [0.0] * SPEED_MOVING_AVERAGE_SAMPLES
        self.set_l_speed(0.0)
        self.set_r_speed(0.0)

    # Execute a single step (i.e. run a state)
    def step(self) -> None:
        # Pop from the state stack and execute it
        next_states = self.states.pop().run(self)
        # Add returned states to the stack
        if isinstance(next_states, list):
            # Reverse next_states so first item in next_state is
            # first that would be popped.
            self.states.extend(reversed(next_states))
        else:
            # If not a list, it is just a State, so append it
            self.states.append(next_states)

    # Reset stuff
    def reset(self) -> None:
        self.position = 2
        self.direction = 2
        self.states = [StartingBay()]
        self.junction_timer = -1
        self.stop()
        self.pid.reset()

    # Create SensorData object
    def sensor_data(self) -> SensorData:
        """
        Get sensor_data and update PID
        """
        leftest = self.robot.read_sensor_data(0)
        left = self.robot.read_sensor_data(1)
        right = self.robot.read_sensor_data(2)
        rightest = self.robot.read_sensor_data(3)

        if left or right:
            self.pid.update(int(left) - int(right))
        # utils.log(self.pid.correction)

        return SensorData(
            leftest,
            left,
            right,
            rightest,
        )
