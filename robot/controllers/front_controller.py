# type: ignore
from robot import Robot
from map import layout, RIBS, adjacent_rib, UPSTAIRS
from config import SPEED_MOVING_AVERAGE_SAMPLES, P_GAIN, I_GAIN, D_GAIN, TOF_THRESHOLD
import utils


# Abstract State Class
class State:
    def run(self, controller: "FrontController"):
        """
        Run the function of the state
        """
        ...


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


class SensorData:
    leftest: bool
    left: bool
    right: bool
    rightest: bool

    def __init__(self, leftest, left, right, rightest):
        self.leftest = leftest
        self.left = left
        self.right = right
        self.rightest = rightest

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


class FrontController:
    """
    Controller for robot with sensor config in line at the front.
    """

    # PID for realign, updates on every call to sensor_data
    pid = PID(0, p=P_GAIN, i=I_GAIN, d=D_GAIN)

    # Current node the robot is at
    position: int
    # Current direction robot is facing
    direction: int
    # States stack, storing the next states to run
    states = []
    # Timer for junction debouncing
    junction_timer: float = -1

    # Past SPEED_MOVING_AVERAGE_SAMPLES number of speeds
    l_speeds = [0.0] * SPEED_MOVING_AVERAGE_SAMPLES
    r_speeds = [0.0] * SPEED_MOVING_AVERAGE_SAMPLES

    # Positions of node before entering rib for found reels
    reel_spines = []

    pickups = 0

    bottom = True

    # Initiate position
    def __init__(self, robot: Robot, position: int, direction: int, initial_states):
        self.robot = robot
        self.position = position
        self.direction = direction
        self.states = initial_states
        self.initial = {
            "position": position,
            "direction": direction,
            "states": initial_states,
        }
        self.start_time = None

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

    # Reset everything but known reel node positions
    def reset(self) -> None:
        self.pid.reset()

        self.position = self.initial["position"]
        self.direction = self.initial["direction"]
        self.states = self.initial["states"]
        self.robot.reset()
        self.junction_timer = -1
        self.stop()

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

        return SensorData(
            leftest,
            left,
            right,
            rightest,
        )

    def detected_box(self) -> bool:
        """
        Polls correct time of flight sensor to detect box
        """
        rib = adjacent_rib(self.position)
        rib_direction = [dir for (node, dir) in layout[self.position] if node == rib][0]
        rib_side = "right" if (rib_direction - self.direction) % 4 == 1 else "left"
        tof_reading = [self.robot.detected_box_l(), self.robot.detected_box_r()][
            rib_side == "right"
        ]
        utils.log(tof_reading)
        return tof_reading < TOF_THRESHOLD

    def shortest_path_to(self, sink: int):
        """
        Uses BFS to determine shortest path from source to sink.
        Returns a list of every node on the path excluding the source
        but including the sink.
        """

        # Queue for canonical BFS. Stores the next nodes to be visited
        # as tuples of (node, neighbour that was visited before it)
        queue = [(self.position, self.direction, -1)]
        # Dictionary from visited node to its neighbour which was visited before it
        store = {}

        while True:
            # Get next node to visit
            node, dir, prev = queue.pop(0)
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
            # Get adjacent nodes to the newly discovered nodes, but not those behind
            neighbours = [(i, d) for (i, d) in layout[node] if not (d + 2) % 4 == dir]
            # Add undiscovered adjacent nodes to queue
            queue.extend([(i, d, node) for (i, d) in neighbours if i not in store])
