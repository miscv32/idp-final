from abc import ABC, abstractmethod
from robot import Robot


class BaseController(ABC):
    """Abstract base class for robot controllers.

    Users extend this class and implement the step() method to control the robot.
    The main loop calls step() every frame.
    """

    def __init__(self, robot: Robot):
        self.robot = robot

    @abstractmethod
    def step(self) -> None:
        """Called every frame to update robot control.

        Args:
            target_node: Optional target node ID for junction navigation (future use).

        The implementation should:
        1. Read sensor data using self.robot.read_sensor_data(n)
        2. Compute desired wheel speeds
        3. Set speeds using self.robot.set_l_speed() and self.robot.set_r_speed()
        """
        raise NotImplementedError

    @abstractmethod
    def reset(self) -> None:
        """Called when the simulation wishes to reset your robot. 
        If your controller depends on previous state, then you should clear that previous state here."""
        raise NotImplementedError
