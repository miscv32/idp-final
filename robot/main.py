from robot import Robot
from controllers.front_controller import FrontController
from controllers.logic_states import StartingBay, TurnAndPickup, SearchPath
from controllers.path_finding import ShortestPath
from controllers.movement_states import Flip, DeadReverse
import utils
import time
from config import START_POS, START_DIR, OPEN_GRABBER, RAISE_GRABBER

from machine import Pin


robot = Robot()
controller = FrontController(robot, START_POS, START_DIR, [SearchPath()])


button_pin = 16
button = Pin(button_pin, Pin.IN, Pin.PULL_DOWN)

go = False
last_2_buttons = [0, 0]

try:
    while True:
        last_2_buttons.pop(0)
        last_2_buttons.append(button.value())
        if last_2_buttons == [0, 1]:
            go = not go
            if controller.start_time is None:
                controller.start_time = time.ticks_ms()
            robot.grabber_hand.position(OPEN_GRABBER)
            robot.grabber_arm.position(RAISE_GRABBER)
            if not go:
                robot = Robot()
                controller.reset()
        if go:
            controller.step()

finally:
    controller.stop()
    with open("log.txt", "w") as f:
        f.write(utils.master_log)
