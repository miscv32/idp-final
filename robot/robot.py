import hw
from time import sleep

from config import (
    CLOSE_GRABBER,
    GRABBER_SLEEP_TIME,
    LOWER_GRABBER,
    OPEN_GRABBER,
    RAISE_GRABBER,
    THRESHOLD_100_OHMS,
    THRESHOLD_10K_OHMS,
    THRESHOLD_1K_OHMS,
    THRESHOLD_100K_OHMS,
)


class Robot:
    box_holding = None

    def __init__(
        self,
    ):
        # TODO maybe swap l and r
        self.motor_l = hw.Motor(4, 5)
        self.motor_r = hw.Motor(7, 6)
        self.line_sensors = [
            hw.LineSensor(19),
            hw.LineSensor(20),
            hw.LineSensor(21),
            hw.LineSensor(22),
        ]
        self.tof_l = hw.TimeOfFlight(0, 8, 9)
        self.tof_r = hw.TimeOfFlight(1, 26, 27)
        self.grabber_hand = hw.Servo(15)
        self.grabber_arm = hw.Servo(13)
        self.ohmmeter = hw.Ohmmeter()
        self.leds = hw.LEDs()
        self.leds.off()

    def set_l_speed(self, speed: float) -> None:
        """Set the speed of the left wheel. Input is clamped to the range [-1, 1]"""
        # utils.log(f"l: {speed}")
        forward = speed > 0
        mag = abs(speed)
        mag = min(int(mag * 100), 100) / 1
        if forward:
            self.motor_l.Forward(mag)
        else:
            self.motor_l.Reverse(mag)

    def set_r_speed(self, speed: float) -> None:
        """Set the speed of the right wheel. Input is clamped to the range [-1, 1]"""
        # utils.log(f"r: {speed}")
        forward = speed > 0
        mag = abs(speed)
        mag = min(int(mag * 100), 100) / 1
        if forward:
            self.motor_r.Forward(mag)
        else:
            self.motor_r.Reverse(mag)

    def read_sensor_data(self, n: int) -> bool:
        """Read sensor n. Returns True for white (track), False for black (not track)."""
        return self.line_sensors[n].value() == 1  # inverted, check w datasheet pls

    def detected_box_l(self) -> bool:
        distances = [self.tof_l.distance_sample() for i in range(10)]
        return sum(distances) / len(distances)

    def detected_box_r(self) -> bool:
        distances = [self.tof_r.distance_sample() for i in range(10)]
        return sum(distances) / len(distances)

    def grab(
        self, upstairs: bool
    ):  # WARN this function calls sleep(), which blocks. Don't call this while moving!!
        if upstairs:
            self.grabber_arm.position(LOWER_GRABBER)
            sleep(GRABBER_SLEEP_TIME)
        self.grabber_hand.position(CLOSE_GRABBER)
        sleep(GRABBER_SLEEP_TIME)
        if upstairs:
            self.grabber_arm.position(RAISE_GRABBER)
            sleep(GRABBER_SLEEP_TIME)

        reading = self.ohmmeter.voltage_sample()
        if reading < THRESHOLD_100_OHMS:
            self.box_holding = "blue"
            self.leds.on(self.box_holding)
        elif reading < THRESHOLD_1K_OHMS:
            self.box_holding = "green"
            self.leds.on(self.box_holding)
        elif reading < THRESHOLD_10K_OHMS:
            self.box_holding = "red"
            self.leds.on(self.box_holding)
        elif reading < THRESHOLD_100K_OHMS:
            self.box_holding = "yellow"
            self.leds.on(self.box_holding)
        else:
            self.box_holding = None
            self.leds.off()
            self.grabber_hand.position(OPEN_GRABBER)
            sleep(GRABBER_SLEEP_TIME)

    def drop(
        self,
    ):  # WARN this function calls sleep(), which blocks. Don't call this while moving!!
        self.grabber_arm.position(LOWER_GRABBER)
        sleep(GRABBER_SLEEP_TIME)
        self.grabber_hand.position(OPEN_GRABBER)
        sleep(GRABBER_SLEEP_TIME)
        self.grabber_arm.position(RAISE_GRABBER)
        sleep(GRABBER_SLEEP_TIME)
        self.box_holding = None
        self.leds.off()

    def reset(self):
        self.leds.off()
        self.box_holding = None
        self.grabber_hand.position(OPEN_GRABBER)
        self.grabber_arm.position(RAISE_GRABBER)
