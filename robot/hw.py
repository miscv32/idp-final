from machine import Pin, PWM, ADC, I2C
from libs.VL53L0X.VL53L0X import VL53L0X


class LEDs:
    def __init__(self):
        self.blue = Pin(10, Pin.OUT)
        self.green = Pin(11, Pin.OUT)
        self.red = Pin(12, Pin.OUT)
        self.yellow = Pin(14, Pin.OUT)

    def on(self, light):
        if light == "blue":
            self.blue.on()
        elif light == "green":
            self.green.on()
        elif light == "red":
            self.red.on()
        elif light == "yellow":
            self.yellow.on()
        else:
            raise Exception("Unexpected colour")

    def off(self):
        self.blue.off()
        self.green.off()
        self.red.off()
        self.yellow.off()


class Motor:
    def __init__(self, dirPin, PWMPin):
        self.mDir = Pin(dirPin, Pin.OUT)  # set motor direction pin
        self.pwm = PWM(Pin(PWMPin))  # set motor pwm pin
        self.pwm.freq(1000)  # set PWM frequency
        self.pwm.duty_u16(0)  # set duty cycle - 0=off

    def off(self):
        self.pwm.duty_u16(0)

    def Forward(self, speed=100):
        self.mDir.value(1)  # forward = 1, reverse = 0
        self.pwm.duty_u16(int(65535 * speed / 100))  # speed range 0-100 motor

    def Reverse(self, speed=30):
        self.mDir.value(0)
        self.pwm.duty_u16(int(65535 * speed / 100))


class LineSensor:
    def __init__(self, pin, io=Pin.IN, pullupdown=Pin.PULL_UP):
        self.line_sensor = Pin(pin, io, pullupdown)

    def value(self):
        return self.line_sensor.value()


class Servo:
    def __init__(self, PWMPinNumber=15):
        self.PWMPin = PWM(Pin(PWMPinNumber), 100)

    def position(self, level):
        """
        Set the position of the servo using its level.
        0 deg = level 4, 270 deg = level 25
        level = (angle_deg / 270) * 21 + 4
        """
        level = max(level, 4)
        level = min(level, 25)
        u16_level = int(65535 * level / 100)
        self.PWMPin.duty_u16(u16_level)


class Ohmmeter:
    def __init__(self, ADCPin=28):
        self.adc = ADC(ADCPin)

    def voltage_sample(self):
        ADC_MAX_RAW = 65535
        VOLTAGE_MAX = 3.3
        return self.adc.read_u16() * VOLTAGE_MAX / ADC_MAX_RAW


class TimeOfFlight:
    def __init__(self, id=0, sda_pin=8, scl_pin=9):
        self.i2c_bus = I2C(id=id, sda=Pin(sda_pin), scl=Pin(scl_pin))
        self.vl53l0 = VL53L0X(self.i2c_bus)
        self.vl53l0.set_Vcsel_pulse_period(self.vl53l0.vcsel_period_type[0], 18)
        self.vl53l0.set_Vcsel_pulse_period(self.vl53l0.vcsel_period_type[1], 14)
        self.vl53l0.start()

    def distance_sample(self):
        """
        Returns distance sampled by the ToF sensor (in mm)
        """
        return self.vl53l0.read()

    def __del__(self):
        self.vl53l0.stop()
