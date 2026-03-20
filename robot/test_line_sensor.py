from machine import Pin, PWM
from utime import sleep



class LineSensor():
    def __init__(self, pin, io=Pin.IN, pullupdown=Pin.PULL_UP):
        self.line_sensor = Pin(pin, io, pullupdown)
    def value(self):
        return self.line_sensor.value()
line_sensors = [LineSensor(19), LineSensor(20), LineSensor(21), LineSensor(22)]
        
while True:
    print([ x.value() for x in line_sensors])
    sleep(3)