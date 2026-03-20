from machine import Pin, PWM
from utime import sleep

class Motor:
    def __init__(self, dirPin, PWMPin):
        self.mDir = Pin(dirPin, Pin.OUT)  # set motor direction pin
        self.pwm = PWM(Pin(PWMPin))  # set motor pwm pin
        self.pwm.freq(1000)  # set PWM frequency
        self.pwm.duty_u16(0)  # set duty cycle - 0=off
        
    def off(self):
        self.pwm.duty_u16(0)
        
    def Forward(self, speed=100):
        print("forward")
        self.mDir.value(1)                     
        self.pwm.duty_u16(int(65535 * speed / 100))  # speed range 0-100 motor

    def Reverse(self, speed=30):
        self.mDir.value(0)
        print("reversing")
        self.pwm.duty_u16(int(65535 * speed / 100))


def test_motor3():
    motor_r = Motor(dirPin=7, PWMPin=6)  # Motor 3 is controlled from Motor Driv2 #1, which is on GP4/5
    motor_l = Motor(dirPin=4, PWMPin=5)
#
    motor_r.Forward()
    
    motor_l.Forward()
    sleep(15)
    motor_r.off()
    motor_l.off()
    print("off")
    motor_r.Reverse()
    
    motor_l.Reverse()
    
    sleep(15)
    motor_r.off()
    motor_l.off()
    print("off")
   #     sleep(10)
    #    print(motor3.pwm.duty_u16())
        #sleep(2)
        #print("Reverse")
        #motor3.Reverse()
        #sleep(2)


if __name__ == "__main__":
    test_motor3()
    
