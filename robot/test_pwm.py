from machine import Pin, PWM
from utime import sleep


def set_position(level, direction=0):
    pwm_pin_no = 15  # Pin 15 = GP20 (labelled 34 on the jumper)
    pwm_pin = PWM(Pin(pwm_pin_no), 100)
    u16_level = int(65535 * level / 100)
    pwm_pin.duty_u16(u16_level)
    if direction:
        print(f"Level={level}, u16_level={u16_level}, direction={direction}")

def test_pwm():
    level = 4  # 4-25 is servo's operating range
    direction = 1  # 1=up, -1=down
    try:
        while True:
            # PWM the specified pin
            set_position(level, direction)
            # update level and sleep
            level += direction
            if level == 25:
                direction = -1
            elif level == 4:
                direction = 1
            sleep(2)
    except KeyboardInterrupt:
        # reset servo back to its zero position
        
        set_position(4)
        sleep(2)
    #level = 25
    #u16_level = int(65535 * level / 100)
    #pwm_pin.duty_u16(u16_level)


if __name__ == "__main__":
    test_pwm()
