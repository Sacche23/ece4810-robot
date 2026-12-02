import time
from demo import set_motor_parameter, control_speed, control_pwm

set_motor_parameter()
TEST_SPEED = 150     # raise slowly if nothing moves (dead zone!)

try:
    for i in range(4):
        cmds = [0, 0, 0, 0]
        cmds[i] = TEST_SPEED
        input(f"Press Enter to spin M{i+1} forward (watch which wheel)...")
        control_speed(*cmds)
        time.sleep(1.5)
        control_speed(0, 0, 0, 0)
finally:
    control_pwm(0, 0, 0, 0)
    control_speed(0, 0, 0, 0)
