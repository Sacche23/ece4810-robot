#!/usr/bin/env python3
"""
Do the wheels keep moving after we say stop?   ROBOT ON BLOCKS (wheels off the ground)!

Spins the robot 'in place' for 1 s, stops it two different ways, and prints the encoder
counts for 3 s afterwards. Counts that keep growing = the motor board is still driving.
"""
import time
from smbus2 import SMBus
import slalom as S

PWM_REG = 0x07

def watch(bus, seconds=3.0):
    base = S.read_encoders(bus)
    t0 = time.monotonic()
    while time.monotonic() - t0 < seconds:
        d = S.encoder_delta(base, S.read_encoders(bus))
        print(f"   t={time.monotonic() - t0:3.1f}s  counts since stop {d}")
        time.sleep(0.25)

with SMBus(1) as bus:
    try:
        S.STOP_WITH_PWM_ZERO = False
        S.stop(bus)
        for name in ("A: speed-0 only", "B: PWM-0, then speed-0"):
            input(f"\n[{name}]  Robot on blocks? Press Enter: it spins 1 s, then stops...")
            S.drive(bus, 150, -150)
            time.sleep(1.0)
            if name.startswith("A"):
                S.set_motors(bus, (0, 0, 0, 0))
            else:
                bus.write_i2c_block_data(S.MOTOR_ADDR, PWM_REG, [0] * 8)
                S.set_motors(bus, (0, 0, 0, 0))
            watch(bus)
    finally:
        S.STOP_WITH_PWM_ZERO = True
        S.stop(bus)
        print("Motors stopped")