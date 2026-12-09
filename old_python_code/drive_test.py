
import time
import struct
from smbus2 import SMBus

# Motor driver settings
MOTOR_ADDRESS = 0x26
SPEED_REGISTER = 0x06

# Test settings
MOTOR_SPEED = 100
DRIVE_TIME = 2
STOP_TIME = 3

# Change signs if motors rotate backwards
FORWARD_SIGNS = (1, 1, 1, 1)


def set_motors(bus, speeds):
    data = []
    for speed in speeds:
        data.extend(struct.pack(">h", speed))

    bus.write_i2c_block_data(
        MOTOR_ADDRESS, SPEED_REGISTER, data
    )


def stop(bus):
    set_motors(bus, (0, 0, 0, 0))


def forward(bus):
    speeds = tuple(
        MOTOR_SPEED * sign for sign in FORWARD_SIGNS
    )
    set_motors(bus, speeds)


def main():
    with SMBus(1) as bus:
        try:
            # Stop motors before testing
            stop(bus)

            print("Motor test ready.")
            print("Press Ctrl+C to stop.")
            input("Press Enter to begin...")

            while True:
                print("Driving forward")
                forward(bus)
                time.sleep(DRIVE_TIME)

                print("Stopped")
                stop(bus)
                time.sleep(STOP_TIME)

        except KeyboardInterrupt:
            print("\nKeyboard stop activated")

        finally:
            stop(bus)
            print("All motors stopped")


if __name__ == "__main__":
    main()
