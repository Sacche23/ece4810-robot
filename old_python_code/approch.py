
import time
import struct
import serial
from smbus2 import SMBus

# Arduino connection
ARDUINO_PORT = "/dev/ttyACM0"
BAUD_RATE = 115200

# Motor driver
MOTOR_ADDRESS = 0x26
SPEED_REGISTER = 0x06

# Driving settings
MOTOR_SPEED = 100
FORWARD_SIGNS = (1, 1, 1, 1)

STOP_DISTANCE = 60.0
MIN_START_DISTANCE = 100.0
MAX_VALID_DISTANCE = 150.0

# Safety limits
MAX_DRIVE_TIME = 8.0
DATA_TIMEOUT = 0.5
START_READINGS = 3


# -------------------------
# Motor functions
# -------------------------

def set_motors(bus, speeds):
    data = []

    for speed in speeds:
        data.extend(struct.pack(">h", speed))

    bus.write_i2c_block_data(
        MOTOR_ADDRESS,
        SPEED_REGISTER,
        data
    )


def stop(bus):
    set_motors(bus, (0, 0, 0, 0))


def forward(bus):
    speeds = tuple(
        MOTOR_SPEED * sign
        for sign in FORWARD_SIGNS
    )
    set_motors(bus, speeds)


# -------------------------
# Main program
# -------------------------

def main():

    with SMBus(1) as bus:
        try:
            stop(bus)

            with serial.Serial(
                ARDUINO_PORT,
                BAUD_RATE,
                timeout=0.1
            ) as arduino:

                time.sleep(2)
                arduino.reset_input_buffer()

                print("Cart ready")
                print("Press Ctrl+C to stop")

                input("Press Enter to start...")

                moving = False
                good_readings = 0
                drive_start = None
                last_data = time.monotonic()

                while True:

                    now = time.monotonic()

                    # Check safety timers
                    if now - last_data > DATA_TIMEOUT:
                        print("Sensor timeout - STOP")
                        break

                    if moving and (
                        now - drive_start >= MAX_DRIVE_TIME
                    ):
                        print("Maximum drive time - STOP")
                        break

                    # Read Arduino
                    raw = arduino.readline()

                    if not raw:
                        continue

                    message = raw.decode(
                        "ascii", errors="replace"
                    ).strip()

                    if message.startswith("ERR,"):
                        print("Sensor error:", message)
                        break

                    if not message.startswith("D,"):
                        print("Invalid data:", message)
                        break

                    try:
                        distance = float(
                            message.split(",")[1]
                        )
                    except ValueError:
                        print("Invalid distance")
                        break

                    if not (
                        0 < distance <= MAX_VALID_DISTANCE
                    ):
                        print("Distance out of range")
                        break

                    last_data = time.monotonic()

                    print(f"Distance: {distance:.1f} cm")

                    # Stop when close to the post
                    if distance <= STOP_DISTANCE:
                        print("POST REACHED - STOP")
                        break

                    # Start only with a safe distance
                    if not moving:

                        if distance >= MIN_START_DISTANCE:
                            good_readings += 1
                        else:
                            good_readings = 0

                        if good_readings >= START_READINGS:
                            print("DRIVING FORWARD")
                            forward(bus)
                            moving = True
                            drive_start = time.monotonic()

        except KeyboardInterrupt:
            print("\nKeyboard stop")

        finally:
            stop(bus)
            print("Motors stopped")


if __name__ == "__main__":
    main()
