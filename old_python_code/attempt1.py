import time
import math
import struct
import serial
from smbus2 import SMBus
from enum import Enum, auto

# Arduino connection
ARDUINO_PORT = "/dev/ttyACM0"
BAUD_RATE = 115200

# Motor controller
MOTOR_ADDRESS = 0x26
SPEED_REGISTER = 0x06

# Course settings
NUM_POSTS = 4
POST_SPACING = 100.0
POST_RADIUS = 5.0

# Driving settings
MOTOR_SPEED = 100
TURN_SPEED = 100

APPROACH_DISTANCE = 60.0
STOP_DISTANCE = 50.0
LATERAL_OFFSET = 40.0
PASS_CLEARANCE = 40.0

# Calibration settings
# Measure these before running the course
DRIVE_CM_PER_SECOND = None
TURN_90_TIME = None

# Safety settings
DATA_TIMEOUT = 0.5
APPROACH_TIMEOUT = 15.0
SEARCH_TIMEOUT = 10.0

# Verify motor channel arrangement
LEFT_MOTORS = (0, 2)
RIGHT_MOTORS = (1, 3)


class State(Enum):
    SEARCH_POST = auto()
    APPROACH_POST = auto()
    TURN_AWAY = auto()
    MOVE_OFFSET = auto()
    ALIGN_FORWARD = auto()
    PASS_POST = auto()
    TURN_TO_CENTRE = auto()
    RETURN_TO_CENTRE = auto()
    ALIGN_COURSE = auto()
    NEXT_POST = auto()
    FINISHED = auto()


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
    set_motors(bus, (MOTOR_SPEED,) * 4)


def turn(bus, direction):

    speeds = [0, 0, 0, 0]

    for motor in LEFT_MOTORS:
        speeds[motor] = TURN_SPEED * direction

    for motor in RIGHT_MOTORS:
        speeds[motor] = -TURN_SPEED * direction

    set_motors(bus, speeds)


# -------------------------
# Sensor functions
# -------------------------

def read_sensor(arduino, timeout=DATA_TIMEOUT):

    start = time.monotonic()

    while time.monotonic() - start < timeout:

        raw = arduino.readline()

        if not raw:
            continue

        message = raw.decode(
            "ascii", errors="replace"
        ).strip()

        parts = message.split(",")

        if len(parts) != 4 or parts[0] != "D":
            continue

        status = parts[3].strip()

        if status != "OK":
            return None, status

        try:
            distance = float(parts[2])
        except ValueError:
            raise RuntimeError("Invalid distance")

        if not math.isfinite(distance) or distance <= 0:
            raise RuntimeError("Invalid distance")

        print(f"Distance: {distance:.1f} cm")

        return distance, status

    raise RuntimeError("Sensor timeout")


# -------------------------
# Timed movements
# -------------------------

def timed_turn(bus, arduino, direction, angle):

    duration = TURN_90_TIME * abs(angle) / 90.0

    print(f"Turning {angle} degrees")

    start = time.monotonic()

    try:
        while time.monotonic() - start < duration:

            turn(bus, direction)

            distance, status = read_sensor(arduino)

            if status not in ("OK", "NO_ECHO"):
                raise RuntimeError(
                    f"Sensor error: {status}"
                )

    finally:
        stop(bus)

    time.sleep(0.2)


def timed_forward(bus, arduino, distance_cm):

    duration = distance_cm / DRIVE_CM_PER_SECOND

    print(f"Moving {distance_cm:.1f} cm")

    start = time.monotonic()

    try:
        while time.monotonic() - start < duration:

            distance, status = read_sensor(arduino)

            if status not in ("OK", "NO_ECHO"):
                raise RuntimeError(
                    f"Sensor error: {status}"
                )

            if distance is not None:
                if distance <= STOP_DISTANCE:
                    raise RuntimeError(
                        "Unexpected obstacle"
                    )

            if time.monotonic() - start >= duration:
                break

            forward(bus)

    finally:
        stop(bus)

    time.sleep(0.2)


# -------------------------
# Post detection
# -------------------------

def search_post(bus, arduino):

    stop(bus)

    start = time.monotonic()

    while time.monotonic() - start < SEARCH_TIMEOUT:

        distance, status = read_sensor(arduino)

        if status == "OK":
            return distance

        if status != "NO_ECHO":
            raise RuntimeError(
                f"Sensor error: {status}"
            )

    raise RuntimeError("Unable to find next post")


def approach_post(bus, arduino):

    start = time.monotonic()

    try:
        while True:

            if time.monotonic() - start > APPROACH_TIMEOUT:
                raise RuntimeError("Approach timeout")

            distance, status = read_sensor(arduino)

            if status != "OK":
                raise RuntimeError("Post lost")

            if distance <= STOP_DISTANCE:
                raise RuntimeError(
                    "Post too close"
                )

            if distance <= APPROACH_DISTANCE:
                print("Approach complete")
                return distance

            forward(bus)

    finally:
        stop(bus)


# -------------------------
# Main state machine
# -------------------------

def main():

    if DRIVE_CM_PER_SECOND is None or TURN_90_TIME is None:
        print("Motor calibration required before driving")
        return

    if DRIVE_CM_PER_SECOND <= 0 or TURN_90_TIME <= 0:
        print("Invalid calibration values")
        return

    state = State.SEARCH_POST

    post_number = 1

    # +1 = pass on right
    # -1 = pass on left
    direction = 1

    approach_distance = None

    with SMBus(1) as bus:

        try:

            stop(bus)

            with serial.Serial(
                ARDUINO_PORT,
                BAUD_RATE,
                timeout=0.1
            ) as arduino:

                time.sleep(2)

                print("Slalom program ready")
                print(f"Number of posts: {NUM_POSTS}")

                input("Press Enter to start...")

                arduino.reset_input_buffer()

                while state != State.FINISHED:

                    print()
                    print(f"Post: {post_number}")
                    print(f"State: {state.name}")

                    # -------------------------
                    # Find the post
                    # -------------------------

                    if state == State.SEARCH_POST:

                        search_post(bus, arduino)

                        state = State.APPROACH_POST

                    # -------------------------
                    # Approach the post
                    # -------------------------

                    elif state == State.APPROACH_POST:

                        approach_distance = approach_post(
                            bus, arduino
                        )

                        state = State.TURN_AWAY

                    # -------------------------
                    # Rotate away from post
                    # -------------------------

                    elif state == State.TURN_AWAY:

                        timed_turn(
                            bus, arduino, direction, 90
                        )

                        state = State.MOVE_OFFSET

                    # -------------------------
                    # Move to side of post
                    # -------------------------

                    elif state == State.MOVE_OFFSET:

                        timed_forward(
                            bus, arduino, LATERAL_OFFSET
                        )

                        state = State.ALIGN_FORWARD

                    # -------------------------
                    # Face down the course
                    # -------------------------

                    elif state == State.ALIGN_FORWARD:

                        timed_turn(
                            bus, arduino, -direction, 90
                        )

                        state = State.PASS_POST

                    # -------------------------
                    # Drive past post
                    # -------------------------

                    elif state == State.PASS_POST:

                        pass_distance = (
                            approach_distance
                            + POST_RADIUS
                            + PASS_CLEARANCE
                        )

                        timed_forward(
                            bus, arduino, pass_distance
                        )

                        if post_number == NUM_POSTS:
                            state = State.FINISHED
                        else:
                            state = State.TURN_TO_CENTRE

                    # -------------------------
                    # Return to centreline
                    # -------------------------

                    elif state == State.TURN_TO_CENTRE:

                        timed_turn(
                            bus, arduino, -direction, 90
                        )

                        state = State.RETURN_TO_CENTRE

                    elif state == State.RETURN_TO_CENTRE:

                        timed_forward(
                            bus, arduino, LATERAL_OFFSET
                        )

                        state = State.ALIGN_COURSE

                    # -------------------------
                    # Face next post
                    # -------------------------

                    elif state == State.ALIGN_COURSE:

                        timed_turn(
                            bus, arduino, direction, 90
                        )

                        state = State.NEXT_POST

                    # -------------------------
                    # Update post counter
                    # -------------------------

                    elif state == State.NEXT_POST:

                        post_number += 1

                        direction *= -1

                        state = State.SEARCH_POST

                print("COURSE COMPLETE")

        except KeyboardInterrupt:
            print("\nManual stop")

        except RuntimeError as error:
            print(f"\nERROR: {error}")

        finally:
            stop(bus)
            print("Motors stopped")


if __name__ == "__main__":
    main()