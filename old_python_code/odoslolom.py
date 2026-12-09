import time
import math
import struct
import serial
from smbus2 import SMBus
from enum import Enum, auto

# =========================
# HARDWARE
# =========================

ARDUINO_PORT = "/dev/ttyACM0"
BAUD_RATE = 115200

MOTOR_ADDRESS = 0x26
SPEED_REGISTER = 0x06

LEFT_MOTORS = (0, 1)
RIGHT_MOTORS = (2, 3)

# =========================
# MEASURED CALIBRATION
# =========================

COUNTS_PER_CM = (
40.00, 40.59, 40.65, 40.24
)

COUNTS_PER_90 = (
    1100.30, 1100.10, 1100.40, 1100.20
)

# =========================
# MOTOR SPEEDS
# =========================

STRAIGHT_SPEED = 1000
CURVE_OUTER_SPEED = 300
CURVE_INNER_SPEED = 200
TURN_SPEED = 150
SLOW_SPEED = 100

# =========================
# COURSE GEOMETRY (cm)
# =========================

POST_SPACING = 100.0
POST_RADIUS = 5.0
CLEARANCE = 2.0

# Extra clearance for ultrasonic bearing uncertainty
BEAM_MARGIN = 4.0

# Travel beyond final tangent point
FINISH_DISTANCE = 10.0

# =========================
# SENSOR SETTINGS
# =========================

MAX_POST_DISTANCE = 180.0
STOP_DISTANCE = 45.0

CONFIRM_READINGS = 2
CONFIRM_TOLERANCE = 15.0
DATA_TIMEOUT = 0.5

# =========================
# SAFETY LIMITS
# =========================

MAX_SEARCH_ANGLE = 150.0
MAX_SEARCH_TRAVEL = 150.0

SEARCH_TIMEOUT = 15.0
MOVEMENT_TIMEOUT = 30.0
STALL_TIMEOUT = 1.5

SAMPLE_INTERVAL = 0.03
SETTLE_TIME = 0.3


class State(Enum):
    FIND_FIRST = auto()
    CONFIRM = auto()
    OFFSET = auto()
    STRAIGHT = auto()
    CURVE_SEARCH = auto()
    NEXT_POST = auto()
    FINISH = auto()


# =========================
# MOTOR CONTROL
# =========================

def set_motors(bus, speeds):

    data = []

    for speed in speeds:
        data.extend(
            struct.pack(">h", int(speed))
        )

    bus.write_i2c_block_data(
        MOTOR_ADDRESS,
        SPEED_REGISTER,
        data
    )


def stop(bus):
    set_motors(bus, (0, 0, 0, 0))


def drive(bus, left, right):

    set_motors(bus, (
        left,
        left,
        right,
        right
    ))


def forward(bus, speed):
    drive(bus, speed, speed)


def rotate_motors(bus, direction, speed):

    drive(
        bus,
        direction * speed,
        -direction * speed
    )


def curve_motors(bus, direction):

    if direction == 1:

        drive(
            bus,
            CURVE_OUTER_SPEED,
            CURVE_INNER_SPEED
        )

    else:

        drive(
            bus,
            CURVE_INNER_SPEED,
            CURVE_OUTER_SPEED
        )


# =========================
# ENCODERS
# =========================

def read_encoders(bus):

    counts = []

    for motor in range(4):

        register = 0x20 + 2 * motor

        high = bus.read_i2c_block_data(
            MOTOR_ADDRESS, register, 2
        )

        low = bus.read_i2c_block_data(
            MOTOR_ADDRESS, register + 1, 2
        )

        count = struct.unpack(
            ">i", bytes(high + low)
        )[0]

        counts.append(count)

    return counts


def encoder_delta(initial, current):

    return [
        ((current[i] - initial[i] + 2**31)
         % 2**32) - 2**31
        for i in range(4)
    ]


def distance_travelled(initial, current):

    delta = encoder_delta(initial, current)

    distances = [
        delta[i] / COUNTS_PER_CM[i]
        for i in range(4)
    ]

    return sum(distances) / 4.0


def heading_change(initial, current):

    delta = encoder_delta(initial, current)

    signs = (1, 1, -1, -1)

    angles = [
        signs[i] * delta[i] * 90.0
        / COUNTS_PER_90[i]
        for i in range(4)
    ]

    # Positive = right
    # Negative = left

    return sum(angles) / 4.0


# =========================
# ULTRASONIC SENSOR
# =========================

class Ultrasonic:

    def __init__(self, arduino):

        self.arduino = arduino
        self.buffer = b""

        self.distance = None
        self.timestamp = None
        self.last_received = None
        self.sequence = 0

    def update(self):

        waiting = self.arduino.in_waiting

        if waiting:

            self.buffer += self.arduino.read(waiting)

            while b"\n" in self.buffer:

                raw, self.buffer = self.buffer.split(
                    b"\n", 1
                )

                message = raw.decode(
                    "ascii",
                    errors="replace"
                ).strip()

                if not message:
                    continue

                parts = message.split(",")

                # NO_ECHO is a fresh sensor report, not a detected post.
                if len(parts) == 3 and parts[0] == "E":
                    if parts[2].strip() != "NO_ECHO":
                        raise RuntimeError("Sensor error: " + message)

                    timestamp = int(parts[1])
                    distance = float("inf")

                elif len(parts) == 4 and parts[0] == "D":
                    if parts[3].strip() not in ("OK", "NEAR"):
                        raise RuntimeError("Sensor error: " + message)

                    timestamp = int(parts[1])
                    distance = float(parts[2])

                    if not math.isfinite(distance) or distance <= 0:
                        raise RuntimeError("Invalid distance")

                    # Do not let a later NO_ECHO hide a close object
                    # in the same batch of serial messages.
                    if distance <= STOP_DISTANCE:
                        raise RuntimeError(
                            f"Object too close: {distance:.1f} cm"
                        )

                else:
                    raise RuntimeError("Invalid sensor message: " + message)

                # Do not count repeated readings
                if timestamp == self.timestamp:
                    continue

                self.timestamp = timestamp
                self.distance = distance
                self.last_received = time.monotonic()
                self.sequence += 1

        if len(self.buffer) > 1024:
            raise RuntimeError("Serial framing error")

        if self.last_received is not None:

            if (
                time.monotonic() - self.last_received
                > DATA_TIMEOUT
            ):
                raise RuntimeError("Sensor timeout")

        return self.distance

    def check(self):

        distance = self.update()

        if distance is None:

            raise RuntimeError("No sensor measurement")

        if distance <= STOP_DISTANCE:

            raise RuntimeError(
                f"Object too close: {distance:.1f} cm"
            )

        return distance

    def fresh_reading(self, timeout=DATA_TIMEOUT):

        sequence = self.sequence
        start = time.monotonic()

        while time.monotonic() - start < timeout:

            self.update()

            if self.sequence != sequence:
                return self.check()

            time.sleep(0.01)

        raise RuntimeError("No fresh sensor reading")


def post_detected(distance):

    return STOP_DISTANCE < distance <= MAX_POST_DISTANCE


# =========================
# MOVEMENT SAFETY
# =========================

class ProgressWatch:

    def __init__(self):

        self.start = time.monotonic()
        self.last_progress = self.start
        self.previous = 0.0

    def check(self, progress):

        now = time.monotonic()

        if now - self.start > MOVEMENT_TIMEOUT:

            raise RuntimeError("Movement timeout")

        if progress > self.previous + 0.2:

            self.previous = progress
            self.last_progress = now

        if now - self.last_progress > STALL_TIMEOUT:

            raise RuntimeError("Motor movement stalled")


# =========================
# ROTATE USING ODOMETRY
# =========================

def rotate(bus, sensor, direction, target_angle):

    print(
        f"Rotating {target_angle:.1f} degrees "
        f"{'RIGHT' if direction == 1 else 'LEFT'}"
    )

    initial = read_encoders(bus)
    watch = ProgressWatch()

    try:

        while True:

            sensor.check()

            current = read_encoders(bus)

            angle = (
                direction *
                heading_change(initial, current)
            )

            remaining = target_angle - angle

            if remaining <= 0:
                break

            watch.check(angle)

            if remaining < 8:
                speed = SLOW_SPEED
            else:
                speed = TURN_SPEED

            rotate_motors(
                bus,
                direction,
                speed
            )

            time.sleep(SAMPLE_INTERVAL)

    finally:

        stop(bus)

    time.sleep(SETTLE_TIME)

    final = read_encoders(bus)

    actual = (
        direction *
        heading_change(initial, final)
    )

    print(f"Rotation completed: {actual:.1f} degrees")

    return actual


# =========================
# STRAIGHT LINE ODOMETRY
# =========================

def drive_distance(bus, sensor, target):

    print(f"Driving straight: {target:.1f} cm")

    initial = read_encoders(bus)
    watch = ProgressWatch()

    last_print = 0

    try:

        while True:

            distance = sensor.check()

            current = read_encoders(bus)

            travelled = distance_travelled(
                initial, current
            )

            remaining = target - travelled

            if remaining <= 0:
                break

            watch.check(travelled)

            if remaining < 10:
                speed = SLOW_SPEED
            else:
                speed = STRAIGHT_SPEED

            # Use encoder heading error to keep
            # the cart approximately straight

            heading_error = heading_change(
                initial, current
            )

            correction = max(
                -40,
                min(40, heading_error * 2.0)
            )

            left_speed = max(
                0, speed - correction
            )

            right_speed = max(
                0, speed + correction
            )

            drive(
                bus,
                left_speed,
                right_speed
            )

            now = time.monotonic()

            if now - last_print > 0.2:

                print(
                    f"Travelled: {travelled:.1f} cm | "
                    f"Remaining: {remaining:.1f} cm | "
                    f"Sonar: {distance:.1f} cm"
                )

                last_print = now

            time.sleep(SAMPLE_INTERVAL)

    finally:

        stop(bus)

    time.sleep(SETTLE_TIME)

    final = read_encoders(bus)

    actual = distance_travelled(
        initial, final
    )

    print(f"Straight movement complete: {actual:.1f} cm")

    return actual


# =========================
# CONFIRM POST DETECTION
# =========================

def confirm_post(bus, sensor):

    stop(bus)

    time.sleep(SETTLE_TIME)

    # Discard measurements collected while moving
    sensor.update()

    readings = []

    for i in range(CONFIRM_READINGS):

        distance = sensor.fresh_reading()

        print(f"Confirmation: {distance:.1f} cm")

        if not post_detected(distance):
            return None

        readings.append(distance)

    if max(readings) - min(readings) > CONFIRM_TOLERANCE:

        print("Inconsistent post measurements")

        return None

    average = sum(readings) / len(readings)

    print(f"Post confirmed at {average:.1f} cm")

    return average


# =========================
# FIND FIRST POST
# =========================

def find_first_post(bus, sensor):

    print("Looking for first post")

    distance = sensor.fresh_reading()

    if post_detected(distance):

        return

    initial = read_encoders(bus)

    start = time.monotonic()
    watch = ProgressWatch()

    try:

        while True:

            distance = sensor.check()

            if post_detected(distance):

                print("First post detected")

                return

            current = read_encoders(bus)

            angle = abs(
                heading_change(initial, current)
            )

            if angle >= 45:

                raise RuntimeError(
                    "First post not found. "
                    "Check starting alignment."
                )

            if time.monotonic() - start > SEARCH_TIMEOUT:

                raise RuntimeError(
                    "First post search timeout"
                )

            watch.check(angle)

            rotate_motors(bus, 1, SLOW_SPEED)

            time.sleep(SAMPLE_INTERVAL)

    finally:

        stop(bus)


# =========================
# CURVE UNTIL NEXT POST
# =========================

def curve_search(bus, sensor, direction):

    print(
        "Curving "
        + ("RIGHT" if direction == 1 else "LEFT")
        + " towards next post"
    )

    initial = read_encoders(bus)

    start = time.monotonic()

    watch = ProgressWatch()
    turn_watch = ProgressWatch()

    last_print = 0
    last_sequence = sensor.sequence

    try:

        while True:

            distance = sensor.check()

            current = read_encoders(bus)

            travelled = distance_travelled(
                initial, current
            )

            angle = direction * heading_change(
                initial, current
            )

            if angle >= MAX_SEARCH_ANGLE:

                raise RuntimeError(
                    "Maximum search angle reached"
                )

            if travelled >= MAX_SEARCH_TRAVEL:

                raise RuntimeError(
                    "Maximum search distance reached"
                )

            if time.monotonic() - start > SEARCH_TIMEOUT:

                raise RuntimeError(
                    "Next post search timeout"
                )

            # Only accept new ultrasonic readings.
            # Allow an initial heading change before
            # looking for the next post.

            if sensor.sequence != last_sequence:

                last_sequence = sensor.sequence

                if angle >= 10 and post_detected(distance):

                    print(
                        f"Potential next post: "
                        f"{distance:.1f} cm"
                    )

                    confirmed = confirm_post(
                        bus, sensor
                    )

                    if confirmed is not None:

                        return confirmed

                    # Resume searching if detection
                    # was not confirmed

                    watch.last_progress = time.monotonic()
                    turn_watch.last_progress = time.monotonic()

            watch.check(travelled)
            turn_watch.check(angle)

            curve_motors(bus, direction)

            now = time.monotonic()

            if now - last_print > 0.2:

                print(
                    f"Curve angle: {angle:.1f} deg | "
                    f"Travel: {travelled:.1f} cm | "
                    f"Sonar: {distance:.1f} cm"
                )

                last_print = now

            time.sleep(SAMPLE_INTERVAL)

    finally:

        stop(bus)


# =========================
# CALCULATE AVOIDANCE PATH
# =========================

def calculate_path(distance, sensor_offset):

    # Approximate distance from cart centre
    # to centre of detected post

    D = distance + sensor_offset + POST_RADIUS

    if D <= CLEARANCE:

        raise RuntimeError(
            "Insufficient clearance"
        )

    # Angle required to establish clearance

    tangent_angle = math.degrees(
        math.asin(CLEARANCE / D)
    )

    # Additional angle compensates approximately
    # for uncertainty in ultrasonic detection bearing

    extra_angle = tangent_angle + BEAM_MARGIN

    # Distance to closest point along
    # the actual commanded straight heading

    travel = D * math.cos(
        math.radians(extra_angle)
    )

    print(f"Estimated post distance: {D:.1f} cm")
    print(f"Additional angle: {extra_angle:.1f} degrees")
    print(f"Distance to apex: {travel:.1f} cm")

    return extra_angle, travel


# =========================
# MAIN STATE MACHINE
# =========================

def main():

    num_posts = int(input("Number of posts: "))

    sensor_offset = float(input(
        "Sensor to centre of cart distance (cm): "
    ))

    if num_posts < 1 or not 0 <= sensor_offset <= 50:

        print("Invalid course parameters")

        return

    post_number = 1

    # First post passed on right
    # +1 = right, -1 = left

    side = 1

    state = State.FIND_FIRST

    post_distance = None
    extra_angle = None
    apex_distance = None

    with SMBus(1) as bus:

        try:

            stop(bus)

            with serial.Serial(
                ARDUINO_PORT,
                BAUD_RATE,
                timeout=0
            ) as arduino:

                time.sleep(2)

                print("\nCURVED SLALOM READY")
                print(f"Posts: {num_posts}")
                print(f"Clearance: {CLEARANCE} cm")
                print(f"Detection range: {MAX_POST_DISTANCE} cm")
                print("Press Ctrl+C to stop")

                input("\nPress Enter to start...")

                arduino.reset_input_buffer()

                sensor = Ultrasonic(arduino)

                sensor.fresh_reading(timeout=2.0)

                while True:

                    print("\n------------------------")
                    print(f"POST {post_number}/{num_posts}")
                    print(f"STATE: {state.name}")
                    print("------------------------")

                    # -------------------------
                    # FIND FIRST POST
                    # -------------------------

                    if state == State.FIND_FIRST:

                        find_first_post(bus, sensor)

                        state = State.CONFIRM

                    # -------------------------
                    # CONFIRM DETECTION
                    # -------------------------

                    elif state == State.CONFIRM:

                        post_distance = confirm_post(
                            bus, sensor
                        )

                        if post_distance is None:

                            raise RuntimeError(
                                "First post not confirmed"
                            )

                        state = State.OFFSET

                    # -------------------------
                    # TURN PAST POST BEARING
                    # -------------------------

                    elif state == State.OFFSET:

                        extra_angle, apex_distance = (
                            calculate_path(
                                post_distance,
                                sensor_offset
                            )
                        )

                        rotate(
                            bus,
                            sensor,
                            side,
                            extra_angle
                        )

                        state = State.STRAIGHT

                    # -------------------------
                    # DRIVE TO POST APEX
                    # -------------------------

                    elif state == State.STRAIGHT:

                        drive_distance(
                            bus,
                            sensor,
                            apex_distance
                        )

                        print("APEX REACHED")

                        if post_number == num_posts:

                            state = State.FINISH

                        else:

                            state = State.CURVE_SEARCH

                    # -------------------------
                    # CURVE TOWARDS NEXT POST
                    # -------------------------

                    elif state == State.CURVE_SEARCH:

                        post_distance = curve_search(
                            bus,
                            sensor,
                            -side
                        )

                        state = State.NEXT_POST

                    # -------------------------
                    # ALTERNATE PASSING SIDE
                    # -------------------------

                    elif state == State.NEXT_POST:

                        post_number += 1

                        side *= -1

                        state = State.OFFSET

                    # -------------------------
                    # FINISH COURSE
                    # -------------------------

                    elif state == State.FINISH:

                        drive_distance(
                            bus,
                            sensor,
                            FINISH_DISTANCE
                        )

                        print("\nSLALOM COMPLETE")

                        break

        except KeyboardInterrupt:

            print("\nMANUAL STOP")

        except (RuntimeError, ValueError, OSError) as error:

            print("\nERROR:", error)

        finally:

            stop(bus)

            print("Motors stopped")


if __name__ == "__main__":
    main()