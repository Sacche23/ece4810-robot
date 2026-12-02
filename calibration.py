import time
import math
import struct
import serial
from smbus2 import SMBus

# Arduino connection
ARDUINO_PORT = "/dev/ttyACM0"
BAUD_RATE = 115200

# Motor controller
MOTOR_ADDRESS = 0x26
SPEED_REGISTER = 0x06

# Use the same speeds as the slalom program
MOTOR_SPEED = 100
TURN_SPEED = 100

# Safety settings
DATA_TIMEOUT = 0.5
STOP_DISTANCE = 50.0

results = {}


# -------------------------
# Motor functions
# -------------------------

def set_motors(bus, speeds):
    data = []

    for speed in speeds:
        data.extend(struct.pack(">h", int(speed)))

    bus.write_i2c_block_data(
        MOTOR_ADDRESS,
        SPEED_REGISTER,
        data
    )


def stop(bus):
    set_motors(bus, (0, 0, 0, 0))


def forward(bus):
    set_motors(bus, (MOTOR_SPEED,) * 4)


# -------------------------
# Sensor functions
# -------------------------

def read_sensor(arduino):

    start = time.monotonic()

    while time.monotonic() - start < DATA_TIMEOUT:

        raw = arduino.readline()

        if not raw:
            continue

        message = raw.decode(
            "ascii", errors="replace"
        ).strip()

        parts = message.split(",")

        if len(parts) != 4 or parts[0] != "D":
            continue

        if parts[3].strip() != "OK":
            raise RuntimeError("Sensor error: " + message)

        distance = float(parts[2])

        if not math.isfinite(distance) or distance <= 0:
            raise RuntimeError("Invalid distance")

        return distance

    raise RuntimeError("Sensor timeout")


# -------------------------
# Test 1: Motor positions
# -------------------------

def test_motors(bus):

    print("\nMOTOR IDENTIFICATION")
    print("Raise all four wheels off the ground.")

    left = []
    right = []

    for motor in range(4):

        input(f"\nPress Enter to test motor {motor}")

        speeds = [0, 0, 0, 0]
        speeds[motor] = MOTOR_SPEED

        try:
            set_motors(bus, speeds)
            time.sleep(1)

        finally:
            stop(bus)

        position = input(
            "Wheel position (FL/FR/RL/RR): "
        ).strip().upper()

        if position in ("FL", "RL"):
            left.append(motor)

        elif position in ("FR", "RR"):
            right.append(motor)

        else:
            print("Invalid position. Repeat this test.")
            return

        direction = input(
            "Did wheel rotate forward? (y/n): "
        )

        results[f"MOTOR_{motor}"] = (
            position, direction
        )

    if len(left) != 2 or len(right) != 2:
        print("Invalid motor arrangement")
        return

    results["LEFT_MOTORS"] = tuple(left)
    results["RIGHT_MOTORS"] = tuple(right)

    print("Left motors:", left)
    print("Right motors:", right)


# -------------------------
# Test 2: Forward speed
# -------------------------

def test_forward(bus, arduino):

    print("\nFORWARD SPEED TEST")
    print("Place a post approximately 150 cm ahead.")
    print("Mark the initial position of the cart.")

    duration = 3.0

    input("Press Enter to start...")

    arduino.reset_input_buffer()

    initial = read_sensor(arduino)

    print(f"Initial sensor distance: {initial:.1f} cm")

    if initial <= STOP_DISTANCE:
        print("Object too close")
        return

    elapsed = 0.0

    try:

        forward(bus)
        start = time.monotonic()

        while time.monotonic() - start < duration:

            distance = read_sensor(arduino)

            print(f"Distance: {distance:.1f} cm")

            if distance <= STOP_DISTANCE:
                print("Stopping threshold reached")
                break

        elapsed = time.monotonic() - start

    finally:
        stop(bus)

    time.sleep(0.5)

    arduino.reset_input_buffer()
    final = read_sensor(arduino)

    measured = float(input(
        "Actual distance travelled (cm): "
    ))

    speed = measured / elapsed
    sensor_displacement = initial - final

    results["DRIVE_CM_PER_SECOND"] = speed

    print(f"Drive time: {elapsed:.3f} s")
    print(f"Physical displacement: {measured:.2f} cm")
    print(f"Sensor displacement: {sensor_displacement:.2f} cm")
    print(f"Actual speed: {speed:.2f} cm/s")


# -------------------------
# Test 3: Turning speed
# -------------------------

def test_turn(bus):

    print("\nTURNING SPEED TEST")

    if "LEFT_MOTORS" not in results:
        print("Complete motor identification first.")
        return

    print("Place the cart in a clear area.")
    print("Mark its initial heading on the floor.")

    direction = input(
        "Turn left or right? (L/R): "
    ).strip().upper()

    if direction not in ("L", "R"):
        print("Invalid direction")
        return

    sign = 1 if direction == "R" else -1

    duration = float(input(
        "Turn duration in seconds (0.2-2): "
    ))

    if not 0.2 <= duration <= 2:
        print("Invalid duration")
        return

    speeds = [0, 0, 0, 0]

    for motor in results["LEFT_MOTORS"]:
        speeds[motor] = TURN_SPEED * sign

    for motor in results["RIGHT_MOTORS"]:
        speeds[motor] = -TURN_SPEED * sign

    input("Press Enter to start turning...")

    try:
        set_motors(bus, speeds)
        start = time.monotonic()

        time.sleep(duration)

        elapsed = time.monotonic() - start

    finally:
        stop(bus)

    angle = abs(float(input(
        "Actual angle rotated (degrees): "
    )))

    if angle == 0:
        print("No rotation detected")
        return

    angular_speed = angle / elapsed
    turn_90_time = 90 / angular_speed

    results[f"TURN_90_TIME_{direction}"] = turn_90_time

    print(f"Actual rotation: {angle:.2f} degrees")
    print(f"Angular speed: {angular_speed:.2f} deg/s")
    print(f"Estimated 90-degree turn: {turn_90_time:.3f} s")


# -------------------------
# Test 4: Cart dimensions
# -------------------------

def test_dimensions():

    print("\nCOURSE DIMENSIONS")

    width = float(input("Cart width (cm): "))
    length = float(input("Cart length (cm): "))
    diameter = float(input("Post diameter (cm): "))

    clearance = float(input(
        "Desired additional clearance (cm): "
    ))

    # Minimum offset when driving parallel
    # to the line of posts

    minimum_offset = (
        width / 2
        + diameter / 2
        + clearance
    )

    # More conservative offset allowing for
    # rotation about the cart centre

    turning_offset = (
        math.hypot(width / 2, length / 2)
        + diameter / 2
        + clearance
    )

    results["CART_WIDTH"] = width
    results["CART_LENGTH"] = length
    results["POST_DIAMETER"] = diameter
    results["LATERAL_OFFSET"] = turning_offset

    print(f"Minimum straight offset: {minimum_offset:.2f} cm")
    print(f"Conservative turning offset: {turning_offset:.2f} cm")


# -------------------------
# Test 5: Approach distance
# -------------------------

def test_approach(bus, arduino):

    print("\nAPPROACH AND STOPPING TEST")
    print("Place the cart 100 cm from a post.")

    target = 60.0
    max_time = 15.0

    input("Press Enter to start...")

    arduino.reset_input_buffer()

    initial = read_sensor(arduino)

    print(f"Initial distance: {initial:.1f} cm")

    if initial <= target:
        print("Starting distance too short")
        return

    start = time.monotonic()
    trigger_distance = None

    try:

        while time.monotonic() - start < max_time:

            distance = read_sensor(arduino)

            print(f"Distance: {distance:.1f} cm")

            if distance <= target:
                trigger_distance = distance
                break

            forward(bus)

    finally:
        stop(bus)

    if trigger_distance is None:
        print("Approach timed out")
        return

    time.sleep(0.5)

    arduino.reset_input_buffer()

    final = read_sensor(arduino)

    physical = float(input(
        "Actual sensor-to-post distance (cm): "
    ))

    overshoot = max(0, target - physical)

    results["APPROACH_TRIGGER"] = target
    results["APPROACH_FINAL_DISTANCE"] = physical
    results["APPROACH_SENSOR_DISTANCE"] = final
    results["STOPPING_OVERSHOOT"] = overshoot

    print(f"Target: {target:.2f} cm")
    print(f"Stop triggered at: {trigger_distance:.2f} cm")
    print(f"Final sensor reading: {final:.2f} cm")
    print(f"Physical distance: {physical:.2f} cm")
    print(f"Total overshoot: {overshoot:.2f} cm")


# -------------------------
# Test 6: Sensor accuracy
# -------------------------

def test_sensor(arduino):

    print("\nULTRASONIC SENSOR ACCURACY")

    for target in (150, 125, 100, 75, 60, 50):

        input(
            f"\nPlace object at {target} cm "
            "and press Enter..."
        )

        arduino.reset_input_buffer()

        readings = []

        for i in range(10):

            try:
                distance = read_sensor(arduino)
                readings.append(distance)
                print(f"Reading {i + 1}: {distance:.1f}")

            except RuntimeError as error:
                print(error)

        if not readings:
            print("No valid readings")
            results[f"SENSOR_{target}CM"] = "FAILED"
            continue

        average = sum(readings) / len(readings)
        error = average - target

        results[f"SENSOR_{target}CM"] = {
            "average": round(average, 2),
            "minimum": min(readings),
            "maximum": max(readings),
            "error": round(error, 2),
            "valid": len(readings)
        }

        print(f"Average: {average:.2f} cm")
        print(f"Error: {error:+.2f} cm")


# -------------------------
# Save results
# -------------------------

def save_results():

    print("\nCALIBRATION RESULTS")

    with open("calibration_results.txt", "w") as file:

        for key, value in results.items():

            line = f"{key} = {value}"

            print(line)
            file.write(line + "\n")

    print("\nSaved to calibration_results.txt")


# -------------------------
# Main menu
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

                while True:

                    print("\n--------------------------")
                    print("CART CALIBRATION")
                    print("--------------------------")
                    print("1. Identify motor positions")
                    print("2. Measure forward speed")
                    print("3. Measure turning speed")
                    print("4. Measure cart dimensions")
                    print("5. Test approach and stopping")
                    print("6. Test ultrasonic accuracy")
                    print("7. Enter number of posts")
                    print("8. Save results")
                    print("0. Exit")

                    choice = input("Select test: ")

                    try:

                        if choice == "1":
                            test_motors(bus)

                        elif choice == "2":
                            test_forward(bus, arduino)

                        elif choice == "3":
                            test_turn(bus)

                        elif choice == "4":
                            test_dimensions()

                        elif choice == "5":
                            test_approach(bus, arduino)

                        elif choice == "6":
                            test_sensor(arduino)

                        elif choice == "7":
                            results["NUM_POSTS"] = int(
                                input("Number of posts: ")
                            )

                        elif choice == "8":
                            save_results()

                        elif choice == "0":
                            break

                        else:
                            print("Invalid selection")

                    except (RuntimeError, ValueError) as error:
                        print("Test failed:", error)

                    finally:
                        stop(bus)

        except KeyboardInterrupt:
            print("\nManual stop")

        finally:
            stop(bus)
            save_results()
            print("Motors stopped")


if __name__ == "__main__":
    main()