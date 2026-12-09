import time
import struct
from smbus2 import SMBus

MOTOR_ADDRESS = 0x26
SPEED_REGISTER = 0x06

TURN_SPEED = 300
TURN_TIME = 1.0

COUNTS_PER_CM = (223.00, 223.59, 220.65, 220.24)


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


with SMBus(1) as bus:

    try:
        stop(bus)

        input("Mark initial heading. Press Enter to turn...")

        initial = read_encoders(bus)

        start = time.monotonic()

        set_motors(bus, (
            TURN_SPEED,
            TURN_SPEED,
            -TURN_SPEED,
            -TURN_SPEED
        ))

        while time.monotonic() - start < TURN_TIME:

            current = read_encoders(bus)

            delta = [
                current[i] - initial[i]
                for i in range(4)
            ]

            print("Encoder counts:", delta)

            time.sleep(0.05)

        stop(bus)
        time.sleep(0.5)

        final = read_encoders(bus)

        delta = [
            final[i] - initial[i]
            for i in range(4)
        ]

        distances = [
            delta[i] / COUNTS_PER_CM[i]
            for i in range(4)
        ]

        left = (distances[0] + distances[1]) / 2
        right = (distances[2] + distances[3]) / 2

        print("\nFINAL RESULTS")
        print("Encoder displacement:", delta)
        print("Wheel distances (cm):", distances)
        print(f"Left displacement: {left:.2f} cm")
        print(f"Right displacement: {right:.2f} cm")

        angle = abs(float(input(
            "Actual rotation angle (degrees): "
        )))

        if angle > 0:

            effective_width = (
                abs(left - right)
                / (angle * 3.14159265 / 180)
            )

            print(f"Effective track width: {effective_width:.2f} cm")

            for i in range(4):

                counts_90 = abs(delta[i]) * 90 / angle

                print(
                    f"Motor {i} counts per 90 degrees: "
                    f"{counts_90:.2f}"
                )

    except KeyboardInterrupt:
        print("Manual stop")

    finally:
        stop(bus)
        print("Motors stopped")