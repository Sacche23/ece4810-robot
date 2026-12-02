import time
import struct
from smbus2 import SMBus

MOTOR_ADDRESS = 0x26
SPEED_REGISTER = 0x06

MOTOR_SPEED = 300
DRIVE_TIME = 2.0
SAMPLE_INTERVAL = 0.1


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


def read_encoder_pulses(bus):

    pulses = []

    for motor in range(4):

        data = bus.read_i2c_block_data(
            MOTOR_ADDRESS, 0x10 + motor, 2
        )

        pulse = struct.unpack(
            ">h", bytes(data)
        )[0]

        pulses.append(pulse)

    return pulses


def main():

    with SMBus(1) as bus:

        try:

            stop(bus)

            print("DRIVE AND ODOMETRY TEST")
            print(f"Motor speed: {MOTOR_SPEED}")
            print(f"Drive duration: {DRIVE_TIME}s")

            input("Press Enter to start...")

            initial = read_encoders(bus)

            print("Initial encoders:", initial)

            start = time.monotonic()

            forward(bus)

            while time.monotonic() - start < DRIVE_TIME:

                elapsed = time.monotonic() - start

                counts = read_encoders(bus)
                pulses = read_encoder_pulses(bus)

                delta = [
                    counts[i] - initial[i]
                    for i in range(4)
                ]

                print(
                    f"Time: {elapsed:.2f}s | "
                    f"Counts: {delta} | "
                    f"Pulses: {pulses}"
                )

                time.sleep(SAMPLE_INTERVAL)

            stop(bus)

            elapsed = time.monotonic() - start

            time.sleep(0.5)

            final = read_encoders(bus)

            delta = [
                final[i] - initial[i]
                for i in range(4)
            ]

            print("\nFINAL RESULTS")
            print(f"Drive time: {elapsed:.3f}s")
            print("Initial encoders:", initial)
            print("Final encoders:", final)
            print("Encoder displacement:", delta)

            print("FL:", delta[0])
            print("RL:", delta[1])
            print("FR:", delta[2])
            print("RR:", delta[3])

            print("Left average:", (delta[0] + delta[1]) / 2)
            print("Right average:", (delta[2] + delta[3]) / 2)

            distance = float(input(
                "\nActual distance travelled (cm): "
            ))

            print(f"Actual speed: {distance / elapsed:.2f} cm/s")

            for i in range(4):

                if delta[i] != 0:
                    print(
                        f"Motor {i} counts/cm: "
                        f"{abs(delta[i]) / distance:.2f}"
                        if distance > 0 else
                        f"Motor {i}: no displacement calibration"
                    )
                else:
                    print(f"Motor {i}: No encoder feedback")

        except KeyboardInterrupt:
            print("\nManual stop")

        finally:
            stop(bus)
            print("Motors stopped")


if __name__ == "__main__":
    main()