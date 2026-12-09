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
MOTOR_SPEED = 10
STOP_DISTANCE = 50.0
DATA_TIMEOUT = 0.5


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

                input("Press Enter to start...")

                arduino.reset_input_buffer()
                last_data = time.monotonic()

                while True:

                    if time.monotonic() - last_data > DATA_TIMEOUT:
                        print("Sensor timeout")
                        break

                    raw = arduino.readline()

                    if not raw:
                        continue

                    message = raw.decode(
                        "ascii", errors="replace"
                    ).strip()

                    if not message.startswith("D,"):
                        print("Sensor error:", message)
                        break

                    try:
                        parts = message.split(",")

                        distance = float(parts[2])
                        status = parts[3].strip()

                        if status != "OK":
                            print("Sensor error:", status)
                            break

                    except (ValueError, IndexError):
                        print("Invalid reading")
                        break

                    if not (0 < distance < float("inf")):
                        print("Invalid reading")
                        break

                    last_data = time.monotonic()

                    print(f"Distance: {distance:.1f} cm")

                    if distance <= STOP_DISTANCE:
                        print("OBJECT REACHED")
                        break

                    forward(bus)

        except KeyboardInterrupt:
            print("\nManual stop")

        finally:
            stop(bus)
            print("Motors stopped")


if __name__ == "__main__":
    main()