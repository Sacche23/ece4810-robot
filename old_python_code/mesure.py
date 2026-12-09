import serial
import time

ARDUINO_PORT = "/dev/ttyACM0"
BAUD_RATE = 115200

with serial.Serial(
    ARDUINO_PORT,
    BAUD_RATE,
    timeout=1
) as arduino:

    time.sleep(2)
    arduino.reset_input_buffer()

    print("Reading ultrasonic sensor...")
    print("Press Ctrl+C to stop")

    try:
        while True:

            raw = arduino.readline()

            if raw:
                message = raw.decode(
                    "ascii", errors="replace"
                ).strip()

                print(message)

    except KeyboardInterrupt:
        print("\nSensor test stopped")