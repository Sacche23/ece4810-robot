
import serial
import time

arduino = serial.Serial(
    "/dev/ttyACM0",
    115200,
    timeout=1
)

time.sleep(2)

print("Connected to Arduino")
print("Press Ctrl+C to stop")

try:
    while True:
        message = arduino.readline().decode(
            "utf-8", errors="replace"
        ).strip()

        if message:
            print("Received:", message)

except KeyboardInterrupt:
    print("\nCommunication stopped")

finally:
    arduino.close()
