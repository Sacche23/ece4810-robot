import sys
import time
import signal
import serial
from demo import set_motor_parameter, control_speed, control_pwm

# ---------------- Motor layer ----------------
LEFT  = [0, 1]          # M1 (top left), M2 (bottom left)
RIGHT = [2, 3]          # M3 (top right), M4 (bottom right)
SIGN  = [1, 1, 1, 1]    # set -1 for any motor where positive = backward  <-- VERIFY

CRUISE = 150            # forward speed; start low

def drive(left, right):
    cmds = [0, 0, 0, 0]
    for i in LEFT:
        cmds[i] = SIGN[i] * left
    for i in RIGHT:
        cmds[i] = SIGN[i] * right
    control_speed(*cmds)

def stop():
    control_pwm(0, 0, 0, 0)
    control_speed(0, 0, 0, 0)

# ---------------- Settings ----------------
PORT = "/dev/ttyACM0"
BAUD = 115200
MAX_RUN_S = 10.0         # safety: never drive longer than this per run
SENSOR_TIMEOUT_S = 1.0   # safety: stop if the sensor goes silent this long

def main():
    # Make "systemctl stop" behave like Ctrl+C so the finally block runs.
    signal.signal(signal.SIGTERM, lambda signum, frame: sys.exit(0))

    set_motor_parameter()
    stop()

    ser = serial.Serial(PORT, BAUD, timeout=0.2)
    time.sleep(3)               # Uno reboots when the port opens; let it finish
    ser.reset_input_buffer()    # discard that boot-up START

    state = "IDLE"
    t_start = 0.0
    last_data = 0.0

    try:
        while True:
            line = ser.readline().decode("ascii", errors="ignore").strip()
            now = time.time()

            # Reset button pressed -> Arduino announces START
            if line == "START":
                state = "DRIVING"
                t_start = now
                last_data = now
                print("START received: driving")

            if state == "DRIVING":
                parts = line.split(",")
                if parts[0] in ("D", "E"):
                    last_data = now

                if parts[0] == "D" and len(parts) == 4 and parts[3] == "NEAR":
                    stop()
                    state = "IDLE"
                    print("Reached ~50 cm: stopped. Press Arduino reset to run again.")
                elif now - t_start > MAX_RUN_S:
                    stop()
                    state = "IDLE"
                    print("Safety: max run time hit")
                elif now - last_data > SENSOR_TIMEOUT_S:
                    stop()
                    state = "IDLE"
                    print("Safety: sensor silent")
                else:
                    drive(CRUISE, CRUISE)   # re-sent every pass as a heartbeat
    finally:
        stop()   # runs on Ctrl+C, crashes, and service stop

if __name__ == "__main__":
    main()