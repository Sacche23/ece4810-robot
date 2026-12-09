#!/usr/bin/env python3
"""
First version of slalom.py. The newest version is always slalom.py

Servo-scanning slalom around four posts, then back to the start line.

    python3 slalom.py scan    # sweep only, motors off: test the servo + post detection
    python3 slalom.py run     # the full course

Coordinates (all in cm / degrees):
    x = forward from the start line       y = to the RIGHT of the start heading
    heading and bearing: + = turned / looking to the right
"""
import math
import signal
import struct
import sys
import time

import serial
from smbus2 import SMBus

# =========================================================
# HARDWARE
# =========================================================
ARDUINO_PORT = "/dev/ttyACM0"
BAUD = 115200
MOTOR_ADDR = 0x26
SPEED_REG = 0x06

# Your measured calibration (from the earlier draft)
COUNTS_PER_CM = (40.00, 40.59, 40.65, 40.24)
COUNTS_PER_90 = (1100.30, 1100.10, 1100.40, 1100.20)

# Speeds (board units). Start slow while debugging.
DRIVE_SPEED = 300
TURN_SPEED = 150
SLOW_SPEED = 100

# =========================================================
# GEOMETRY  --  MEASURE THE ROBOT ITEMS WITH A RULER
# =========================================================
POST_SPACING = 100.0      # centre-to-centre, posts in a straight line
POST_RADIUS = 5.5         # poles are 8 or 11 cm across; use the larger
ROBOT_HALF_WIDTH = 12.0   # MEASURE: centre line to the outside of a wheel
ROBOT_RADIUS = 18.0       # MEASURE: robot centre to its farthest corner
SENSOR_FWD = 10.0         # MEASURE: robot centre to the servo pivot, forward
MARGIN = 8.0              # extra safety gap 

LATERAL = POST_RADIUS + ROBOT_HALF_WIDTH + MARGIN   # lane offset from a post's centre
ENTRY_DIST = 30.0         # lane starts this far BEFORE a post (we also scan the next post from here)
EXIT_DIST = 30.0          # lane ends this far AFTER a post

# =========================================================
# SCANNING
# =========================================================
SERVO_LIMIT = 80          # must match ANGLE_LIMIT in the Arduino sketch
SWEEP_STEP = 5            # degrees between readings
FIRST_SWEEP_HALF = 45     # first post: sweep +/- this around straight ahead
NEXT_SWEEP_HALF = 15      # later posts: sweep +/- this around where we EXPECT the post
MIN_SCAN_RANGE = 55.0     # sonar is unreliable closer than this
MAX_SCAN_RANGE = 200.0    # first post must be nearer than this
RANGE_TOL = 30.0          # later posts: accept +/- this around the expected distance
CLUSTER_TOL = 6.0         # readings within this of the closest one belong to the post
MAX_CLUSTER_DEG = 30      # wider than this is probably a wall, not a post
SCAN_TRIES = 2

# =========================================================
# SAFETY
# =========================================================
MOVE_TIMEOUT = 30.0
STALL_TIMEOUT = 1.5
SETTLE = 0.3
MAX_LEG = 150.0          # longest single drive before re-aiming (cm)
SAMPLE = 0.03


# =========================================================
# MOTORS AND ENCODERS (from your draft)
# =========================================================
def set_motors(bus, speeds):
    data = []
    for s in speeds:
        data.extend(struct.pack(">h", int(s)))
    bus.write_i2c_block_data(MOTOR_ADDR, SPEED_REG, data)


def stop(bus):
    set_motors(bus, (0, 0, 0, 0))


def drive(bus, left, right):
    set_motors(bus, (left, left, right, right))


def read_encoders(bus):
    counts = []
    for motor in range(4):
        reg = 0x20 + 2 * motor
        high = bus.read_i2c_block_data(MOTOR_ADDR, reg, 2)
        low = bus.read_i2c_block_data(MOTOR_ADDR, reg + 1, 2)
        counts.append(struct.unpack(">i", bytes(high + low))[0])
    return counts


def encoder_delta(a, b):
    return [((b[i] - a[i] + 2**31) % 2**32) - 2**31 for i in range(4)]


def distance_travelled(a, b):
    """Average distance moved in cm (negative = reversed)."""
    d = encoder_delta(a, b)
    return sum(d[i] / COUNTS_PER_CM[i] for i in range(4)) / 4.0


def heading_change(a, b):
    """Degrees turned since `a` (+ = right)."""
    d = encoder_delta(a, b)
    signs = (1, 1, -1, -1)
    return sum(signs[i] * d[i] * 90.0 / COUNTS_PER_90[i] for i in range(4)) / 4.0


# =========================================================
# POSE: where the robot thinks it is (dead reckoning)
# =========================================================
class Pose:
    def __init__(self):
        self.x = 0.0
        self.y = 0.0
        self.h = 0.0


def wrap(angle):
    """Wrap an angle into -180..+180 so we always turn the short way."""
    return (angle + 180.0) % 360.0 - 180.0


class Watchdog:
    """Aborts a movement that takes too long or stops making progress."""
    def __init__(self):
        self.start = self.last = time.monotonic()
        self.best = 0.0

    def check(self, progress):
        now = time.monotonic()
        if now - self.start > MOVE_TIMEOUT:
            raise RuntimeError("Movement timeout")
        if progress > self.best + 0.2:
            self.best = progress
            self.last = now
        if now - self.last > STALL_TIMEOUT:
            raise RuntimeError("Motors stalled")


# =========================================================
# MOVES: rotate in place, drive straight, go to a point
# =========================================================
def turn_by(bus, pose, angle):
    """Rotate in place by `angle` degrees (+ = right)."""
    if abs(angle) < 1.0:
        return
    direction = 1 if angle > 0 else -1
    target = abs(angle)
    start = read_encoders(bus)
    watch = Watchdog()
    try:
        while True:
            turned = direction * heading_change(start, read_encoders(bus))
            remaining = target - turned
            if remaining <= 0:
                break
            watch.check(turned)
            speed = SLOW_SPEED if remaining < 8 else TURN_SPEED
            drive(bus, direction * speed, -direction * speed)
            time.sleep(SAMPLE)
    finally:
        stop(bus)
    time.sleep(SETTLE)
    actual = heading_change(start, read_encoders(bus))
    pose.h += actual
    print(f"  turned {actual:+.1f} deg (asked {angle:+.1f})")


def drive_straight(bus, pose, cm):
    """Drive `cm` forward (negative = reverse), steering to hold a straight line."""
    if abs(cm) < 1.0:
        return
    sign = 1 if cm > 0 else -1
    target = abs(cm)
    start = read_encoders(bus)
    watch = Watchdog()
    try:
        while True:
            now = read_encoders(bus)
            done = sign * distance_travelled(start, now)
            remaining = target - done
            if remaining <= 0:
                break
            watch.check(done)
            speed = sign * (SLOW_SPEED if remaining < 10 else DRIVE_SPEED)
            fix = max(-40, min(40, 2.0 * heading_change(start, now)))
            drive(bus, speed - fix, speed + fix)
            time.sleep(SAMPLE)
    finally:
        stop(bus)
    time.sleep(SETTLE)
    end = read_encoders(bus)
    actual = distance_travelled(start, end)
    drift = heading_change(start, end)
    mid = math.radians(pose.h + drift / 2)
    pose.x += actual * math.cos(mid)
    pose.y += actual * math.sin(mid)
    pose.h += drift
    print(f"  drove {actual:+.1f} cm (asked {cm:+.1f}); now ({pose.x:.0f}, {pose.y:.0f}) h={pose.h:.0f}")


def go_to(bus, pose, x, y):
    """Get to (x, y): aim, drive at most MAX_LEG, then re-aim from the new pose, repeat.

    Re-aiming matters: a turn is rarely exact, and a 2 degree error becomes a
    16 cm sideways error after 4.5 m. Like a sailor re-checking the compass.
    """
    print(f"  go to ({x:.0f}, {y:.0f})")
    for _ in range(10):
        dx, dy = x - pose.x, y - pose.y
        dist = math.hypot(dx, dy)
        if dist < 2.0:
            return
        error = wrap(math.degrees(math.atan2(dy, dx)) - pose.h)
        if abs(error) >= 1.0:
            turn_by(bus, pose, error)
        else:
            drive_straight(bus, pose, min(dist, MAX_LEG))


# =========================================================
# SCANNER: talks to the Arduino
# =========================================================
class Scanner:
    def __init__(self, port):
        self.ser = serial.Serial(port, BAUD, timeout=2)
        time.sleep(2.5)                 # opening the port resets the Uno
        self.ser.reset_input_buffer()
        self.look(0)                    # also proves the link works

    def look(self, angle):
        """Point the servo at `angle` (+ = right); return one distance in cm or None."""
        self.ser.write(f"P,{int(round(angle))}\n".encode("ascii"))
        for _ in range(5):
            line = self.ser.readline().decode("ascii", errors="ignore").strip()
            if not line:
                raise RuntimeError("Arduino did not answer")
            parts = line.split(",")
            if parts[0] == "R" and len(parts) == 3:
                return None if parts[2] == "NONE" else float(parts[2])
        raise RuntimeError("No valid reply from Arduino")


def sweep(scanner, centre, half):
    """Step the servo from centre-half to centre+half, one reading per step."""
    lo = max(-SERVO_LIMIT, int(round(centre - half)))
    hi = min(SERVO_LIMIT, int(round(centre + half)))
    readings = []
    for angle in range(lo, hi + 1, SWEEP_STEP):
        d = scanner.look(angle)
        text = "  --" if d is None else f"{d:6.1f} cm"
        print(f"    {angle:+4d} deg  {text}")
        readings.append((angle, d))
    scanner.look(0)
    return readings


def find_post(readings, d_lo, d_hi):
    """Return (distance_cm, bearing_deg) of the post in a sweep, or None."""
    FAR = 1e9
    raw = [d if (d is not None and d_lo <= d <= d_hi) else FAR for _, d in readings]
    smooth = []                                  # 3-point median: ignores a lone wild reading
    for i in range(len(raw)):
        window = sorted(raw[max(0, i - 1): i + 2])
        smooth.append(window[len(window) // 2])
    if not smooth or min(smooth) >= FAR:
        return None
    best = min(smooth)
    cluster = [i for i, d in enumerate(smooth) if d <= best + CLUSTER_TOL]
    angles = [readings[i][0] for i in cluster]
    if max(angles) - min(angles) > MAX_CLUSTER_DEG:
        return None                              # too wide to be a post
    return best, sum(angles) / len(angles)


def post_position(pose, dist, bearing):
    """Turn (distance, bearing) seen from the robot into the post centre in world x, y."""
    r = dist + POST_RADIUS                       # sonar sees the near surface; we want the centre
    b = math.radians(bearing)
    fwd = SENSOR_FWD + r * math.cos(b)
    right = r * math.sin(b)
    h = math.radians(pose.h)
    return (pose.x + fwd * math.cos(h) - right * math.sin(h),
            pose.y + fwd * math.sin(h) + right * math.cos(h))


def expected_view(pose, ex, ey):
    """Where (distance, bearing) should a post at world (ex, ey) appear from here?"""
    h = math.radians(pose.h)
    dx, dy = ex - pose.x, ey - pose.y
    fwd = dx * math.cos(h) + dy * math.sin(h) - SENSOR_FWD
    right = -dx * math.sin(h) + dy * math.cos(h)
    return math.hypot(fwd, right) - POST_RADIUS, math.degrees(math.atan2(right, fwd))


def locate_post(scanner, pose, expected=None):
    """Sweep and return the post's world (x, y). `expected` = rough (x, y) if known."""
    if expected is None:
        centre, half = 0.0, FIRST_SWEEP_HALF
        d_lo, d_hi = MIN_SCAN_RANGE, MAX_SCAN_RANGE
    else:
        dist, centre = expected_view(pose, *expected)
        half = NEXT_SWEEP_HALF
        d_lo, d_hi = max(MIN_SCAN_RANGE, dist - RANGE_TOL), dist + RANGE_TOL
        print(f"  expecting a post near {dist:.0f} cm, bearing {centre:+.0f} deg")
    for _ in range(SCAN_TRIES):
        found = find_post(sweep(scanner, centre, half), d_lo, d_hi)
        if found:
            dist, bearing = found
            x, y = post_position(pose, dist, bearing)
            print(f"  POST at {dist:.0f} cm, bearing {bearing:+.0f} deg -> world ({x:.0f}, {y:.0f})")
            return x, y
        print("  nothing found, rescanning")
    raise RuntimeError("Post not found")


# =========================================================
# THE COURSE
# =========================================================
def check_geometry():
    """Check the robot fits: spinning at lane ends, and on the diagonal between lanes."""
    # Post k at (0, 0), post k+1 at (SPACING, 0). Diagonal from lane end to next lane start.
    x0, y0 = EXIT_DIST, LATERAL
    x1, y1 = POST_SPACING - ENTRY_DIST, -LATERAL
    closest = min(
        math.hypot(x0 + t / 50 * (x1 - x0) - px, y0 + t / 50 * (y1 - y0))
        for t in range(51) for px in (0.0, POST_SPACING))
    gap = closest - ROBOT_RADIUS - POST_RADIUS
    angle = math.degrees(math.atan2(2 * LATERAL, x1 - x0))
    print(f"Lane offset {LATERAL:.1f} cm; diagonal between lanes is {angle:.0f} deg; "
          f"closest approach leaves {gap:.1f} cm of clearance")
    if gap < 3:
        raise RuntimeError("Robot too close to the posts on the diagonal: increase ENTRY/EXIT_DIST or re-measure")


def run(bus, scanner, num_posts):
    pose = Pose()
    side = 1            # +1: robot passes on the post's right (+y side); alternates each post
    print("\nPOST 1: scanning from the start line")
    posts = [locate_post(scanner, pose)]

    for k in range(num_posts):
        px, py = posts[k]
        lane = py + side * LATERAL
        print(f"\nPOST {k + 1}/{num_posts}: lane y = {lane:.0f} on the {'right' if side > 0 else 'left'}")
        go_to(bus, pose, px - ENTRY_DIST, lane)         # lane start (a diagonal from the last lane)
        turn_by(bus, pose, wrap(0.0 - pose.h))          # face along the line of posts
        if k + 1 < num_posts:                           # from here the next post is >1 m away: accurate
            posts.append(locate_post(scanner, pose, expected=(px + POST_SPACING, py)))
        go_to(bus, pose, px + EXIT_DIST, lane)          # drive past the post
        side = -side

    print("\nRETURN to the start line")
    # Stay on the side we finished on, and keep clear of the OUTERMOST post on that side.
    ys = [py for _, py in posts]
    if pose.y >= sum(ys) / len(ys):
        lane = max(pose.y, max(ys) + LATERAL)
    else:
        lane = min(pose.y, min(ys) - LATERAL)
    go_to(bus, pose, 0.0, lane)
    print(f"\nDONE. Estimated position ({pose.x:.0f}, {pose.y:.0f})")


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else "scan"
    # A dropped SSH session or `kill` should still reach the `finally` below.
    signal.signal(signal.SIGHUP, lambda s, f: sys.exit(0))
    signal.signal(signal.SIGTERM, lambda s, f: sys.exit(0))

    with SMBus(1) as bus:
        try:
            stop(bus)
            scanner = Scanner(ARDUINO_PORT)
            if mode == "scan":
                found = find_post(sweep(scanner, 0, FIRST_SWEEP_HALF), MIN_SCAN_RANGE, MAX_SCAN_RANGE)
                if found:
                    print(f"\nPost: {found[0]:.1f} cm away, bearing {found[1]:+.1f} deg (+ = right)")
                else:
                    print("\nNo post found")
            elif mode == "run":
                check_geometry()
                num = int(input("Number of posts [4]: ") or 4)
                input("Robot on the start line, facing post 1. Press Enter to go (Ctrl+C stops)...")
                run(bus, scanner, num)
            else:
                print("Usage: slalom.py scan | run")
        except KeyboardInterrupt:
            print("\nMANUAL STOP")
        except (RuntimeError, ValueError, OSError) as error:
            print("\nERROR:", error)
        finally:
            stop(bus)
            print("Motors stopped")


if __name__ == "__main__":
    main()
