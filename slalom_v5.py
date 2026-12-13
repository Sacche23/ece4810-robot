#!/usr/bin/env python3
"""
Fifth version of slalom.py. The newest version is always slalom.py

Sonar-guided slalom: out through the posts, a continuous arc around the LAST post,
then a slalom back through the rest and home to the start point.

    python3 slalom.py counts          # motors off: push the robot by hand, read the encoders
    python3 slalom.py forward 100     # drive 100 cm, then measure what it really did
    python3 slalom.py turn 90         # turn 90 deg, then measure what it really did
    python3 slalom.py square [pause]  # odometry test: drive a 1 m square (pause = stop at each corner)
    python3 slalom.py dry 100 4       # full slalom with posts at known spots (first post 100 cm out)
    python3 slalom.py sonar           # sonar accuracy vs tape measure (robot stays still)
    python3 slalom.py scan            # check the first post straight ahead (noservo) or sweep (servo)
    python3 slalom.py run             # the full course, posts found by scanning

Add the word  noservo  to scan/run when the sonar is fixed to the robot instead of a servo.
The first post is read straight ahead; later posts are found with continuous body rotations.

Every test (except `counts`) is saved to  
    test_results/<command>/<command_and_arguments>_<date>_<time>.txt
with the parameters, everything printed (stamped with elapsed seconds) and a timing summary.

Coordinates (all in cm / degrees):
    x = forward from the start line       y = to the RIGHT of the start heading
    heading and bearing: + = turned / looking to the right
"""
import math
import os
import signal
import struct
import subprocess
import sys
import time
from datetime import datetime

import serial
from smbus2 import SMBus

NO_SERVO = "noservo" in sys.argv    # sweep by turning the whole robot

# =========================================================
# HARDWARE
# =========================================================
ARDUINO_PORT = "/dev/ttyACM0"
BAUD = 115200
MOTOR_ADDR = 0x26
SPEED_REG = 0x06

# Your measured calibration (from the earlier draft)
COUNTS_PER_CM = (85.0, 85.0, 85.0, 85.0)          # measured: 5 forward runs
COUNTS_PER_90 = (1437.0, 1437.0, 1437.0, 1437.0)      # measured: 3 x 360 deg turns

# Speeds (board units). Start slow while debugging.
DRIVE_SPEED = 1000
TURN_SPEED = 150
SLOW_SPEED = 100

# =========================================================
# GEOMETRY  --  MEASURE THE ROBOT ITEMS WITH A RULER
# =========================================================
POST_SPACING = 100.0      # centre-to-centre, posts in a straight line
POST_RADIUS = 5.3         # poles are 10.6 cm across
ROBOT_HALF_WIDTH = 7.0    # centre line (left/right divide) to the outside of a tyre
ROBOT_RADIUS = 15.0       # robot centre to its farthest corner (what matters when spinning in place)
SENSOR_FWD = 12.0         # robot centre to the servo pivot, measured forward
MARGIN = 12.0             # extra safety gap, used for lanes AND for the semicircle corners (sim: 10 is thin, 15 is comfortable)

LATERAL = POST_RADIUS + ROBOT_HALF_WIDTH + MARGIN   # lane offset from a post's centre
LOOP_R = POST_RADIUS + ROBOT_RADIUS + MARGIN   # robot-centre radius around the post
ARC_TRACK = 19.9          # effective wheel track inferred from the latest 32.9 cm radius test
ARC_SPEED = 400            # base motor command for the continuous turnaround
ARC_COAST_DEG = 1.5        # stop commanding this many degrees before the 180-degree target
ENTRY_DIST = 20.0         # lane starts this far BEFORE a post (we also scan the next post from here)
EXIT_DIST = 30.0          # lane ends this far AFTER a post

# =========================================================
# SCANNING
# =========================================================
SERVO_LIMIT = 80          # must match ANGLE_LIMIT in the Arduino sketch
SWEEP_STEP = 2            # degrees between readings when looking for a post we already know roughly
SWEEP_STEP_FIRST = 3      # coarser step for the first, wide sweep (+/-45 deg)
# One sweep step is about 2.3 cm of sideways error per metre of range, and that goes straight into the lane
# offset, so steps larger than ~3 deg eat the whole MARGIN at 130 cm.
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
SETTLE = 0.7
MAX_LEG = 150.0          # longest single drive before re-aiming (cm)

# The wheels coast after a stop command, so we stop COMMANDING early. TUNE these by watching
# "asked" vs "drove/turned" in the printouts: coast too big -> raise it; too small -> lower it.
TURN_COAST_DEG = 1.5        # tuned from the square test: turns ran ~0.65 deg long with 1.0
DRIVE_COAST_CM = 0.3        # tuned from the square test (PWM-0 stop leaves almost no coast)
TURN_TOL = 7.0           # heading errors smaller than this are steered out while driving, not turned out
STEER_GAIN = 8.0         # speed units of steering per degree of heading error
ARRIVE_TOL = 4.0         # "close enough" to a waypoint (cm)
SAMPLE = 0.03


# =========================================================
# TEST RECORDING  (text file)
# =========================================================
TEST_RESULTS_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "test_results")
KNOWN_MODES = ("counts", "forward", "turn", "square", "dry", "sonar", "scan", "run")
NOT_RECORDED = ("counts",)                                  # live-updating display, nothing useful to log
NOTE_MODES = ("forward", "turn", "square", "dry", "run")    # afterwards you are asked what you measured

STATS = {}                    # seconds spent driving / turning / scanning (filled by @track)
RECORDER = None               # the Recorder while a test is being logged
WAITED = [0.0]                # seconds spent waiting for your keyboard
RUN_START = [None, 0.0]       # [time the robot was told to go, WAITED at that moment]


def track(key):
    """Decorator: add the running time of the wrapped function to STATS[key]."""
    def decorate(fn):
        def inner(*args, **kwargs):
            t = time.monotonic()
            try:
                return fn(*args, **kwargs)
            finally:
                STATS[key] = STATS.get(key, 0.0) + time.monotonic() - t
        inner.__name__ = fn.__name__
        inner.__doc__ = fn.__doc__
        return inner
    return decorate


class Recorder:
    """Stands in for the screen: shows text as usual AND writes it to a file, each line stamped
    with the seconds since the file was opened."""

    def __init__(self, path):
        self.path = path
        self.file = open(path, "w", buffering=1)
        self.console = sys.stdout
        self.t0 = time.monotonic()
        self.line_start = True

    def write(self, text):
        self.console.write(text)
        for part in text.splitlines(keepends=True):
            if self.line_start:
                self.file.write(f"[{time.monotonic() - self.t0:7.1f}s] ")
            self.file.write(part)
            self.line_start = part.endswith("\n")
        return len(text)

    def flush(self):
        self.console.flush()
        self.file.flush()

    def log_only(self, text):
        """Write to the file only (no time stamp, not shown on screen)."""
        self.file.write(text)
        self.line_start = text.endswith("\n")


def ask(prompt):
    """input(), but the prompt and what you typed are also saved in the log file."""
    print(prompt, end="", flush=True)
    t = time.monotonic()
    try:
        answer = input()
    finally:
        WAITED[0] += time.monotonic() - t
    if RECORDER:
        RECORDER.log_only(answer + "\n")
    return answer


def start_timer():
    """Call when the robot is told to go: run time is measured from here, not counting keyboard waits."""
    RUN_START[0], RUN_START[1] = time.monotonic(), WAITED[0]
    print("--- test running ---")


def git_info():
    here = os.path.dirname(os.path.abspath(__file__))
    try:
        commit = subprocess.check_output(["git", "rev-parse", "--short", "HEAD"], cwd=here,
                                         stderr=subprocess.DEVNULL, text=True).strip()
        dirty = subprocess.check_output(["git", "status", "--porcelain", "--untracked-files=no"], cwd=here,
                                        stderr=subprocess.DEVNULL, text=True).strip()
        return commit + (" (plus uncommitted changes)" if dirty else "")
    except Exception:
        return "unknown"


def parameter_lines():
    """Every ALL_CAPS setting in this file, so a log shows exactly what the robot was running with."""
    return [f"  {name} = {value!r}" for name, value in sorted(globals().items())
            if name.isupper() and isinstance(value, (int, float, str, bool, tuple))]

def recording_name(mode, args):
    """Create a descriptive filename from the command and its arguments."""
    parts = [mode]

    for arg in args[1:]:
        try:
            # Format numbers without unnecessary decimal places
            value = float(arg)
            parts.append(f"{value:g}")
        except ValueError:
            # Keep text arguments as they are
            parts.append(str(arg))

    return "_".join(parts)

def start_recording(mode, name=None):
    folder = os.path.join(TEST_RESULTS_DIR, mode)
    os.makedirs(folder, exist_ok=True)
    now = datetime.now()
    name = name or mode
    path = os.path.join(folder, f"{name}_{now.strftime('%Y-%m-%d_%H-%M-%S')}.txt")
    rec = Recorder(path)
    rec.log_only(
        f"TEST: {mode}\n"
        f"COMMAND: python3 {' '.join(sys.argv)}\n"
        f"STARTED: {now.strftime('%Y-%m-%d %H:%M:%S')}\n"
        f"CODE VERSION (git): {git_info()}\n\n"
        "PARAMETERS:\n" + "\n".join(parameter_lines()) + "\n\n"
        + "-" * 60 + "\nOUTPUT (each line stamped with seconds since this file was opened):\n")
    return rec


def finish_recording(rec, outcome):
    print("-" * 60)
    print(f"RESULT: {outcome}")
    if RUN_START[0] is not None:
        run_time = time.monotonic() - RUN_START[0] - (WAITED[0] - RUN_START[1])
        print(f"RUN TIME (from the go signal, not counting keyboard waits): {run_time:.1f} s")
    print(f"TOTAL TIME (whole session incl. waiting): {time.monotonic() - rec.t0:.1f} s")
    if STATS:
        parts = ", ".join(f"{k} {v:.1f} s" for k, v in sorted(STATS.items()))
        print(f"TIME BREAKDOWN: {parts}   (scanning includes any turning done to scan)")
    rec.file.close()


# =========================================================
# MOTORS AND ENCODERS (from your draft)
# =========================================================
def set_motors(bus, speeds):
    data = []
    for s in speeds:
        data.extend(struct.pack(">h", int(s)))
    bus.write_i2c_block_data(MOTOR_ADDR, SPEED_REG, data)


STOP_WITH_PWM_ZERO = True   # also write PWM 0 on stop, as your repo's demo does on Ctrl+C
PWM_REG = 0x07


def stop(bus):
    if STOP_WITH_PWM_ZERO:
        bus.write_i2c_block_data(MOTOR_ADDR, PWM_REG, [0] * 8)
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
@track("turning")
def turn_by(bus, pose, angle):
    """Rotate in place by `angle` degrees (+ = right). Stops commanding early to allow for coasting."""
    if abs(angle) < 1.0:
        return
    direction = 1 if angle > 0 else -1
    target = abs(angle)
    lead = min(TURN_COAST_DEG, target / 2)
    start = read_encoders(bus)
    watch = Watchdog()
    try:
        while True:
            turned = direction * heading_change(start, read_encoders(bus))
            remaining = target - turned
            if remaining <= lead:
                break
            watch.check(turned)
            speed = SLOW_SPEED if remaining < 25 else TURN_SPEED
            drive(bus, direction * speed, -direction * speed)
            time.sleep(SAMPLE)
    finally:
        stop(bus)
    time.sleep(SETTLE)
    actual = heading_change(start, read_encoders(bus))
    pose.h += actual
    print(f"  turned {actual:+.1f} deg (asked {angle:+.1f})")


def turn_to(bus, pose, heading):
    """Face world heading `heading`, unless we are already within TURN_TOL of it."""
    error = wrap(heading - pose.h)
    if abs(error) > TURN_TOL:
        turn_by(bus, pose, error)


@track("driving")
def drive_straight(bus, pose, cm, aim=None):
    """Drive `cm` (negative = reverse) while steering toward world heading `aim`.

    Steering uses the encoder heading estimate, so a small heading error at the start
    is curved out smoothly while driving instead of by a jerky corrective turn.
    """
    if abs(cm) < 1.0:
        return
    if aim is None:
        aim = pose.h
    sign = 1 if cm > 0 else -1
    target = abs(cm)
    lead = min(DRIVE_COAST_CM, target / 2)
    start = read_encoders(bus)
    watch = Watchdog()
    try:
        while True:
            now = read_encoders(bus)
            done = sign * distance_travelled(start, now)
            remaining = target - done
            if remaining <= lead:
                break
            watch.check(done)
            speed = sign * (SLOW_SPEED if remaining < 15 else DRIVE_SPEED)
            error = wrap(pose.h + heading_change(start, now) - aim)   # + = pointing too far right
            limit = 0.5 * abs(speed)
            fix = max(-limit, min(limit, STEER_GAIN * error))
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
    """Get to (x, y): one coarse turn if we point well off, then drive in legs, steering as we go.

    We never chase small heading errors with turns: a turn cannot be made smaller than the
    coast (~5 degrees), so such corrections just oscillate. Steering while driving removes them.
    """
    print(f"  go to ({x:.0f}, {y:.0f})")
    turns = 0
    for _ in range(8):
        dx, dy = x - pose.x, y - pose.y
        dist = math.hypot(dx, dy)
        if dist < ARRIVE_TOL:
            return
        aim = math.degrees(math.atan2(dy, dx))
        if abs(wrap(aim - pose.h)) > TURN_TOL and turns < 2:
            turn_by(bus, pose, wrap(aim - pose.h))
            turns += 1
        else:
            drive_straight(bus, pose, min(dist, MAX_LEG), aim)
    remaining = math.hypot(x - pose.x, y - pose.y)

    if remaining >= ARRIVE_TOL:
        raise RuntimeError(
            f"Failed to reach waypoint ({x:.1f}, {y:.1f}). "
            f"Remaining distance: {remaining:.1f} cm"
        )
    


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


def sweep(scanner, centre, half, step=None):
    """Step the servo from centre-half to centre+half, one reading per step."""
    lo = max(-SERVO_LIMIT, int(round(centre - half)))
    hi = min(SERVO_LIMIT, int(round(centre + half)))
    readings = []
    for angle in range(lo, hi + 1, step or SWEEP_STEP):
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
    fwd = dx * math.cos(h) + dy * math.sin(h)
    right = -dx * math.sin(h) + dy * math.cos(h)
    if NO_SERVO:        # sensor is fixed to the body, so the bearing is measured from the robot centre
        return math.hypot(fwd, right) - SENSOR_FWD - POST_RADIUS, math.degrees(math.atan2(right, fwd))
    fwd -= SENSOR_FWD
    return math.hypot(fwd, right) - POST_RADIUS, math.degrees(math.atan2(right, fwd))


def sweep_body(bus, pose, scanner, centre, half, step=None):
    """Rotate continuously through a scan window while taking sonar readings.

    The sonar reading is paired with the midpoint encoder heading measured around
    that ping. This avoids stopping and settling the robot for every sample.
    """
    h0 = pose.h
    start_offset = centre - half

    # Move to the near edge once. The actual encoder-derived heading is used below,
    # so a small error in this positioning turn does not corrupt the bearings.
    turn_by(bus, pose, start_offset)
    scan_start_heading = pose.h
    start = read_encoders(bus)
    target_span = 2.0 * half
    readings = []
    watch = Watchdog()

    # Increasing scan angle is a rightward pivot: left wheels forward, right wheels back.
    drive(bus, TURN_SPEED, -TURN_SPEED)
    try:
        while True:
            before = read_encoders(bus)
            distance = scanner.look(0)
            after = read_encoders(bus)

            before_angle = heading_change(start, before)
            after_angle = heading_change(start, after)
            midpoint_angle = (before_angle + after_angle) / 2.0
            bearing = (scan_start_heading - h0) + midpoint_angle
            readings.append((bearing, distance))
            text = "  --" if distance is None else f"{distance:6.1f} cm"
            print(f"    {bearing:+6.1f} deg  {text}")

            if after_angle >= target_span:
                break
            watch.check(after_angle)
    finally:
        stop(bus)

    time.sleep(SETTLE)
    end = read_encoders(bus)
    actual_sweep = heading_change(start, end)
    pose.h += actual_sweep
    print(f"  continuous scan rotated {actual_sweep:+.1f} deg "
          f"(asked {target_span:+.1f}) with {len(readings)} readings")

    # Return to the heading from which the scan began. This is one correction turn,
    # not dozens of tiny pivots.
    turn_by(bus, pose, wrap(h0 - pose.h))
    return readings


@track("scanning")
def locate_first_post(scanner, pose):
    """The first post is straight ahead at the start line: use three stationary pings."""
    valid = []
    for i in range(3):
        distance = scanner.look(0)
        text = "--" if distance is None else f"{distance:.1f} cm"
        print(f"  forward reading {i + 1}/3: {text}")
        if distance is not None and MIN_SCAN_RANGE <= distance <= MAX_SCAN_RANGE:
            valid.append(distance)
        time.sleep(0.05)

    if len(valid) < 2:
        raise RuntimeError(
            f"First post not reliably detected straight ahead ({len(valid)}/3 valid readings). "
            "Check alignment and sonar; no wide search was attempted."
        )

    valid.sort()
    distance = (valid[len(valid) // 2] if len(valid) % 2 else
                (valid[len(valid) // 2 - 1] + valid[len(valid) // 2]) / 2.0)
    x, y = post_position(pose, distance, 0.0)
    print(f"  POST 1 at {distance:.1f} cm straight ahead -> world ({x:.1f}, {y:.1f})")
    return x, y


@track("scanning")
def locate_post(bus, scanner, pose, expected=None):
    """Sweep and return the post's world (x, y). `expected` = rough (x, y) if known."""
    if expected is None:
        centre, half = 0.0, FIRST_SWEEP_HALF
        d_lo, d_hi = MIN_SCAN_RANGE, MAX_SCAN_RANGE
    else:
        dist, centre = expected_view(pose, *expected)
        half = NEXT_SWEEP_HALF
        d_lo, d_hi = max(MIN_SCAN_RANGE, dist - RANGE_TOL), dist + RANGE_TOL
        print(f"  expecting a post near {dist:.0f} cm, bearing {centre:+.0f} deg")
    step = SWEEP_STEP_FIRST if expected is None else SWEEP_STEP
    for _ in range(SCAN_TRIES):
        h0 = pose.h
        if NO_SERVO:
            readings = sweep_body(bus, pose, scanner, centre, half, step)
        else:
            readings = sweep(scanner, centre, half, step)
        found = find_post(readings, d_lo, d_hi)
        if found:
            dist, bearing = found
            if NO_SERVO:        # post lies along the ray from the robot centre
                a = math.radians(h0 + bearing)
                r = SENSOR_FWD + dist + POST_RADIUS
                x, y = pose.x + r * math.cos(a), pose.y + r * math.sin(a)
            else:
                x, y = post_position(pose, dist, bearing)
            print(f"  POST at {dist:.0f} cm, bearing {bearing:+.0f} deg -> world ({x:.0f}, {y:.0f})")
            return x, y
        print("  nothing found, rescanning")
    raise RuntimeError("Post not found")


def watch_counts(bus):
    """Motors off. Push the robot by hand and watch the encoders (for calibration)."""
    start = read_encoders(bus)
    print("Push or turn the robot by hand. Ctrl+C when done.")
    try:
        while True:
            now = read_encoders(bus)
            print(f"\r counts {encoder_delta(start, now)}  = {distance_travelled(start, now):7.1f} cm, "
                  f"{heading_change(start, now):+7.1f} deg (by current calibration)   ", end="", flush=True)
            time.sleep(0.2)
    except KeyboardInterrupt:
        print()


def sonar_characterize(scanner):
    """Robot stays still. Type the tape-measured distance; we log 20 readings and show the stats."""
    import statistics
    print("Aim the sonar square-on at a flat board or a post. Blank line to quit.")
    while True:
        text = ask("True distance to target (cm): ").strip()
        if not text:
            return
        true = float(text)
        vals, misses = [], 0
        for _ in range(20):
            d = scanner.look(0)
            if d is None:
                misses += 1
            else:
                vals.append(d)
        if not vals:
            print("  no echoes at all")
            continue
        mean = statistics.mean(vals)
        sd = statistics.pstdev(vals)
        print(f"  mean {mean:.1f} cm (error {mean - true:+.1f}), spread {sd:.1f} cm, "
              f"range {min(vals):.1f}-{max(vals):.1f}, misses {misses}/20")
        with open("sonar_calibration.csv", "a") as f:
            f.write(f"{true},{len(vals)},{misses},{mean:.2f},{sd:.2f},{min(vals):.1f},{max(vals):.1f}\n")


# =========================================================
# THE COURSE
# =========================================================
def _closest(points, posts):
    """Smallest distance from any sampled point on a path to any post centre."""
    return min(math.hypot(x - px, y - py) for x, y in points for px, py in posts)


def _path(*corners, steps=60):
    """Sample points along straight segments joining the corners."""
    pts = []
    for (x0, y0), (x1, y1) in zip(corners, corners[1:]):
        pts += [(x0 + (x1 - x0) * t / steps, y0 + (y1 - y0) * t / steps) for t in range(steps + 1)]
    return pts


@track("driving")
def continuous_arc(bus, pose, post_x, post_y, side, radius=None):
    """Drive a continuous 180-degree arc around a known post.

    side is +1 for the outbound right-hand lane and -1 for the left-hand lane.
    The known post location anchors the endpoint after the maneuver, avoiding
    carrying the arc's translational encoder error into the next waypoint.
    """
    if radius is None:
        radius = LOOP_R

    target_angle = -180.0 * side
    direction = 1 if target_angle > 0 else -1
    ratio = ARC_TRACK / (2.0 * radius)
    left_speed = round(ARC_SPEED * (1.0 + direction * ratio))
    right_speed = round(ARC_SPEED * (1.0 - direction * ratio))

    print(f"  continuous 180-degree arc: radius {radius:.1f} cm, "
          f"effective track {ARC_TRACK:.1f} cm")
    print(f"  motor commands: left {left_speed}, right {right_speed}; "
          f"base speed {ARC_SPEED}")

    start = read_encoders(bus)
    watch = Watchdog()
    target = abs(target_angle)
    lead = min(ARC_COAST_DEG, target / 2.0)
    try:
        while True:
            turned = direction * heading_change(start, read_encoders(bus))
            remaining = target - turned
            if remaining <= lead:
                break
            watch.check(turned)
            drive(bus, left_speed, right_speed)
            time.sleep(SAMPLE)
    finally:
        stop(bus)

    time.sleep(SETTLE)
    end = read_encoders(bus)
    actual = heading_change(start, end)
    pose.h += actual

    # The post's measured world position defines the ideal opposite-side endpoint.
    # Use it as a position anchor; retain the encoder-derived final heading.
    encoder_distance = distance_travelled(start, end)
    midpoint = math.radians(pose.h - actual / 2.0)
    estimated_x = pose.x + encoder_distance * math.cos(midpoint)
    estimated_y = pose.y + encoder_distance * math.sin(midpoint)
    pose.x = post_x
    pose.y = post_y - side * radius

    print(f"  arc heading change {actual:+.1f} deg (target {target_angle:+.1f})")
    print(f"  encoder-only endpoint estimate ({estimated_x:.1f}, {estimated_y:.1f}); "
          f"anchored endpoint ({pose.x:.1f}, {pose.y:.1f})")


def check_geometry():
    """Check the robot fits: the lane-to-lane diagonal, the semicircle, and the turn-around crossing.

    Post k is at (0, 0) and post k+1 at (SPACING, 0). Spinning in place sweeps a circle of
    ROBOT_RADIUS, so the paths are checked against that (the worst case).
    """
    need = ROBOT_RADIUS + POST_RADIUS
    posts = [(0.0, 0.0), (POST_SPACING, 0.0)]
    diag = _closest(_path((EXIT_DIST, LATERAL), (POST_SPACING - ENTRY_DIST, -LATERAL)), posts) - need
    angle = math.degrees(math.atan2(2 * LATERAL, POST_SPACING - ENTRY_DIST - EXIT_DIST))

    # Turn-around: post N at (0, 0), post N-1 at (-SPACING, 0). Loop ends at (0, LOOP_R), runs on to
    # (-EXIT_DIST, LOOP_R), then crosses to the next lane entry (-SPACING + ENTRY_DIST, -LATERAL).
    back = [(0.0, 0.0), (-POST_SPACING, 0.0)]
    cross = _closest(_path((0.0, LOOP_R), (-EXIT_DIST, LOOP_R),
                           (-POST_SPACING + ENTRY_DIST, -LATERAL)), back) - need
    arc_clearance = LOOP_R - need

    print(f"Lane offset {LATERAL:.1f} cm; diagonal between lanes is {angle:.0f} deg, "
          f"worst clearance {diag:.1f} cm")
    print(f"Semicircle: continuous arc, centreline radius {LOOP_R:.1f} cm; "
          f"radial clearance {arc_clearance:.1f} cm")
    print(f"Turn-around crossing: worst clearance {cross:.1f} cm")
    if min(diag, cross, arc_clearance) < 3:
        raise RuntimeError("Robot too close to the posts: increase MARGIN / ENTRY_DIST / EXIT_DIST, or re-measure the robot")


def run(bus, scanner, num_posts, known=None):
    """Out through the posts, round the last one, back through the rest, home.

    known = list of (x, y) post positions to use instead of scanning (dry run).
    """
    pose = Pose()
    N = num_posts
    posts = [None] * N
    sides = [1 if k % 2 == 0 else -1 for k in range(N)]    # outbound: right, left, right, ...

    def measure(k, expected=None):
        if known:
            return known[k]
        if k == 0 and expected is None:
            return locate_first_post(scanner, pose)
        return locate_post(bus, scanner, pose, expected=expected)

    def pass_post(k, side, direction, loop=False):
        """Drive past post k on `side` (+1 = +y side). direction +1 = outbound, -1 = returning."""
        px, py = posts[k]
        radius = LOOP_R if loop else LATERAL
        lane = py + side * radius
        print(f"\nPOST {k + 1}/{N} ({'outbound' if direction > 0 else 'returning'}): "
              f"lane y = {lane:.0f}{', then semicircle round it' if loop else ''}")
        go_to(bus, pose, px - direction * ENTRY_DIST, lane)           # lane start
        turn_to(bus, pose, 0.0 if direction > 0 else 180.0)           # face along the line of posts
        nxt = k + direction
        if 0 <= nxt < N:                                              # look at the next post from here (>1 m)
            prior = posts[nxt] if posts[nxt] else (px + direction * POST_SPACING, py)
            posts[nxt] = measure(nxt, prior)
        if loop:
            go_to(bus, pose, px, lane)                                # level with the post
            continuous_arc(bus, pose, px, py, side, radius)
        else:
            go_to(bus, pose, px + direction * EXIT_DIST, lane)        # drive past the post

    print("\nPOST 1: scanning from the start line")
    posts[0] = measure(0)
    first_seen_outbound = posts[0]

    for k in range(N - 1):                                            # outbound slalom
        pass_post(k, sides[k], +1)
    pass_post(N - 1, sides[N - 1], +1, loop=True)                     # semicircle round the last post

    print("\nRETURN")
    turn_to(bus, pose, 180.0)                                         # now beside the last post, facing home
    if N > 1:
        posts[N - 2] = measure(N - 2, posts[N - 2])                   # re-measure from >1 m (also absorbs drift)
    go_to(bus, pose, posts[N - 1][0] - EXIT_DIST, pose.y)             # run clear of the last post first
    for k in range(N - 2, -1, -1):                                    # slalom back: opposite side of each post
        pass_post(k, -sides[k], -1)

    # Home is the start point. Post 1 was seen from the start on the way out, so re-measuring it
    # on the way back tells us how far our dead reckoning has drifted: shift home by that amount.
    home = (0.0, 0.0)
    if N > 1:
        home = (posts[0][0] - first_seen_outbound[0], posts[0][1] - first_seen_outbound[1])
    print(f"\nHOME: going to ({home[0]:.0f}, {home[1]:.0f})")
    go_to(bus, pose, *home)
    turn_to(bus, pose, 0.0)                                           # face the posts again, ready to repeat
    print(f"\nDONE. Estimated position ({pose.x:.0f}, {pose.y:.0f}), heading {pose.h:.0f}")


def run_mode(bus, mode, args):
    """Do one test. The real work is done by the functions above."""
    if mode == "counts":
        watch_counts(bus)
    elif mode in ("forward", "turn"):
        amount = float(args[1]) if len(args) > 1 else (100.0 if mode == "forward" else 90.0)
        ask("Mark the robot's position/heading on the floor. Press Enter (Ctrl+C stops)...")
        start_timer()
        pose = Pose()
        before = read_encoders(bus)
        if mode == "forward":
            drive_straight(bus, pose, amount)
        else:
            turn_by(bus, pose, amount)
        print("Raw counts per wheel (M1..M4):", encoder_delta(before, read_encoders(bus)))
        print("Now MEASURE what the robot really did (tape / protractor).")
    elif mode == "square":
        pose = Pose()
        ask("Mark the robot's starting spot on the floor. Press Enter (Ctrl+C stops)...")
        start_timer()
        for x, y in [(100, 0), (100, 100), (0, 100), (0, 0)]:
            go_to(bus, pose, x, y)
            if "pause" in args:
                ask(f"  Corner ({x}, {y}) reached. Measure the robot's actual position; "
                    "type what you measured (e.g. -1cm 0deg) or press Enter: ")
        turn_to(bus, pose, 0.0)
        print(f"\nRobot thinks it is at ({pose.x:.1f}, {pose.y:.1f}), heading {pose.h:.1f}.")
        print("Measure with a tape how far it really is from the start mark, and how it is rotated.")
    elif mode == "dry":
        first = float(args[1]) if len(args) > 1 else 100.0
        num = int(args[2]) if len(args) > 2 else 4
        known = [(first + POST_SPACING * i, 0.0) for i in range(num)]
        check_geometry()
        print("Posts are assumed at x =", [round(x) for x, _ in known], "on the centre line (y = 0).")
        print(f"The robot needs floor from the start to about x = {known[-1][0] + LOOP_R + 20:.0f} cm, "
              f"and +/- {LOOP_R + 15:.0f} cm either side of the post line.")
        print("NOTE: a dry run uses NO sensing, so turn errors pile up over the whole out-and-back. "
              "Expect drift on the way home; use fewer posts (e.g. dry 100 2) to test the geometry.")
        ask("Place posts there, robot on the start line facing them. Press Enter (Ctrl+C stops)...")
        start_timer()
        run(bus, None, num, known)
    elif mode in ("scan", "run", "sonar"):
        scanner = Scanner(ARDUINO_PORT)
        if mode == "sonar":
            sonar_characterize(scanner)
        elif mode == "scan":
            pose = Pose()
            if NO_SERVO:
                locate_first_post(scanner, pose)
            else:
                readings = sweep(scanner, 0, FIRST_SWEEP_HALF, SWEEP_STEP_FIRST)
                found = find_post(readings, MIN_SCAN_RANGE, MAX_SCAN_RANGE)
                if found:
                    print(f"\nPost: {found[0]:.1f} cm away, bearing {found[1]:+.1f} deg (+ = right)")
                else:
                    print("\nNo post found")
        else:
            check_geometry()
            num = int(ask("Number of posts [4]: ") or 4)
            ask("Robot on the start line, facing post 1. Press Enter to go (Ctrl+C stops)...")
            start_timer()
            run(bus, scanner, num)
    else:
        print("Usage: slalom.py counts | forward [cm] | turn [deg] | square [pause] | dry [first_cm] [n] "
              "| sonar | scan | run   (+ noservo)")


def main():
    global RECORDER
    args = sys.argv[1:]
    mode = args[0] if args else "scan"
    # A dropped SSH session or `kill` should still reach the `finally` below.
    signal.signal(signal.SIGHUP, lambda s, f: sys.exit(0))
    signal.signal(signal.SIGTERM, lambda s, f: sys.exit(0))

    recorder = None
    if mode in KNOWN_MODES and mode not in NOT_RECORDED:
        name = recording_name(mode, args)
        recorder = RECORDER = start_recording(mode, name)  
        sys.stdout = recorder
    outcome = "completed"
    try:
        with SMBus(1) as bus:
            try:
                stop(bus)
                run_mode(bus, mode, args)
            except KeyboardInterrupt:
                outcome = "stopped by user (Ctrl+C)"
                print("\nMANUAL STOP")
            except SystemExit:
                outcome = "terminated by a signal (SSH hang-up or kill)"
                raise
            except (RuntimeError, ValueError, OSError) as error:
                outcome = f"error: {error}"
                print("\nERROR:", error)
            finally:
                stop(bus)
                print("Motors stopped")
            if recorder and mode in NOTE_MODES:
                try:
                    ask("Notes / what you measured (Enter to skip): ")
                except (EOFError, KeyboardInterrupt):
                    print()
    finally:
        if recorder:
            finish_recording(recorder, outcome)
            sys.stdout = recorder.console
            RECORDER = None
            print(f"Log saved to {os.path.relpath(recorder.path)}")


if __name__ == "__main__":
    main()
    