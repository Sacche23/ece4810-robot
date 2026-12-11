#!/usr/bin/env python3
"""

Sonar-guided slalom: out through the posts, a continuous arc around the LAST post,
then a slalom back through the rest and home to the start point.

    python3 slalom.py counts          # motors off: push the robot by hand, read the encoders
    python3 slalom.py forward 100     # drive 100 cm, then measure what it really did
    python3 slalom.py turn 90         # turn 90 deg, then measure what it really did
    python3 slalom.py square [pause]  # odometry test: drive a 1 m square (pause = stop at each corner)
    python3 slalom.py dry 100 4       # full slalom with posts at known spots (first post 100 cm out)
    python3 slalom.py sonar           # sonar accuracy vs tape measure (robot stays still)
    python3 slalom.py scan            # check first post straight ahead
    python3 slalom.py scan right      # servo scan 0 to +45 degrees
    python3 slalom.py scan left       # servo scan 0 to -45 degrees
    python3 slalom.py run             # original stop-and-go course
    python3 slalom.py run snake       # experimental rolling course with moving sonar

Add the word  noservo  to scan/run when the sonar is fixed to the robot instead of a servo.
The first post is read straight ahead. Later servo scans start on the expected
side, then search the opposite side if no valid post is found. The cart stays
still for both sweeps; noservo retains the continuous body scan. In servo run
mode, straight legs require a forward sonar check before driving. Servo run
requires NumPy and uses a joint pose/post EKF, with a soft course-spacing prior. Snake mode interleaves forward and side
sonar pings while moving, speed governing for matched course echoes, and
bounded stationary chassis-search fallback.
Dry and noservo modes keep legacy localization behavior.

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
TURN_SPEED = 1000
SLOW_SPEED = 100

# =========================================================
# GEOMETRY  --  MEASURE THE ROBOT ITEMS WITH A RULER
# =========================================================
POST_SPACING = 92.0      # centre-to-centre, posts in a straight line
POST_RADIUS = 5.3         # poles are 10.6 cm across
ROBOT_HALF_WIDTH = 7.0    # centre line (left/right divide) to the outside of a tyre
ROBOT_RADIUS = 15.0       # robot centre to its farthest corner (what matters when spinning in place)
SENSOR_FWD = 12.0         # robot centre to the servo pivot, measured forward
MARGIN = 15.0             # extra safety gap, used for lanes AND for the semicircle corners (sim: 10 is thin, 15 is comfortable)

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
NEXT_SWEEP_HALF = 15      # noservo body scan around expected bearing
SIDE_SWEEP_LIMIT = 45     # servo scans only 0..+45 or 0..-45
SIDE_SWEEP_STEP = 3       # 16 samples rather than 24, including both endpoints
SERVO_DIRECTION = -1     # +1 if P,+angle physically looks right; -1 if reversed
FORWARD_CHECK_READINGS = 3
FORWARD_BUFFER_CM = 10.0  # allowance beyond the intended leg, not a measured braking distance
VERIFY_TURN_STEP = 4.0    # turn the chassis away if forward sonar is blocked
VERIFY_MAX_TURN = 24.0    # maximum additional commanded turn at one waypoint
VERIFY_STEP_CM = 15.0     # short movement before re-planning after a correction
SERVO_RUN_SPEED = 1000     # provisional guarded cruise limit; test in a clear area
SERVO_BRAKE_CM = 30.0     # ramp down to SLOW_SPEED over the last 30 cm
VERIFY_GEOMETRY_MARGIN = 2.0
MIN_SCAN_RANGE = 55.0     # sonar is unreliable closer than this
MAX_SCAN_RANGE = 200.0    # first post must be nearer than this
RANGE_TOL = 30.0          # later posts: accept +/- this around the expected distance
CLUSTER_TOL = 6.0         # readings within this of the closest one belong to the post
MAX_CLUSTER_DEG = 45      # wider than this is probably a wall, not a post
# Localization tuning: provisional standard deviations, not measured sensor specs.
LOC_RANGE_SIGMA = 5.0          # cm
LOC_BEARING_SIGMA = 6.0        # deg; larger at sweep boundaries
LOC_FIRST_X_SIGMA = 4.0        # cm
LOC_FIRST_Y_SIGMA = 5.0        # cm; start is assumed aligned to post 1
LOC_SPACING_SIGMA = 4.0        # cm per gap, soft prior
LOC_LINE_SIGMA = 3.0           # cm per gap, soft prior
LOC_GATE = 9.21                # 2-D normalized innovation gate (~99% Gaussian)
LOC_CONFIRM_TOL = 10.0          # cm agreement with scan cluster
LOC_MAX_RANGE_WINDOW = 50.0     # max range deviation for association
LOC_MAX_POSE_SHIFT = 35.0       # reject excessive single-observation correction
LOC_MAX_HEADING_SHIFT = 30.0    # degrees
ARC_COUNTS_PER_90 = COUNTS_PER_90  # calibrate separately for curved motion
SCAN_TRIES = 2           # retries for noservo body scans

# Experimental rolling mode only. These are provisional, not measured limits.
SNAKE_CRUISE = 1000
SNAKE_CURVE_SPEED = 1000
SNAKE_NEAR_POST_SPEED = 1000  # cap near mapped posts even between pings
SNAKE_SCAN_SPEED = 600  # slow only when a usable side ping is available
SNAKE_PIVOT_SPEED = 600
SNAKE_LOOKAHEAD = 14.0
SNAKE_MAX_RATIO = 0.85
SNAKE_APEX_TOL = 2.0
SNAKE_APEX_Y_TOL = 5.0
SNAKE_STOP_TOL = 6.0
SNAKE_ACCEL = 450.0
SNAKE_BRAKE_CM = 25.0
SNAKE_PING_TIMEOUT = 0.8
SNAKE_FRONT_MAX_AGE = 1.4
SNAKE_PING_MAX_TRAVEL = 10.0
SNAKE_PING_MAX_TURN = 10.0
SNAKE_ASSUMED_BRAKE = 35.0  # cm/s^2, must be measured before raising speed
SNAKE_SCAN_MAX_VELOCITY = 16.0  # cm/s, limit motion during the Arduino reply
SNAKE_CLOSE_SPEED = 180         # crawl when a mapped post is inside the horizon
SNAKE_CLOSE_RELEASE_CM = 75.0  # hysteresis: avoid accelerating back into the same echo
SNAKE_RANGE_RESERVE = 5.0       # cm additional speed governor buffer
SNAKE_ECHO_MATCH_TOL = 16.0     # cm, conservative map association
SNAKE_ECHO_MATCH_ANGLE = 22.0   # deg, wide observed sonar beam
SNAKE_RECHECK_LIMIT = 2         # bounded pause/recheck for unexplained echoes
SNAKE_SEARCH_TURN = 35.0       # maximum chassis search offset from initial heading
SNAKE_SEARCH_PIVOT_MARGIN = 3.0 # extra mapped clearance for a search pivot
SNAKE_TARGET_SWEEP_HALF = 12
SNAKE_TARGET_SWEEP_STEP = 4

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
        print(f"TIME BREAKDOWN: {parts}   (rolling includes concurrent sonar and any initial forward checks; categories may overlap)")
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
        self.filter = None
        self.rolling_mode = False

    def motion(self, ds, dh, kind="straight", local_delta=None):
        """Update pose from measured displacement; optional local arc integration."""
        if local_delta is None:
            a = math.radians(dh / 2.0)
            local_delta = (ds * math.cos(a), ds * math.sin(a))
        a = math.radians(self.h)
        lx, ly = local_delta
        dx = lx * math.cos(a) - ly * math.sin(a)
        dy = lx * math.sin(a) + ly * math.cos(a)
        if self.filter is not None:
            self.filter.predict(dx, dy, dh, ds, kind)
        else:
            self.x += dx
            self.y += dy
            self.h += dh


def wrap(angle):
    """Wrap an angle into -180..+180 so we always turn the short way."""
    return (angle + 180.0) % 360.0 - 180.0


class LandmarkFilter:
    """Joint EKF: [robot x,y,h(rad), post1 x,y, ...].

    The starting pose defines the world frame. Post spacing and alignment are
    uncertain priors, not hard constraints. Only verified range/bearing scans
    are observations. Cross-covariances prevent treating repeat observations
    of the same uncertain landmark as independent absolute fixes.
    """
    def __init__(self, pose, first, count):
        try:
            import numpy as np
        except ImportError as exc:
            raise RuntimeError("Install NumPy for servo run: sudo apt install python3-numpy") from exc
        self.np = np
        self.pose = pose
        self.count = count
        self.state = np.zeros(3 + 2 * count)
        self.state[:3] = [pose.x, pose.y, math.radians(pose.h)]
        self.P = np.zeros((len(self.state), len(self.state)))
        self.P[:3, :3] = np.diag([0.01, 0.01, math.radians(0.1)**2])
        for i in range(count):
            j = 3 + 2*i
            self.state[j:j+2] = [first[0] + i*POST_SPACING, first[1]]
            for k in range(count):
                m = 3 + 2*k
                # Common first-post uncertainty plus uncertain spacing increments.
                self.P[j,m] = LOC_FIRST_X_SIGMA**2 + min(i,k)*LOC_SPACING_SIGMA**2
                self.P[j+1,m+1] = LOC_FIRST_Y_SIGMA**2 + min(i,k)*LOC_LINE_SIGMA**2
        self.seen = {0}
        self.sync()

    def sync(self):
        self.pose.x, self.pose.y = map(float, self.state[:2])
        self.pose.h = math.degrees(float(self.state[2]))

    def post(self, index):
        j = 3 + 2*index
        return tuple(map(float, self.state[j:j+2]))

    def predict(self, dx, dy, dh, ds, kind):
        np = self.np
        F = np.eye(len(self.state))
        F[0,2], F[1,2] = -dy, dx
        self.state[:3] += [dx, dy, math.radians(dh)]
        self.P = F @ self.P @ F.T
        # Allow actual motion to differ from encoder motion. Turns/arc have
        # extra uncertainty for lateral skid and curved-wheel calibration.
        if kind == "rolling":
            # Variance accrues with travel/rotation, not with the number of loop samples.
            pos_std = math.sqrt(0.45*abs(ds)+0.10*abs(dh))
            heading_std = math.sqrt(0.20*abs(ds)+0.20*abs(dh))
        elif kind == "arc":
            pos_std = 4.0 + 0.10*abs(ds)
            heading_std = 4.0 + 0.10*abs(dh)
        elif kind == "turn":
            pos_std = 0.7 + 0.012*abs(dh)
            heading_std = 1.0 + 0.06*abs(dh)
        else:
            pos_std = 1.0 + 0.06*abs(ds)
            heading_std = 1.0 + 0.035*abs(ds) + 0.06*abs(dh)
        self.P[:3,:3] += np.diag([pos_std**2, pos_std**2, math.radians(heading_std)**2])
        self.sync()

    def measurement(self, index):
        np = self.np
        j = 3 + 2*index
        x,y,h = self.state[:3]
        c,t = math.cos(h), math.sin(h)
        dx = self.state[j] - x - SENSOR_FWD*c
        dy = self.state[j+1] - y - SENSOR_FWD*t
        r = math.hypot(dx,dy)
        if r <= POST_RADIUS:
            raise RuntimeError("Invalid landmark geometry")
        H = np.zeros((2,len(self.state)))
        # Differentiate sensor-to-post vector wrt robot x,y,h and landmark x,y.
        J = np.zeros((2,len(self.state)))
        J[0,0], J[1,1] = -1.0,-1.0
        J[0,2], J[1,2] = SENSOR_FWD*t,-SENSOR_FWD*c
        J[0,j], J[1,j+1] = 1.0,1.0
        H[0] = np.array([dx/r,dy/r]) @ J
        H[1] = np.array([-dy/r**2,dx/r**2]) @ J
        H[1,2] -= 1.0
        return r-POST_RADIUS, wrap(math.degrees(math.atan2(dy,dx)-h)), H

    def innovation(self, index, dist, bearing, edge=False, range_only=False, noise_scale=1.0):
        np = self.np
        er, eb, H = self.measurement(index)
        R = np.diag([LOC_RANGE_SIGMA**2, math.radians(LOC_BEARING_SIGMA*(1.7 if edge else 1.0))**2])
        residual = np.array([dist-er, math.radians(wrap(bearing-eb))])
        R *= noise_scale**2
        if range_only:
            residual,H,R = residual[:1],H[:1,:],R[:1,:1]
        S = H @ self.P @ H.T + R
        score = float(residual @ np.linalg.solve(S,residual))
        return residual,H,R,S,score

    def observe(self, index, dist, bearing, edge=False, range_only=False, noise_scale=1.0):
        np = self.np
        residual,H,R,S,score = self.innovation(index,dist,bearing,edge,range_only,noise_scale)
        gate = 6.63 if range_only else LOC_GATE
        bearing_text = 'bearing not used' if range_only else f'bearing residual {math.degrees(residual[1]):+.1f} deg'
        print(f"  localization P{index+1}: range residual {residual[0]:+.1f} cm, {bearing_text}, gate {score:.2f}/{gate}")
        if score > gate:
            print("  rejected: inconsistent with predicted landmark")
            return False
        # Reject ambiguous matches with another mapped or predicted course post.
        for other in range(self.count):
            if other == index:
                continue
            try:
                er,eb,_ = self.measurement(other)
            except RuntimeError:
                continue  # predicted other post is too close for a range/bearing model
            if MIN_SCAN_RANGE <= er <= MAX_SCAN_RANGE and abs(wrap(bearing-eb)) <= 25 and abs(dist-er) <= LOC_MAX_RANGE_WINDOW:
                _,_,_,_,other_score = self.innovation(other,dist,bearing,edge,range_only,noise_scale)
                if other_score <= gate and other_score < score + 2.0:
                    print(f"  rejected: ambiguous with P{other+1}")
                    return False
        K = np.linalg.solve(S,H @ self.P).T
        delta = K @ residual
        if math.hypot(*delta[:2]) > LOC_MAX_POSE_SHIFT or abs(math.degrees(delta[2])) > LOC_MAX_HEADING_SHIFT:
            print("  rejected: single pose correction exceeds limit")
            return False
        proposed = self.state + delta
        # Reject corrections that would put the cart inside a mapped post or
        # reverse the order of the posts along the course.
        for k in self.seen | {index}:
            j = 3 + 2*k
            if math.hypot(*(proposed[j:j+2]-proposed[:2])) < ROBOT_RADIUS+POST_RADIUS:
                print("  rejected: corrected pose overlaps a post")
                return False
        for k in range(self.count-1):
            j = 3+2*k
            if not 0.5*POST_SPACING <= proposed[j+2]-proposed[j] <= 1.5*POST_SPACING:
                print("  rejected: implausible post spacing")
                return False
        old_pose = self.state[:3].copy()
        old_post = self.post(index)
        self.state = proposed
        A = np.eye(len(self.state))-K @ H
        self.P = A @ self.P @ A.T + K @ R @ K.T  # Joseph form
        self.P = (self.P+self.P.T)/2
        self.seen.add(index)
        self.sync()
        print(f"  pose correction: dx={delta[0]:+.1f} cm dy={delta[1]:+.1f} cm dh={math.degrees(delta[2]):+.1f} deg")
        print(f"  pose: ({old_pose[0]:.1f}, {old_pose[1]:.1f}, {math.degrees(old_pose[2]):.1f} deg) -> "
              f"({self.pose.x:.1f}, {self.pose.y:.1f}, {self.pose.h:.1f} deg)")
        px,py=self.post(index)
        print(f"  map P{index+1}: ({old_post[0]:.1f}, {old_post[1]:.1f}) -> ({px:.1f}, {py:.1f})")
        print(f"  pose sigma: x={math.sqrt(max(0,self.P[0,0])):.1f} cm y={math.sqrt(max(0,self.P[1,1])):.1f} cm h={math.degrees(math.sqrt(max(0,self.P[2,2]))):.1f} deg")
        print("  map: " + "; ".join(f"P{k+1}=({self.post(k)[0]:.1f},{self.post(k)[1]:.1f})" for k in sorted(self.seen)))
        return True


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
            speed = SLOW_SPEED if remaining < 25 else (SNAKE_PIVOT_SPEED if pose.rolling_mode else TURN_SPEED)
            drive(bus, direction * speed, -direction * speed)
            time.sleep(SAMPLE)
    finally:
        stop(bus)
    time.sleep(SETTLE)
    actual = heading_change(start, read_encoders(bus))
    if pose.filter is not None:
        pose.motion(distance_travelled(start, read_encoders(bus)), actual, "turn")
    else:
        pose.h += actual
    print(f"  turned {actual:+.1f} deg (asked {angle:+.1f})")


def turn_to(bus, pose, heading):
    """Face world heading `heading`, unless we are already within TURN_TOL of it."""
    error = wrap(heading - pose.h)
    if abs(error) > TURN_TOL:
        turn_by(bus, pose, error)


@track("driving")
def drive_straight(bus, pose, cm, aim=None, max_speed=None):
    """Drive `cm` (negative = reverse) while steering toward world heading `aim`.

    Steering uses the encoder heading estimate, so a small heading error at the start
    is curved out smoothly while driving instead of by a jerky corrective turn.
    """
    if abs(cm) < 1.0:
        return
    if aim is None:
        aim = pose.h
    speed_limit = DRIVE_SPEED if max_speed is None else min(DRIVE_SPEED, max_speed)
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
            if max_speed is not None:
                # Guarded legs: progressive braking, retaining the existing slow speed.
                fraction = max(0.0, min(1.0, (remaining - 5.0) / (SERVO_BRAKE_CM - 5.0)))
                speed = sign * (min(SLOW_SPEED, speed_limit) +
                                fraction * (speed_limit - min(SLOW_SPEED, speed_limit)))
            else:
                speed = sign * (min(SLOW_SPEED, speed_limit) if remaining < 15 else speed_limit)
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
    pose.motion(actual, drift)
    print(f"  drove {actual:+.1f} cm (asked {cm:+.1f}); now ({pose.x:.0f}, {pose.y:.0f}) h={pose.h:.0f}")


def go_to(bus, pose, x, y, scanner=None, avoid_side=None, obstacles=()):
    """Get to (x, y): one coarse turn if we point well off, then drive in legs, steering as we go.

    We never chase small heading errors with turns: a turn cannot be made smaller than the
    coast (~5 degrees), so such corrections just oscillate. Steering while driving removes them.
    """
    if scanner is not None and not NO_SERVO:
        return guarded_go_to(bus, pose, x, y, scanner, avoid_side, obstacles)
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
        if SERVO_DIRECTION not in (-1, 1):
            raise ValueError("SERVO_DIRECTION must be +1 or -1")
        commanded = SERVO_DIRECTION * int(round(angle))
        if abs(commanded) > SERVO_LIMIT:
            raise ValueError("Servo angle outside configured limit")
        self.ser.write(f"P,{commanded}\n".encode("ascii"))
        for _ in range(5):
            line = self.ser.readline().decode("ascii", errors="ignore").strip()
            if not line:
                raise RuntimeError("Arduino did not answer")
            parts = line.split(",")
            if parts[0] == "R" and len(parts) == 3:
                # Ignore a delayed reply to a different angle.
                if float(parts[1]) != commanded:
                    continue
                if parts[2] == "NONE":
                    return None
                distance = float(parts[2])
                if not math.isfinite(distance) or distance <= 0:
                    raise RuntimeError("Invalid sonar distance")
                return distance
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


def sweep_side(scanner, side, step=SIDE_SWEEP_STEP):
    """Search from straight ahead toward the expected side only; include 45 degrees."""
    if side not in (-1, 1) or step <= 0:
        raise ValueError("Invalid scan side or step")
    limit = min(SIDE_SWEEP_LIMIT, SERVO_LIMIT)
    angles = list(range(0, limit + 1, step))
    if angles[-1] != limit:
        angles.append(limit)
    readings = []
    print(f"  servo sweep: 0 to {side * limit:+d} deg (physical {'RIGHT' if side == 1 else 'LEFT'}; Arduino endpoint {SERVO_DIRECTION * side * limit:+d})")
    for angle in angles:
        angle *= side
        d = scanner.look(angle)
        text = "--" if d is None else f"{d:.1f} cm"
        print(f"    {angle:+4d} deg  {text}")
        readings.append((angle, d))
    scanner.look(0)
    return readings


@track("scanning")
def forward_clear(scanner, travel):
    """Check actual forward direction while stopped, not the end of a side sweep.

    A farther echo beyond the planned leg is allowed. NONE is only a missing
    echo, not proof of clearance. Reject every close return, including those
    below the reliable ranging interval.
    """
    limit = max(MIN_SCAN_RANGE, travel + max(0.0, ROBOT_RADIUS - SENSOR_FWD)
                + FORWARD_BUFFER_CM)
    readings = [scanner.look(0) for _ in range(FORWARD_CHECK_READINGS)]
    blocked = any(d is not None and d <= limit for d in readings)
    values = ", ".join("NONE" if d is None else f"{d:.1f}" for d in readings)
    print(f"  forward 0 deg: [{values}] cm, check range {limit:.1f} cm -> "
          f"{'BLOCKED' if blocked else 'no blocking echo'}")
    return not blocked


def segment_clear(pose, travel, heading, obstacles):
    """Conservative straight-segment check against estimated post centres."""
    a = math.radians(heading)
    ux, uy = math.cos(a), math.sin(a)
    need = ROBOT_RADIUS + POST_RADIUS + VERIFY_GEOMETRY_MARGIN
    for px, py in obstacles:
        dx, dy = px - pose.x, py - pose.y
        t = max(0.0, min(travel, dx * ux + dy * uy))
        if math.hypot(dx - t * ux, dy - t * uy) < need:
            return False
    return True


def guarded_go_to(bus, pose, x, y, scanner, avoid_side=None, obstacles=()):
    """Check 0 degrees before each straight leg in servo mode.

    On an approach to a post, a blocked heading permits bounded chassis turns
    away from that post. Once a short correction leg has passed both checks,
    drive along the verified heading, then calculate the original waypoint again.
    No correction is allowed on other legs: a blocking echo stops the run.
    """
    print(f"  guarded go to ({x:.0f}, {y:.0f})")
    extra_turn = 0.0
    for _ in range(12):
        dx, dy = x - pose.x, y - pose.y
        dist = math.hypot(dx, dy)
        if dist < ARRIVE_TOL:
            return
        aim = math.degrees(math.atan2(dy, dx))
        # Aim before checking; do not immediately steer away from a verified heading.
        for _ in range(2):
            error = wrap(aim - pose.h)
            if abs(error) <= 2.5:
                break
            turn_by(bus, pose, error)
        if abs(wrap(aim - pose.h)) > 2.5:
            raise RuntimeError("Unable to align before forward check")
        leg = min(dist, MAX_LEG)
        clear = forward_clear(scanner, leg)
        if clear and segment_clear(pose, leg, pose.h, obstacles):
            drive_straight(bus, pose, leg, pose.h, max_speed=SERVO_RUN_SPEED)
            continue
        if avoid_side not in (-1, 1):
            raise RuntimeError("Forward leg blocked or estimated clearance too small; stopped")
        # Check the original planned approach distance while finding a clear heading.
        # Otherwise a nearby post could be incorrectly accepted merely by shortening the leg.
        while extra_turn + VERIFY_TURN_STEP <= VERIFY_MAX_TURN:
            # A pivot sweeps the whole robot footprint.
            if not segment_clear(pose, 0.0, pose.h, obstacles):
                raise RuntimeError("Not enough estimated clearance to pivot")
            print(f"  turning chassis {avoid_side * VERIFY_TURN_STEP:+.0f} deg away from post")
            turn_by(bus, pose, avoid_side * VERIFY_TURN_STEP)
            extra_turn += VERIFY_TURN_STEP
            if not forward_clear(scanner, leg):
                continue
            short = min(VERIFY_STEP_CM, leg)
            # A correction must make progress toward the original waypoint.
            a = math.radians(pose.h)
            remaining = math.hypot(dx - short * math.cos(a), dy - short * math.sin(a))
            if remaining >= dist - 1.0 or not segment_clear(pose, short, pose.h, obstacles):
                continue
            print("  clear heading: short correction leg, then re-plan")
            drive_straight(bus, pose, short, pose.h, max_speed=SERVO_RUN_SPEED)
            break
        else:
            raise RuntimeError("No acceptable forward heading within correction limit; stopped")
    if math.hypot(x - pose.x, y - pose.y) >= ARRIVE_TOL:
        raise RuntimeError("Guarded waypoint not reached; stopped")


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
    if not NO_SERVO:
        # Anchor the map only on a pair of mutually consistent first-post pings.
        groups = [[d for d in valid if abs(d-v) <= LOC_CONFIRM_TOL] for v in valid]
        valid = max(groups, key=len)
        if len(valid) < 2 or max(valid)-min(valid) > LOC_CONFIRM_TOL:
            raise RuntimeError("First post readings inconsistent; cannot initialize map")
    distance = (valid[len(valid) // 2] if len(valid) % 2 else
                (valid[len(valid) // 2 - 1] + valid[len(valid) // 2]) / 2.0)
    x, y = post_position(pose, distance, 0.0)
    print(f"  POST 1 at {distance:.1f} cm straight ahead -> world ({x:.1f}, {y:.1f})")
    return x, y


class PostNotFound(RuntimeError):
    """Valid communications but no acceptable landmark observation."""


@track("scanning")
def locate_post(bus, scanner, pose, expected=None, scan_side=None, post_index=None):
    """Locate a post; in servo mode try the planned side, then its opposite.

    Keep the same distance/cluster filters on both sides. A successful fallback
    changes the measured post location, not the planned passing side or heading.
    Communication errors still abort rather than being treated as a missing post.
    """
    if expected is None:
        centre, half = 0.0, FIRST_SWEEP_HALF
        d_lo, d_hi = MIN_SCAN_RANGE, MAX_SCAN_RANGE
    else:
        dist, centre = expected_view(pose, *expected)
        half = NEXT_SWEEP_HALF
        tol = LOC_MAX_RANGE_WINDOW if pose.filter is not None else RANGE_TOL
        d_lo, d_hi = max(MIN_SCAN_RANGE, dist - tol), dist + tol
        if pose.filter is not None:
            d_hi = min(MAX_SCAN_RANGE, d_hi)
        print(f"  expecting a post near {dist:.0f} cm, bearing {centre:+.0f} deg")
    step = SWEEP_STEP_FIRST if expected is None else SWEEP_STEP
    if NO_SERVO:
        attempts = [None] * SCAN_TRIES
    else:
        if expected is None:
            raise RuntimeError("Servo post search needs an expected side; use first-post forward check")
        if scan_side not in (-1, 1):
            raise RuntimeError("Expected slalom scan side was not supplied")
        # Always try both sides at most once, expected side first.
        # The physical servo sign is handled separately in Scanner.look().
        attempts = [scan_side, -scan_side]

    for i, active_side in enumerate(attempts):
        h0 = pose.h
        if NO_SERVO:
            readings = sweep_body(bus, pose, scanner, centre, half, step)
        else:
            label = "planned" if i == 0 else "opposite-side fallback"
            print(f"  {label} scan: {'RIGHT' if active_side == 1 else 'LEFT'} "
                  f"(odometry bearing {centre:+.1f} deg)")
            readings = sweep_side(scanner, active_side, SIDE_SWEEP_STEP)
        found = find_post(readings, d_lo, d_hi)
        if found:
            dist, bearing = found
            if pose.filter is not None:
                # Require real adjacent returns and repeat the candidate bearing.
                nearby = [(a,d) for a,d in readings if d is not None and d_lo <= d <= d_hi
                          and abs(d-dist) <= CLUSTER_TOL and abs(a-bearing) <= MAX_CLUSTER_DEG/2]
                if not any(abs(a-b) <= SIDE_SWEEP_STEP+0.1 and a != b for a,_ in nearby for b,_ in nearby):
                    print("  rejected: no adjacent consistent raw returns")
                    continue
                confirm = [scanner.look(bearing) for _ in range(3)]
                scanner.look(0)
                valid = sorted(d for d in confirm if d is not None and d_lo <= d <= d_hi and abs(d-dist) <= LOC_CONFIRM_TOL)
                if len(valid) < 2 or max(valid)-min(valid) > LOC_CONFIRM_TOL:
                    print("  rejected: repeat sonar readings inconsistent")
                    continue
                dist = sum(valid)/len(valid)
                edge = any(abs(a) <= SIDE_SWEEP_STEP or abs(a) >= SIDE_SWEEP_LIMIT-SIDE_SWEEP_STEP for a,_ in nearby)
                if not pose.filter.observe(post_index,dist,bearing,edge):
                    continue
                return pose.filter.post(post_index)
            if NO_SERVO:        # post lies along the ray from the robot centre
                a = math.radians(h0 + bearing)
                r = SENSOR_FWD + dist + POST_RADIUS
                x, y = pose.x + r * math.cos(a), pose.y + r * math.sin(a)
            else:
                x, y = post_position(pose, dist, bearing)
            print(f"  POST at {dist:.0f} cm, bearing {bearing:+.0f} deg -> world ({x:.0f}, {y:.0f})")
            if not NO_SERVO and i > 0:
                print("  POST recovered on opposite side; using measured position")
            return x, y
        if i + 1 < len(attempts):
            if NO_SERVO:
                print("  nothing found, rescanning")
            else:
                print("  no valid post on expected side; checking the opposite side")
    if not NO_SERVO:
        raise PostNotFound("Post not found on either side (-45 to +45 deg)")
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
    In servo localization mode integrate the measured arc without snapping to
    its ideal endpoint. Dry and noservo retain their legacy endpoint heuristic.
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
    previous = start
    arc_heading = lx = ly = 0.0

    def arc_angle(a,b):
        d=encoder_delta(a,b)
        return sum(sign*d[i]*90.0/ARC_COUNTS_PER_90[i] for i,sign in enumerate((1,1,-1,-1)))/4.0

    def integrate(current):
        nonlocal previous,arc_heading,lx,ly
        dh=arc_angle(previous,current)
        ds=distance_travelled(previous,current)
        mid=math.radians(arc_heading+dh/2)
        lx+=ds*math.cos(mid)
        ly+=ds*math.sin(mid)
        arc_heading+=dh
        previous=current

    watch = Watchdog()
    target = abs(target_angle)
    lead = min(ARC_COAST_DEG, target / 2.0)
    try:
        while True:
            current = read_encoders(bus)
            integrate(current)
            turned = direction * arc_angle(start,current)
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
    integrate(end)
    actual = arc_heading
    if pose.filter is not None:
        pose.motion(distance_travelled(start,end), actual, "arc", (lx,ly))
        print(f"  arc heading change {actual:+.1f} deg (target {target_angle:+.1f}); "
              f"encoder endpoint ({pose.x:.1f}, {pose.y:.1f}), no ideal-position reset")
        return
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
    if N < 1:
        raise ValueError("Number of posts must be positive")
    posts = [None] * N
    sides = [1 if k % 2 == 0 else -1 for k in range(N)]    # outbound: right, left, right, ...

    def measure(k, expected=None, scan_side=None):
        if known:
            return known[k]
        if k == 0 and expected is None:
            return locate_first_post(scanner, pose)
        if pose.filter is not None:
            expected = pose.filter.post(k)
        result = locate_post(bus, scanner, pose, expected=expected, scan_side=scan_side, post_index=k)
        if pose.filter is not None:
            for j in pose.filter.seen:
                posts[j] = pose.filter.post(j)
        return result

    def move(x, y, avoid_side=None):
        obstacles = tuple(p for p in posts if p is not None)
        go_to(bus, pose, x, y, scanner=None if known else scanner,
              avoid_side=avoid_side, obstacles=obstacles)

    def pass_post(k, side, direction, loop=False):
        """Drive past post k on `side` (+1 = +y side). direction +1 = outbound, -1 = returning."""
        px, py = posts[k]
        radius = LOOP_R if loop else LATERAL
        lane = py + side * radius
        print(f"\nPOST {k + 1}/{N} ({'outbound' if direction > 0 else 'returning'}): "
              f"lane y = {lane:.0f}{', then semicircle round it' if loop else ''}")
        move(px - direction * ENTRY_DIST, lane, avoid_side=side * direction)  # lane start
        turn_to(bus, pose, 0.0 if direction > 0 else 180.0)           # face along the line of posts
        nxt = k + direction
        if 0 <= nxt < N:                                              # look at the next post from here (>1 m)
            prior = posts[nxt] if posts[nxt] else (px + direction * POST_SPACING, py)
            # The next post is on the opposite side from the cart's lane,
            # expressed relative to the direction the cart is facing.
            posts[nxt] = measure(nxt, prior, scan_side=-side * direction)
            # The observation may move both our pose and the current post.
            px, py = posts[k]
            lane = py + side * radius
        if loop:
            move(px, lane)                                           # level with the post
            continuous_arc(bus, pose, px, py, side, radius)
        else:
            move(px + direction * EXIT_DIST, lane)                    # drive past the post

    print("\nPOST 1: scanning from the start line")
    posts[0] = measure(0)
    first_seen_outbound = posts[0]
    if not known and not NO_SERVO:
        pose.filter = LandmarkFilter(pose, posts[0], N)
        print(f"  joint localization enabled; soft {POST_SPACING:g} cm straight-line map initialized")

    for k in range(N - 1):                                            # outbound slalom
        pass_post(k, sides[k], +1)
    pass_post(N - 1, sides[N - 1], +1, loop=True)                     # semicircle round the last post

    print("\nRETURN")
    turn_to(bus, pose, 180.0)                                         # now beside the last post, facing home
    if N > 1:
        posts[N - 2] = measure(N - 2, posts[N - 2], scan_side=-sides[N - 1])                   # re-measure from >1 m (also absorbs drift)
    move(posts[N - 1][0] - EXIT_DIST, pose.y)                         # run clear of the last post first
    for k in range(N - 2, -1, -1):                                    # slalom back: opposite side of each post
        pass_post(k, -sides[k], -1)

    # With joint localization the world origin stays fixed. Legacy modes retain
    # the original home-shift heuristic.
    home = (0.0, 0.0)
    if N > 1 and pose.filter is None:
        home = (posts[0][0] - first_seen_outbound[0], posts[0][1] - first_seen_outbound[1])
    print(f"\nHOME: going to ({home[0]:.0f}, {home[1]:.0f})")
    move(*home)
    turn_to(bus, pose, 0.0)                                           # face the posts again, ready to repeat
    print(f"\nDONE. Estimated position ({pose.x:.0f}, {pose.y:.0f}), heading {pose.h:.0f}")


# =========================================================
# ROLLING SLALOM -- experimental; original 'run' remains available
# =========================================================
class RollingSonar:
    """One outstanding Arduino request, polled without blocking the motor loop."""
    def __init__(self, scanner):
        self.scanner = scanner
        self.ser = scanner.ser
        self.old_timeout = self.ser.timeout
        self.old_write_timeout = self.ser.write_timeout
        self.pending = None
        self.buf = b''
        self.active = False
        self.front_time = None
        self.front_distance = None
        self.front_pose = None

    def resume(self):
        self.ser.timeout = 0
        self.ser.write_timeout = 0.2
        self.buf = b''
        self.pending = None
        self.active = True
        self.front_time = None
        self.front_distance = None
        self.front_pose = None

    def request(self, angle, pose, target=None):
        if self.pending is not None:
            raise RuntimeError('Overlapping sonar requests')
        angle = int(round(angle))
        commanded = angle * SERVO_DIRECTION
        if abs(angle) > SIDE_SWEEP_LIMIT:
            raise RuntimeError('Rolling sonar angle outside limit')
        self.ser.write(f'P,{commanded}\n'.encode('ascii'))
        self.pending = (angle, commanded, target, time.monotonic(), (pose.x, pose.y, pose.h))

    def poll(self, pose):
        if self.pending is None:
            return None
        angle, cmd, target, sent, before = self.pending
        n = self.ser.in_waiting
        if n:
            self.buf += self.ser.read(n)
        if len(self.buf) > 1024:
            raise RuntimeError('Rolling sonar framing error')
        while b'\n' in self.buf:
            raw, self.buf = self.buf.split(b'\n', 1)
            parts = raw.decode('ascii', errors='ignore').strip().split(',')
            if len(parts) != 3 or parts[0] != 'R':
                continue
            if float(parts[1]) != cmd:
                continue
            d = None if parts[2] == 'NONE' else float(parts[2])
            if d is not None and (not math.isfinite(d) or d <= 0):
                raise RuntimeError('Invalid rolling sonar range')
            now = time.monotonic()
            if now - sent > SNAKE_PING_TIMEOUT:
                raise RuntimeError('Rolling sonar reply too late; stopped')
            self.pending = None
            if target is None:
                # Use request time as conservative age, not time the reply arrived.
                self.front_time, self.front_distance = sent, d
            elif d is not None and d <= MIN_SCAN_RANGE:
                raise RuntimeError(f'Rolling side echo {d:.1f} cm; stopped')
            mid = Pose()
            mid.x = (before[0] + pose.x)/2
            mid.y = (before[1] + pose.y)/2
            mid.h = before[2] + wrap(pose.h-before[2])/2
            span = math.hypot(pose.x-before[0], pose.y-before[1])
            rotation = abs(wrap(pose.h-before[2]))
            if target is None:
                self.front_pose = mid
            return angle, target, d, mid, span, rotation
        if time.monotonic() - sent > SNAKE_PING_TIMEOUT:
            raise RuntimeError('Rolling sonar timeout; stopped')
        return None

    def pause(self, pose):
        """Call only with motors stopped. Drain pending request before blocking scans."""
        try:
            while self.pending is not None:
                self.poll(pose)
                time.sleep(0.01)
        finally:
            self.restore()

    def restore(self):
        if self.active:
            self.ser.timeout = self.old_timeout
            self.ser.write_timeout = self.old_write_timeout
            self.active = False


class MovingObservation:
    """Combine pings using each ping's estimated pose, not a stationary sweep.

    Range residuals are transported approximately to the current pose. Bearing
    is used only when the angular cluster has observed edges on both sides.
    An unbracketed cluster updates range only, with inflated measurement noise.
    """
    def __init__(self, index):
        self.index = index
        self.samples = []
        self.offset_index = 0
        self.done = False
        self.offsets = (0, -12, 12, -24, 24, 0, -9, 9)

    def angle(self, pose, advance=True):
        if self.done or self.index is None or self.offset_index >= len(self.offsets):
            return None
        r,b,_ = pose.filter.measurement(self.index)
        if not 65 <= r <= 180 or abs(b) > SIDE_SWEEP_LIMIT:
            return None
        # While the chassis is steering, use its current relative bearing.
        # Never deliberately scan the other side of the chassis in this pass.
        off = self.offsets[self.offset_index]
        low, high = (-SIDE_SWEEP_LIMIT, 0) if b < 0 else (0, SIDE_SWEEP_LIMIT)
        angle = max(low, min(high, round(b+off)))
        # The current post can occlude the following post during the approach.
        # Do not sweep toward a closer mapped post, especially inside the blind range.
        for k in range(pose.filter.count):
            if k == self.index:
                continue
            other_r, other_b = expected_view(pose,*pose.filter.post(k))
            if other_r < r-15 and abs(wrap(angle-other_b)) < 24:
                return None
        if advance:
            self.offset_index += 1
        return angle

    def add(self, result, pose):
        angle, index, d, mid, span, rotation = result
        if self.done or self.index is None or index != self.index:
            return False
        if span > SNAKE_PING_MAX_TRAVEL or rotation > SNAKE_PING_MAX_TURN:
            print(f'  moving ping discarded: motion during ping {span:.1f} cm / {rotation:.1f} deg')
            return False
        er, eb = expected_view(mid, *pose.filter.post(index))
        offset = wrap(angle-eb)
        if abs(offset) > 28 or not 60 <= er <= 190:
            return False
        valid = (d is not None and MIN_SCAN_RANGE <= d <= MAX_SCAN_RANGE and abs(d-er) <= RANGE_TOL)
        residual = d-er if valid else None
        # Reject plausible-looking returns from a nearer mapped post.
        for k in range(pose.filter.count):
            if k == index:
                continue
            other_r, other_b = expected_view(mid,*pose.filter.post(k))
            if other_r < er-15 and abs(wrap(angle-other_b)) < 24:
                return False
        self.samples.append((offset, residual))
        print(f'  moving P{index+1}: servo {angle:+d}, range {d}, predicted {er:.1f}, offset {offset:+.1f}')
        good = [(a,v) for a,v in self.samples if v is not None]
        groups = [[(a,v) for a,v in good if abs(v-r) <= LOC_CONFIRM_TOL/2] for _,r in good]
        if not groups:
            return False
        cluster = max(groups, key=len)
        angles = [a for a,_ in cluster]
        if len(cluster) < 2 or max(angles)-min(angles) < 7:
            return False
        # Two agreeing samples can support a cautious RANGE-only correction.
        # Never infer a precise bearing from two hits within a broad echo.
        early_range = len(cluster) == 2
        if early_range and (max(abs(a) for a in angles)>18 or
                            max(abs(v) for _,v in cluster)>15):
            return False
        bad = [a for a,v in self.samples if v is None]
        bracketed = not early_range and any(a < min(angles) for a in bad) and any(a > max(angles) for a in bad)
        # Prefer an angular estimate when we have seen both edges. Otherwise
        # wait until the small sweep has finished and perform a range-only fix.
        if not bracketed and not early_range and self.offset_index < 5:
            return False
        residuals = sorted(v for _,v in cluster)
        rr = residuals[len(residuals)//2]
        rb = sum(angles)/len(angles)
        er,eb,_ = pose.filter.measurement(index)
        distance = er+rr
        if not MIN_SCAN_RANGE <= distance <= MAX_SCAN_RANGE:
            return False
        accepted = pose.filter.observe(index, distance, wrap(eb+rb), edge=True,
                                      range_only=not bracketed, noise_scale=2.4 if early_range else 1.7)
        if accepted:
            self.done = True
            print(f'  moving localization accepted for P{index+1} ({"range + bearing" if bracketed else "range only"})')
        else:
            self.samples.clear()
        return accepted


def snake_path(start, end, heading, direction):
    """Smooth cubic with a horizontal end tangent, in course coordinates."""
    x0,y0 = start
    x1,y1 = end
    span = direction*(x1-x0)
    if span <= 0:
        raise RuntimeError('Snake target not ahead along course')
    base = 0 if direction == 1 else 180
    err = wrap(heading-base)
    if abs(err) > 65:
        raise RuntimeError('Snake heading too far from course direction')
    m0 = direction*math.tan(math.radians(err))
    # Cubic Hermite, slope is dy per positive course progress.
    def point(u):
        u = max(0., min(1., u))
        y = (2*u**3-3*u**2+1)*y0+(u**3-2*u**2+u)*span*m0+(-2*u**3+3*u**2)*y1
        return x0+direction*span*u, y
    return point, span


def snake_obstacles(pose):
    # Include both seen landmarks and the soft-prior locations of unseen posts.
    return [pose.filter.post(i) for i in range(pose.filter.count)]


def snake_plan(pose, end, direction):
    point, span = snake_path((pose.x,pose.y),end,pose.h,direction)
    obstacles = snake_obstacles(pose)
    need = ROBOT_RADIUS+POST_RADIUS+VERIFY_GEOMETRY_MARGIN
    # Dense sampling with an extra 0.5 cm allowance for between-sample distance.
    steps = max(100, math.ceil(span*4))
    gap = _closest([point(i/steps) for i in range(steps+1)],obstacles)
    if gap < need+0.5:
        raise RuntimeError(f'Snake planned curve too close: {gap:.1f} cm vs {need+0.5:.1f}; stopped')
    return point, span, pose.x


def snake_lookahead(point, span, x0, pose, direction):
    progress = max(0., direction*(pose.x-x0))
    # Look ahead beyond the apex on its tangent. Avoid shrinking the pursuit
    # distance to zero, which would command a sharp turn at the waypoint.
    u = (progress+SNAKE_LOOKAHEAD)/span
    tx,ty = point(u)
    if u > 1:
        tx += direction*(u-1)*span
    a = math.radians(pose.h)
    dx,dy = tx-pose.x,ty-pose.y
    forward = dx*math.cos(a)+dy*math.sin(a)
    lateral = -dx*math.sin(a)+dy*math.cos(a)
    if forward <= 1:
        raise RuntimeError('Snake pursuit target not forward; stopped')
    curvature = 2*lateral/max(1.,dx*dx+dy*dy)
    return curvature, progress


def snake_arc_clear(pose, curvature, length, obstacles):
    """Check the short predicted chassis-centre arc, not just the target point."""
    a = math.radians(pose.h)
    need = ROBOT_RADIUS+POST_RADIUS+VERIFY_GEOMETRY_MARGIN+0.5
    for i in range(21):
        s = length*i/20
        if abs(curvature) < 1e-8:
            dx,dy = s*math.cos(a),s*math.sin(a)
        else:
            dx = (math.sin(a+curvature*s)-math.sin(a))/curvature
            dy = (math.cos(a)-math.cos(a+curvature*s))/curvature
        if any(math.hypot(pose.x+dx-px,pose.y+dy-py)<need for px,py in obstacles):
            return False
    return True


def rolling_integrate(bus, pose, previous):
    current = read_encoders(bus)
    ds = distance_travelled(previous,current)
    dh = sum(sign*d*90/c for sign,d,c in zip((1,1,-1,-1),encoder_delta(previous,current),ARC_COUNTS_PER_90))/4
    pose.motion(ds,dh,'rolling')
    return current, ds


def rolling_stop(bus, pose, previous, sonar):
    stop(bus)
    # Account for the actual coast before changing the reference pose.
    until = time.monotonic()+SETTLE
    while time.monotonic() < until:
        previous,_ = rolling_integrate(bus,pose,previous)
        if sonar.active:
            sonar.poll(pose)
        time.sleep(SAMPLE)
    previous,_ = rolling_integrate(bus,pose,previous)
    sonar.pause(pose)
    return previous


def stopping_horizon(v):
    return max(MIN_SCAN_RANGE, v*SNAKE_FRONT_MAX_AGE + v*v/(2*SNAKE_ASSUMED_BRAKE) + 15.)


def speed_for_echo(distance, velocity, command):
    """Reduce the motor command proactively using the existing braking model.

    The measured velocity/command ratio is local and provisional. Never use
    this to increase a command or to permit travel inside the blind region.
    """
    if distance is None:
        return DRIVE_SPEED
    if distance <= MIN_SCAN_RANGE:
        return 0.
    a = SNAKE_ASSUMED_BRAKE
    t = SNAKE_FRONT_MAX_AGE
    room = max(0., distance-15.-SNAKE_RANGE_RESERVE)
    allowed_v = max(0., math.sqrt((a*t)**2+2*a*room)-a*t)
    # At standstill start from SLOW_SPEED, rather than guessing a high speed.
    units_per_cm_s = command/max(velocity,1.) if command > 0 else 12.
    units_per_cm_s = max(8.,min(18.,units_per_cm_s))
    return min(DRIVE_SPEED, max(SLOW_SPEED, allowed_v*units_per_cm_s))


def matching_front_post(sonar, pose):
    """Unique association only, using pose at ping midpoint, not current pose."""
    if sonar.front_pose is None or sonar.front_distance is None:
        return None
    d = sonar.front_distance
    if not MIN_SCAN_RANGE < d <= MAX_SCAN_RANGE:
        return None
    candidates = []
    for k in range(pose.filter.count):
        r,b = expected_view(sonar.front_pose,*pose.filter.post(k))
        if abs(r-d)<=SNAKE_ECHO_MATCH_TOL and abs(b)<=SNAKE_ECHO_MATCH_ANGLE:
            candidates.append(k)
    return candidates[0] if len(candidates)==1 and candidates[0] in pose.filter.seen else None


def stationary_front_sample(scanner, sonar, pose):
    """Refresh front evidence with the chassis stopped, before resuming."""
    vals = [scanner.look(0) for _ in range(FORWARD_CHECK_READINGS)]
    known = [d for d in vals if d is not None]
    distance = min(known) if known else None
    print(f'  stationary forward recheck: {vals}')
    if distance is not None and distance <= MIN_SCAN_RANGE:
        raise RuntimeError('Forward obstacle remains within unreliable near range; stopped')
    sonar.resume()
    sonar.front_time = time.monotonic()
    sonar.front_distance = distance
    mid = Pose()
    mid.x,mid.y,mid.h = pose.x,pose.y,pose.h
    sonar.front_pose = mid
    sonar.request(0,pose)


@track("scanning")
def targeted_fix(scanner, pose, index):
    """Fast stationary range-only fix at predicted bearing; full sweep if missed.

    Use range-only because the observed broad echo need not bracket its centre.
    Keep the full existing association and innovation checks.
    """
    r,b,_ = pose.filter.measurement(index)
    if not MIN_SCAN_RANGE<=r<=MAX_SCAN_RANGE or abs(b)>SIDE_SWEEP_LIMIT:
        return False
    side = -1 if b<0 else 1
    # Restrict to expected side, start at the predicted bearing.
    lo,hi = (-SIDE_SWEEP_LIMIT,0) if side<0 else (0,SIDE_SWEEP_LIMIT)
    angles = sorted(set(max(lo,min(hi,round(b+a))) for a in
                        (0,-SNAKE_TARGET_SWEEP_STEP,SNAKE_TARGET_SWEEP_STEP,-2*SNAKE_TARGET_SWEEP_STEP,2*SNAKE_TARGET_SWEEP_STEP,-SNAKE_TARGET_SWEEP_HALF,SNAKE_TARGET_SWEEP_HALF)),
                    key=lambda a:abs(a-b))
    good = []
    for angle in angles:
        d = scanner.look(angle)
        if d is not None and MIN_SCAN_RANGE<=d<=MAX_SCAN_RANGE and abs(d-r)<=RANGE_TOL:
            good.append((angle,d))
        # At least three adjacent or nearby consistent readings, then confirm.
        if len(good)>=3:
            group = [v for a,v in good if abs(a-angle)<=12 and abs(v-d)<=LOC_CONFIRM_TOL/2] if d is not None else []
            if len(group)>=3 and max(group)-min(group)<=LOC_CONFIRM_TOL/2:
                best = sorted(group)[len(group)//2]
                confirm = [scanner.look(angle) for _ in range(2)]
                if all(v is not None and MIN_SCAN_RANGE<=v<=MAX_SCAN_RANGE and abs(v-best)<=LOC_CONFIRM_TOL/2 for v in confirm):
                    scanner.look(0)
                    if pose.filter.observe(index,(best+sum(confirm))/3,angle,edge=True,range_only=True,noise_scale=1.8):
                        print(f'  targeted stationary localization P{index+1} accepted (range only)')
                        return True
                    return False
    scanner.look(0)
    return False


def search_pivot(bus, pose, heading):
    # A pivot sweeps the entire chassis. Never pivot when the mapped clearance
    # is already marginal, or blindly translate while searching for a post.
    need = ROBOT_RADIUS+POST_RADIUS+VERIFY_GEOMETRY_MARGIN+SNAKE_SEARCH_PIVOT_MARGIN
    if any(math.hypot(pose.x-px,pose.y-py)<need for px,py in snake_obstacles(pose)):
        raise RuntimeError('Insufficient mapped clearance for search pivot; stopped')
    error = wrap(heading-pose.h)
    if abs(error)>2.5:
        turn_by(bus,pose,error)


def recover_post(bus, scanner, pose, index, direction, side, prefer_full=False):
    """After reaching a post apex: targeted scan, both sides, bounded chassis search."""
    if not prefer_full and targeted_fix(scanner,pose,index):
        return
    try:
        locate_post(bus,scanner,pose,expected=pose.filter.post(index),scan_side=side,post_index=index)
        return
    except PostNotFound:
        pass
    origin = pose.h
    _,bearing,_ = pose.filter.measurement(index)
    # Turn toward the predicted post first; then try the other direction.
    sign = -1 if bearing<0 else 1
    if abs(bearing)<5:
        sign = side
    for offset in (sign*SNAKE_SEARCH_TURN,-sign*SNAKE_SEARCH_TURN):
        print(f'  post search recovery: chassis toward {origin+offset:+.1f} deg')
        search_pivot(bus,pose,origin+offset)
        _,b,_ = pose.filter.measurement(index)
        scan_side = -1 if b<0 else 1
        try:
            locate_post(bus,scanner,pose,expected=pose.filter.post(index),scan_side=scan_side,post_index=index)
            break
        except PostNotFound:
            if targeted_fix(scanner,pose,index):
                break
            continue
    else:
        raise PostNotFound('Post not found after both servo sides and bounded chassis turns; stopped')
    # Rejoin the tangent so the next cubic is not forced into a tight turn.
    base = 0. if direction==1 else 180.
    if abs(wrap(base-pose.h))>15:
        search_pivot(bus,pose,base)


@track("rolling")
def rolling_segment(bus, scanner, sonar, pose, endpoint, direction, next_index,
                    must_stop, previous, command):
    """Move to a post apex and search for the following post concurrently."""
    end = endpoint()
    print(f'  snake toward ({end[0]:.1f},{end[1]:.1f}), look ahead for {"none" if next_index is None else "P"+str(next_index+1)}')
    point,span,x0 = snake_plan(pose,end,direction)
    distance_limit = span*2+80
    obs = MovingObservation(next_index)
    if not sonar.active:
        stationary_front_sample(scanner,sonar,pose)
    watch = Watchdog()
    total = 0.
    last = time.monotonic()
    # A rolling handoff is not a start from rest. Use a conservative initial
    # velocity estimate until the next encoder samples refine it.
    velocity = command/12. if command else 0.
    last_log = last
    rechecks = 0
    close_logged = False
    # Always alternate a side ping with a forward ping. At most one request in flight.
    while True:
        previous,ds = rolling_integrate(bus,pose,previous)
        now = time.monotonic()
        dt = max(0.001, now-last)
        last = now
        total += max(0.,ds)
        velocity = 0.7*velocity+0.3*max(0.,ds/dt)
        result = sonar.poll(pose)
        if result is not None and result[1] == next_index and next_index is not None:
            if obs.add(result,pose):
                end = endpoint()
                if direction*(end[0]-pose.x) > ARRIVE_TOL:
                    point,span,x0 = snake_plan(pose,end,direction)
                else:
                    # The correction moved us to the apex; stop or advance only
                    # if both coordinate and clearance checks agree below.
                    pass
        # Check freshness and close echoes before allowing a rolling handoff.
        if now-sonar.front_time > SNAKE_FRONT_MAX_AGE:
            raise RuntimeError('No fresh forward sonar report; stopped')
        if sonar.front_distance is not None and sonar.front_distance <= MIN_SCAN_RANGE:
            raise RuntimeError(f'Forward echo {sonar.front_distance:.1f} cm in unreliable near range; stopped')
        remain = direction*(end[0]-pose.x)
        lateral_error = abs(end[1]-pose.y)
        stopping = must_stop or (next_index is not None and not obs.done)
        if remain <= SNAKE_APEX_TOL:
            if lateral_error > SNAKE_APEX_Y_TOL or remain < -SNAKE_APEX_Y_TOL:
                raise RuntimeError(f'Snake missed apex: forward {remain:.1f}, lateral {lateral_error:.1f}; stopped')
            if not segment_clear(pose,0,pose.h,snake_obstacles(pose)):
                raise RuntimeError('Insufficient estimated clearance at apex')
            if stopping:
                previous = rolling_stop(bus,pose,previous,sonar)
                command = 0.
                if math.hypot(pose.x-end[0],pose.y-end[1]) > SNAKE_STOP_TOL:
                    raise RuntimeError('Snake stopped outside apex tolerance')
            print(f'  snake apex reached ({pose.x:.1f},{pose.y:.1f}), heading {pose.h:.1f}; {"stopped" if stopping else "rolling"}')
            return previous, command, obs.done
        # Curved-path clearance and forward echoes work together. Never waive
        # the blind-range stop or accept a communication failure as clearance.
        horizon = stopping_horizon(velocity)
        d = sonar.front_distance
        matched = matching_front_post(sonar,pose)
        close = d is not None and d <= max(horizon + SNAKE_RANGE_RESERVE,
                                           SNAKE_CLOSE_RELEASE_CM if close_logged else 0.)
        if d is not None and d <= horizon and matched is None:
            if rechecks >= SNAKE_RECHECK_LIMIT:
                raise RuntimeError('Unexplained forward echo persists after rechecks; stopped')
            print(f'  unexplained forward echo {d:.1f} cm / horizon {horizon:.1f}; pausing to reassess')
            previous = rolling_stop(bus,pose,previous,sonar)
            rechecks += 1
            stationary_front_sample(scanner,sonar,pose)
            command,velocity = 0.,0.
            end = endpoint()
            if direction*(end[0]-pose.x)>SNAKE_APEX_TOL:
                point,span,x0 = snake_plan(pose,end,direction)
            last = time.monotonic()
            watch.last = last
            continue
        watch.check(total)
        if total > distance_limit:
            raise RuntimeError('Snake segment distance limit; stopped')
        curvature,_ = snake_lookahead(point,span,x0,pose,direction)
        ratio = curvature*ARC_TRACK/2
        if abs(ratio) > SNAKE_MAX_RATIO:
            raise RuntimeError(f'Snake curvature too tight ({ratio:.2f}); stopped')
        # Check at least the distance needed to brake from the measured speed.
        check_length = max(10.,velocity*0.5+5., velocity*0.15+velocity**2/(2*SNAKE_ASSUMED_BRAKE)+3.)
        if not snake_arc_clear(pose,curvature,check_length,snake_obstacles(pose)):
            raise RuntimeError('Predicted rolling arc too close to post; stopped')
        desired = min(SNAKE_CRUISE, SNAKE_CURVE_SPEED if abs(ratio)>0.18 else SNAKE_CRUISE)
        if min(math.hypot(pose.x-px,pose.y-py) for px,py in snake_obstacles(pose)) < 100:
            desired = min(desired,SNAKE_NEAR_POST_SPEED)
        # Slow only when an actual side measurement is possible/in flight.
        scan_angle = obs.angle(pose,advance=False) if not obs.done else None
        side_pending = sonar.pending is not None and sonar.pending[2] is not None
        if scan_angle is not None or side_pending:
            desired = min(desired,SNAKE_SCAN_SPEED)
        desired = min(desired,speed_for_echo(d,velocity,command))
        if close and matched is not None:
            # The echo agrees with one observed post and the planned and local
            # swept arcs have passed clearance checks. Decelerate, do not abort.
            # Subtract displacement since the ping midpoint for the immediate
            # braking check (the longer governor horizon already covers age).
            travelled = (math.hypot(pose.x-sonar.front_pose.x,pose.y-sonar.front_pose.y)
                         if sonar.front_pose is not None else 0.)
            if d-travelled <= velocity*0.15+velocity**2/(2*SNAKE_ASSUMED_BRAKE)+15.:
                raise RuntimeError('Insufficient immediate braking clearance; stopped')
            desired = min(desired,SNAKE_CLOSE_SPEED)
            if not close_logged:
                print(f'  mapped P{matched+1} forward echo {d:.1f} cm / horizon {horizon:.1f}; slowing along checked curve')
                close_logged = True
        else:
            close_logged = False
        if stopping:
            fraction = max(0.,min(1.,(remain-SNAKE_APEX_TOL)/SNAKE_BRAKE_CM))
            desired = min(desired,SLOW_SPEED+fraction*(desired-SLOW_SPEED))
        command = min(desired,command+SNAKE_ACCEL*dt) if command else min(desired,SLOW_SPEED)
        left,right = command*(1+ratio),command*(1-ratio)
        scale = min(1.,DRIVE_SPEED/max(left,right,1.))
        drive(bus,left*scale,right*scale)
        if sonar.pending is None:
            # After any side request, take a front reading; otherwise try a side ping.
            angle = obs.angle(pose) if (result is not None and result[1] is None
                                        and velocity <= SNAKE_SCAN_MAX_VELOCITY
                                        and command <= SNAKE_SCAN_SPEED) else None
            if angle is not None:
                sonar.request(angle,pose,next_index)
            else:
                sonar.request(0,pose)
        if now-last_log >= 1.0:
            print(f'  rolling ({pose.x:.1f},{pose.y:.1f}) h={pose.h:.1f} speed={command:.0f} front={sonar.front_distance}')
            last_log = now
        time.sleep(SAMPLE)


def run_snake(bus, scanner, count):
    """Experimental servo-only rolling course. Stop/go remains the baseline."""
    if count < 1:
        raise ValueError('Number of posts must be positive')
    pose = Pose()
    pose.rolling_mode = True
    first = locate_first_post(scanner,pose)
    pose.filter = LandmarkFilter(pose,first,count)
    sides = [1 if k%2==0 else -1 for k in range(count)]
    print(f'  snake localization enabled; soft {POST_SPACING:g} cm course map')
    sonar = RollingSonar(scanner)
    previous = read_encoders(bus)
    command = 0.
    moving_fixes = 0
    stationary_fixes = 0

    def apex(k,side,radius):
        x,y = pose.filter.post(k)
        return x,y+side*radius

    def stationary_fix(index, direction, side, prefer_full=False):
        nonlocal previous,command,stationary_fixes
        stationary_fixes += 1
        print(f'  stationary localization P{index+1} (fallback or after turnaround)')
        # The stopped cart should be close to its course tangent. Only pivot
        # when the conservative footprint clearance is adequate.
        base = 0 if direction==1 else 180
        if not segment_clear(pose,0,pose.h,snake_obstacles(pose)):
            raise RuntimeError('Not enough clearance for stationary recovery')
        turn_to(bus,pose,base)
        recover_post(bus,scanner,pose,index,direction,side,prefer_full)
        previous = read_encoders(bus)
        command = 0.

    def leg(k,side,direction,radius,next_index,stop_at_end=False):
        nonlocal previous,command,moving_fixes
        if k not in pose.filter.seen:
            raise RuntimeError(f'Cannot approach unconfirmed P{k+1}')
        previous,command,found = rolling_segment(bus,scanner,sonar,pose,lambda:apex(k,side,radius),direction,next_index,stop_at_end,previous,command)
        if next_index is not None:
            if found:
                moving_fixes += 1
            else:
                stationary_fix(next_index,direction,-side*direction)

    try:
        for k in range(count):
            print(f'\nSNAKE POST {k+1}/{count} (outbound)')
            last = k==count-1
            leg(k,sides[k],1,LOOP_R if last else LATERAL,None if last else k+1,last)
        # Preserve the measured/calibrated arc and stationary relocalization here.
        px,py = pose.filter.post(count-1)
        ax,ay = apex(count-1,sides[-1],LOOP_R)
        if math.hypot(pose.x-ax,pose.y-ay)>ARRIVE_TOL:
            guarded_go_to(bus,pose,ax,ay,scanner,obstacles=snake_obstacles(pose))
        if not segment_clear(pose,0,pose.h,snake_obstacles(pose)):
            raise RuntimeError('Turnaround start too close to pivot')
        for _ in range(3):
            if abs(wrap(-pose.h))<=2.5:
                break
            turn_by(bus,pose,wrap(-pose.h))
        if abs(wrap(-pose.h))>2.5:
            raise RuntimeError('Could not align for turnaround')
        if not segment_clear(pose,0,pose.h,snake_obstacles(pose)):
            raise RuntimeError('Turnaround start too close to post')
        continuous_arc(bus,pose,px,py,sides[-1],LOOP_R)
        print('\nSNAKE RETURN')
        if not segment_clear(pose,0,pose.h,snake_obstacles(pose)):
            raise RuntimeError('Turnaround endpoint too close to pivot')
        turn_to(bus,pose,180.)
        if count>1:
            stationary_fix(count-2,-1,-sides[-1],prefer_full=True)
        previous = read_encoders(bus)
        command = 0.
        for k in range(count-2,-1,-1):
            print(f'\nSNAKE POST {k+1}/{count} (returning)')
            leg(k,-sides[k],-1,LATERAL,k-1 if k>0 else None,False)
        previous,command,_ = rolling_segment(bus,scanner,sonar,pose,lambda:(0.,0.),-1,None,True,previous,command)
        for _ in range(3):
            if abs(wrap(-pose.h))<=3:
                break
            turn_by(bus,pose,wrap(-pose.h))
        if abs(wrap(-pose.h))>3:
            raise RuntimeError('Final heading not reached')
        print(f'\nDONE. Estimated position ({pose.x:.1f}, {pose.y:.1f}), heading {pose.h:.1f}')
    finally:
        try:
            stop(bus)
        finally:
            sonar.restore()
        print(f'SNAKE FIXES: {moving_fixes} moving, {stationary_fixes} stationary (includes post-turnaround fix)')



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
        if num < 1:
            raise ValueError("Number of posts must be positive")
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
            if NO_SERVO or not any(a in args for a in ("left", "right")):
                locate_first_post(scanner, pose)
            else:
                if "left" in args and "right" in args:
                    raise ValueError("Choose only one scan side")
                readings = sweep_side(scanner, -1 if "left" in args else 1, SWEEP_STEP_FIRST)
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
            if "snake" in args:
                if NO_SERVO:
                    raise ValueError("Snake mode requires the servo")
                run_snake(bus, scanner, num)
            else:
                run(bus, scanner, num)
    else:
        print("Usage: slalom.py counts | forward [cm] | turn [deg] | square [pause] | dry [first_cm] [n] "
              "| sonar | scan [left/right] | run [snake]   (+ noservo)")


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