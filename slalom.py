#!/usr/bin/env python3
"""Snake-only slalom controller (v17: rolling concentric arc swept to heading 180, direction-aware clearance, 100 cm + 92 cm course).
Run: python3 slalom.py [number_of_posts]
Also accepts: python3 slalom.py run snake [number_of_posts]
Arduino protocol: P,angle -> R,angle,distance or NONE (115200 baud).
Coordinates: cm; positive heading and bearing point right. Physical servo sign is reversed.
Requires serial, smbus2, numpy. Logs in test_results/snake.
Experimental hardware controller: use a clear supervised test course and physical stop.
"""
import math
import json
import os
import shutil
import signal
import struct
import subprocess
import sys
import time
from datetime import datetime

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
COUNTS_PER_CM = (85.0, 85.0, 85.0, 85.0)          # measured: 5 forward runs
COUNTS_PER_90 = (1437.0, 1437.0, 1437.0, 1437.0)      # measured: 3 x 360 deg turns

# Speeds (board units). Start slow while debugging.
DRIVE_SPEED = 1000
SLOW_SPEED = 100

# =========================================================
# GEOMETRY  --  MEASURE THE ROBOT ITEMS WITH A RULER
# =========================================================
POST_SPACING = 92.0       # centre-to-centre spacing from post 1 onward (remeasured)
FIRST_POST_NOMINAL = 100.0  # start line to post 1; informational, post 1 is measured by locate_first_post
FIRST_ALIGN = False        # (off) at the start, sweep the servo across post 1 to measure how far the robot is NOT aimed at it, and put the course map along the line to post 1
FIRST_ALIGN_SWEEP_DEG = 24 # sweep from -this to +this
FIRST_ALIGN_STEP_DEG = 3
FIRST_ALIGN_TOL_CM = 10.0  # an echo within this of the straight-ahead range counts as "the post"
FIRST_ALIGN_MAX_DEG = 15.0 # more than this off: ask for a re-aim instead of guessing
FIRST_ALIGN_SIGN = 1       # +1: post seen at a positive servo angle means the robot points LEFT of it. Set -1 if `python3 slalom.py align` shows the opposite.
FIRST_ALIGN_ZERO_DEG = 0.0 # what the sweep reads when the CHASSIS is aimed exactly at the post (the servo may not point exactly where the chassis does). Measure it with `align`.
POST_RADIUS = 5.3         # poles are 10.6 cm across
ROBOT_HALF_WIDTH = 7.0    # centre line (left/right divide) to the outside of a tyre
ROBOT_RADIUS = 15.0       # robot centre to its farthest corner (what matters when spinning in place)
SENSOR_FWD = 12.0         # robot centre to the servo pivot, measured forward
MARGIN = 12.0             # extra safety gap, used for lanes AND for the semicircle corners (sim: 10 is thin, 15 is comfortable)   # was 15: lanes 24.3 / arc 32.3 cm. Smaller = shallower diagonals. Never below ~11 (planner needs 22.8 cm centre distance).

LATERAL = POST_RADIUS + ROBOT_HALF_WIDTH + MARGIN   # lane offset from a post's centre
LOOP_R = POST_RADIUS + ROBOT_RADIUS + MARGIN   # robot-centre radius around the post
ARC_TRACK = 19.9          # effective wheel track inferred from the latest 32.9 cm radius test
ARC_SPEED = 400            # turnaround motor command. ARC_TRACK was calibrated at 150; heading error grows with speed (+3 deg at 150, +9 at 300). If the first return fix after the arc is off by more than ~15 cm, step this down to 300 or 200
ARC_R_MIN = ROBOT_RADIUS + POST_RADIUS + 4.0   # closer than this the body could touch the post
ARC_R_MAX = 55.0           # farther than this the start point is not 'beside the post'
ARC_EXIT_DIAGONAL_DEG = 35.0   # leave the arc already pointing down the diagonal to the next apex: heading 180 +/- this (+ when turning right). No second sharp turn after the arc.
ARC_YAW_SLIP = 1.14          # real turn / counted turn during the fast arc (wheel slip under-counts it). The arc stops when COUNTED = wanted / this, and the pose is set to the wanted heading.
ARC_SWEEP_MIN = 150.0      # sanity limits on how far that sweep may be
ARC_SWEEP_MAX = 275.0
ARC_STOP_AND_CENTER = True   # turnaround like the early drafts: STOP level with the last post, face along the course, then drive an exact concentric 180-degree semicircle and stop again. False = the rolling arc that joins without stopping.
ARC_MEASURED_APPROACH = False  # before the semicircle: stop level with the last post, BACK UP ARC_BACKUP_CM, look at the post with the servo (range AND bearing, which also corrects heading), pivot to face along the course, drive forward level with the post again, then arc. The relative position and heading are then measured, not dead-reckoned down a fast diagonal.
ARC_BACKUP_CM = 70.0         # far enough that the post is beyond the sonar's 55 cm blind range (about 62 cm away, 28 deg to the side)
ARC_APPROACH_SPEED = 300
ARC_BACKUP_MARGIN_CM = 10.0   # extra clearance (on top of robot radius + post radius) required from every mapped post along the whole backing path
ARC_ENTRY_HEADING_MAX = 20.0  # max angle between heading and the circle's tangent at arc start
ARC_ANCHOR_XY_SIGMA = 1000.0  # (unused since the heading-only anchor)  # cm, trust in the concentric mirror-image endpoint
ARC_JOIN_TOL_DEG = 4.0     # start the arc as soon as heading is within this of the circle's tangent
ARC_JOIN_R_MIN = LOOP_R - 4.0   # ...and we are this close to the intended arc radius or farther
ARC_JOIN_R_MAX = LOOP_R + 8.0   # ...but not farther than this
ARC_JOIN_BRAKE_LEAD_CM = 15.0   # finish slowing to ARC_SPEED this far before the apex, since we may join early
ARC_ANCHOR_H_SIGMA = 3  # deg, trust in the heading after the arc (open-loop turn, slip varies run to run; the post-arc scan corrects it)
POST_ARC_YAW_BIAS = 0       # deg per 100 cm on the first leg after the arc: the robot keeps rotating the way the arc turned, beyond what the wheel counts show. Set 0 to disable; raise if it still drifts the same way, lower if it overcorrects.
ARC_FIX_AFTER = True      # v3: stop after the arc and scan the post ahead with range AND bearing to re-measure heading (about 2-3 s)
ARC_ANCHOR_MAX_JUMP = 30.0 # cm, bigger disagreement means the arc went wrong

# =========================================================
# SCANNING
# =========================================================
SERVO_LIMIT = 80          # must match ANGLE_LIMIT in the Arduino sketch
SIDE_SWEEP_LIMIT = 45     # servo scans only 0..+45 or 0..-45
SIDE_SWEEP_STEP = 3       # 16 samples rather than 24, including both endpoints
SERVO_DIRECTION = -1      # +1 if P,+angle physically looks right; -1 if reversed
FORWARD_CHECK_READINGS = 2
HOME_OVERSHOOT_CM = 0.0   # drive this far PAST the start line on the way home; the odometry reads about 15 cm long on the return, so the robot stops on the line
HOME_SPEED = 1000
FORWARD_BUFFER_CM = 10.0  # allowance beyond the intended leg, not a measured braking distance
SERVO_BRAKE_CM = 30.0     # ramp down to SLOW_SPEED over the last 30 cm
VERIFY_GEOMETRY_MARGIN = 0.5
MIN_SCAN_RANGE = 55.0     # sonar is unreliable closer than this
NEAR_ECHO_MATCH_ANGLE = 25.0   # deg, wider post association for 46-55 cm echoes (they only slow us)
SIDE_SCAN_START_CM = 120.0     # begin moving side pings once the next post is this close (small = fast diagonals, scan only near the apex)
MEASURE_APEX_STOPS = False       # TEST MODE: stop at every apex and wait for Enter so you can tape-measure the real pose. Set False for normal runs.
POST_ARC_SCAN_START_CM = 160.0 # the first return leg starts scanning for its next post right away: after the arc the heading is least certain
NEAR_MATCH_MIN_CM = 35.0  # an echo this close is accepted ONLY if a mapped post explains it (range and bearing); the sonar sees a post 30-40 deg off-axis at ~45 cm while we pass it
SNAKE_ROLLING_SLACK = 1.5  # cm: the rolling clearance checks may sit this far inside the nominal boundary (pose noise of a cm or two used to stop runs for a 0.2 cm miss)
NEAR_HARD_MIN_CM = 46.0   # below this we never trust an echo; between this and MIN_SCAN_RANGE only if it matches a mapped post
MAX_SCAN_RANGE = 200.0    # first post must be nearer than this
TWO_POST_SCAN = True        # v3: the post-arc sweep also looks for the NEXT post beyond the nearer one
TWO_POST_MAX_RANGE = 260.0  # cm, the far post is accepted out to here (the usual 200 cm limit would hide it)
PLATEAU_TOL = 2.0           # cm, readings this close to the nearest range count as 'the same post' for the bearing
ARC_SCAN_POS_SIGMA = 8.0    # cm, honest uncertainty of x and y right after the arc (the filter was carrying 20 / 53 cm, so it blamed any bearing mismatch on y)
ARC_SCAN_H_SIGMA = 15.0     # deg, honest uncertainty of the heading right after the arc (was 3)
TWO_POST_AGREE_CM = 15.0    # cm, both posts must say the cart is off by about the same amount along the course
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
ROLLING_DIST_GAIN = 1.0  # real / counted distance while driving curves (from `calibrate`); 1.0 = trust COUNTS_PER_CM
# How the robot REALLY moves on a curve, against what the wheel counts say, for each counted curve
# ratio. Ratio = (left - right) / (left + right) wheel travel, + = turning right, - = turning left.
# Columns: ratio, yaw gain (real turn / counted turn), distance gain (real chord / counted chord),
# slip angle in degrees (+ = the robot's ground track points clockwise of where the counts say).
# Measured with `python3 slalom.py calibrate curves` (head measurements converted to the centre).
# Between rows it blends in a straight line; beyond the first and last rows it holds that row.
# Table below is from the 10-trial `calibrate curves` run (Dec 2026): one row per trial, +/-0.14 ... 0.63.
# Beyond the outer rows it holds the last row.
ROLLING_CURVE = (
    (-0.617, 1.142, 1.005, 4.7),
    (-0.420, 1.132, 1.009, 3.5),
    (-0.306, 1.178, 1.011, 5.2),
    (-0.226, 1.123, 0.987, 2.1),
    (-0.138, 1.088, 0.985, 2.1),
    (0.000, 1.000, 1.000, 0.0),
    (0.142, 1.077, 0.980, -1.3),
    (0.237, 1.126, 0.972, -1.9),
    (0.328, 1.138, 1.001, -1.0),
    (0.464, 1.152, 1.001, -0.4),
    (0.628, 1.141, 1.027, 2.2),
)
# Real turn minus counted turn while driving FORWARD, per 100 cm driven (clockwise +).
# 0 = the wheel counts show all the turning. Measured with `calibrate straight`.
ROLLING_YAW_BIAS = 0.0


def rolling_curve(ratio):
    """(yaw gain, distance gain, slip angle deg) for a counted curve ratio, blended between ROLLING_CURVE rows."""
    table = ROLLING_CURVE
    if ratio <= table[0][0]:
        return table[0][1:]
    for r0, r1 in zip(table, table[1:]):
        if ratio <= r1[0]:
            f = (ratio - r0[0]) / (r1[0] - r0[0])
            return tuple(r0[i] + f * (r1[i] - r0[i]) for i in (1, 2, 3))
    return table[-1][1:]


# Rolling controls. These are provisional, not measured limits.
SNAKE_CRUISE = 650
SNAKE_CURVE_SPEED = 550
SNAKE_FIRST_APPROACH_SPEED = 550
SNAKE_ARC_RECOVERY_SPEED = 250
SNAKE_ARC_RECOVERY_LIMIT = 2
SNAKE_ARC_PREVIEW_CM = 5.0
SNAKE_NEAR_POST_SPEED = 600  # cap near mapped posts even between pings
SNAKE_SCAN_SPEED = 300  # provisional ceiling; also bounded by latency and curvature
SNAKE_PIVOT_SPEED = 300
SNAKE_LOOKAHEAD = 20.0
FORWARD_ONLY = True          # v2: the servo stays at 0 while driving. Every ping looks along the heading; no side pings, no scan speed cap. The servo is used only by the stationary recovery scans. False = the side-scanning behaviour of slalom_snake.py.
FORWARD_ARC_SOFT_CM = 6.0     # v2: the rolling clearance check used to STOP the robot just before every apex when the predicted gap was a hair under the requirement (19.2 vs 19.8 cm). Within this many cm of the requirement it now only slows to FORWARD_ARC_SOFT_SPEED and keeps going; worse than that still stops.
FORWARD_ARC_SOFT_SPEED = 300
FORWARD_ROOM_FLOOR = 450      # v2: the curved-path 'room' limit assumes 1.4 s of blindness and braked from 130-280 on every curve past a post. The path was checked clear when planned and odometry tracks it, so room may not slow below this. 0 = old behaviour.
FORWARD_LOST_SIGMA_DEG = 20.0 # v2: after a leg with no forward fix, stop and scan with the servo only if the heading uncertainty is above this (the filter reads about 10 deg after one rolling leg because passing fixes are range-only); otherwise keep rolling on the nominal map
PASS_FIX_MAX_TRAVEL = 25.0    # cm: a forward ping may span this much driving (its range is compared at the ping's midpoint pose, so travel along the beam is accounted for)
SNAKE_APEX_AIM_DEG = 10.0     # each apex is passed already pointing this many degrees toward the next post (0 = old flat tangent). The post is ~14.8 deg off the axis from an apex; the beam is +-7 deg, so 10 keeps it in the beam. The forward ping then sees the next post for the last stretch of the leg and the first stretch of the next.
SNAKE_CLOSE_PATH_MARGIN = 10.0  # cm: a mapped post straight ahead only makes us crawl if the checked curve passes within (required + this) of some post
SNAKE_AIM = [0.0]              # aim for the leg now being planned (set at the start of each rolling_segment; 0 when no post follows)
SNAKE_MAX_RATIO = 0.85
SNAKE_APEX_TOL = 2.0
SNAKE_APEX_Y_TOL = 8.0        # lateral miss allowed when we will stop at the apex
SNAKE_APEX_Y_TOL_ROLLING = 10.0  # when rolling through: next curve replans from wherever we are; apex clearance is still checked
SNAKE_STOP_TOL = 6.0
SNAKE_ACCEL = 650.0
SNAKE_LAUNCH_SECONDS = 1.0   # after a standstill, ramp gently for this long (hard launches in a curve slip the wheels and ruin the odometry)
SNAKE_LAUNCH_ACCEL = 350.0
SNAKE_LAUNCH_SPEED = 400
PASS_FIX_MAX_CM = 130.0         # forward ping at the post we are about to pass counts as a free range fix inside this range
PASS_FIX_MIN_SPACING_CM = 15.0  # cm, a second fix on the same post on one leg needs this much travel since the last one
PASS_FIX_MAX_BEARING = 30.0     # deg, the post must be this close to straight ahead (8 originally; the last run used 30)
PASS_FIX_MAX_RESIDUAL = 20.0    # cm, echo must agree with the prediction this closely
PASS_FIX_NOISE_SCALE = 2.0      # trust it half as much as a stationary range
PASS_FIX_MAX_PER_LEG = 3
SNAKE_BRAKE_CM = 25.0
SNAKE_PING_TIMEOUT = 0.8
SNAKE_FRONT_MAX_AGE = 1.4
SNAKE_PING_MAX_TRAVEL = 10.0
SNAKE_PING_MAX_TURN = 10.0
SNAKE_ASSUMED_BRAKE = 35.0  # cm/s^2, must be measured before raising speed
SNAKE_SCAN_MAX_VELOCITY = 20.0  # cm/s absolute cap, latency/curvature usually lower
SNAKE_SCAN_RTT_FLOOR = 0.45     # s, observed side reply max ~0.44 s
SNAKE_SCAN_RTT_RESERVE = 0.05   # s, extra timing allowance
SNAKE_SCAN_TRAVEL_BUDGET = 9.0  # cm, retain 10 cm hard acceptance limit
SNAKE_SCAN_TURN_BUDGET = 8.0    # deg, retain 10 degree hard acceptance limit
SNAKE_CLOSE_SPEED = 180         # crawl when a mapped post is inside the horizon
SNAKE_CLOSE_RELEASE_CM = 75.0  # hysteresis: avoid accelerating back into the same echo
SNAKE_RANGE_RESERVE = 5.0       # cm additional speed governor buffer
SNAKE_ECHO_MATCH_TOL = 16.0     # cm, conservative map association
SNAKE_ECHO_MATCH_ANGLE = 22.0   # deg, wide observed sonar beam
SNAKE_UNEXPLAINED_MAX_CM = 55.0  # an unmapped echo farther than this only slows us (speed cap); closer than this pauses to recheck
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


TEST_ARCHIVE_DIR = os.path.join(TEST_RESULTS_DIR, "10tests")   # the successful runs that go to the professor
TEST_ARCHIVE_TARGET = 10


def offer_to_archive(files):
    """After a completed run, ask whether to keep it as one of the successful tests (copies the .txt log, the .jsonl trace and the .html map)."""
    try:
        have = len([n for n in os.listdir(TEST_ARCHIVE_DIR) if n.endswith(".txt")]) if os.path.isdir(TEST_ARCHIVE_DIR) else 0
        shown = os.path.relpath(TEST_ARCHIVE_DIR)
        answer = input(f"\nRun completed. Save it as a SUCCESSFUL test (no post touched) in {shown}?  "
                       f"{have} of {TEST_ARCHIVE_TARGET} saved so far.  [y/N]: ").strip().lower()
    except (EOFError, KeyboardInterrupt):
        print("\nNot saved.")
        return
    if answer not in ("y", "yes"):
        print("Not saved.")
        return
    os.makedirs(TEST_ARCHIVE_DIR, exist_ok=True)
    copied = 0
    for src in files:
        if not src or not os.path.isfile(src):
            print(f"  WARNING: {src} not found, not copied")
            continue
        dst = os.path.join(TEST_ARCHIVE_DIR, os.path.basename(src))
        if os.path.exists(dst):
            print(f"  already saved: {os.path.basename(src)}")
            continue
        shutil.copy2(src, dst)
        copied += 1
        print(f"  saved {os.path.basename(src)}")
    have = len([n for n in os.listdir(TEST_ARCHIVE_DIR) if n.endswith(".txt")])
    print(f"{have} of {TEST_ARCHIVE_TARGET} successful tests saved in {os.path.relpath(TEST_ARCHIVE_DIR)}" + ("  - that is all 10!" if have >= TEST_ARCHIVE_TARGET else ""))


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


def finish_recording(rec, outcome, ended=None):
    ended = time.monotonic() if ended is None else ended
    print("-" * 60)
    print(f"RESULT: {outcome}")
    if RUN_START[0] is not None:
        run_time = ended - RUN_START[0] - (WAITED[0] - RUN_START[1])
        print(f"RUN TIME (from the go signal, not counting keyboard waits): {run_time:.1f} s")
    print(f"TOTAL TIME (whole session incl. waiting): {ended - rec.t0:.1f} s")
    if STATS:
        parts = ", ".join(f"{k} {v:.1f} s" for k, v in sorted(STATS.items()))
        print(f"TIME BREAKDOWN: {parts}   (rolling includes concurrent sonar and any initial forward checks; categories may overlap)")
    rec.file.close()


# =========================================================
# MOTORS AND ENCODERS (from your draft)
# =========================================================
DIAGNOSTICS = None
DIAGNOSTIC_HTML = '<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>Slalom diagnostic replay</title><style>\n*{box-sizing:border-box}body{font:14px system-ui,sans-serif;background:#f4f6f8;color:#182738;margin:0;padding:20px}main{max-width:1400px;margin:auto}h1{font-size:24px;margin:0 0 5px}p{margin:7px 0 14px;color:#526274}button,select{font:inherit;padding:6px 10px;border:1px solid #b9c6d3;background:white;border-radius:6px}button{cursor:pointer}.controls{display:flex;gap:10px;align-items:center;flex-wrap:wrap;margin-bottom:10px}.panel{background:white;border:1px solid #d8e0e8;border-radius:10px;padding:12px;margin-bottom:12px}.layout{display:grid;grid-template-columns:minmax(0,2.2fr) minmax(260px,1fr);gap:12px}canvas{width:100%;display:block;touch-action:none}#map{height:540px}#chart{height:220px}#time{flex:1;min-width:150px}.legend{display:flex;flex-wrap:wrap;gap:12px;font-size:12px;color:#536473}.key{display:inline-block;width:12px;height:3px;vertical-align:middle;margin-right:4px}pre{font:12px ui-monospace,monospace;white-space:pre-wrap;overflow-wrap:anywhere;line-height:1.5;margin:4px 0}#details{max-height:500px;overflow:auto}#event{max-width:100%;width:100%}h2{font-size:16px;margin:0 0 8px}#status{font-weight:650}small{color:#596b7b}@media(max-width:800px){.layout{grid-template-columns:1fr}#map{height:420px}}\n</style></head><body><main><h1>Slalom diagnostic replay — 2D</h1><p>Top-down map of the robot\'s estimated floor position (cm). Use the time slider or timeline to replay the run. Echo endpoints are approximate beam projections, not confirmed obstacle coordinates.</p><div class="panel controls"><button id="play">Play</button><button id="reset">Reset view</button><input id="time" type="range" min="0" step="any" value="0"><strong id="clock"></strong><label><input type="checkbox" id="all" checked> Full trajectory</label><label><input type="checkbox" id="echo" checked> Recent echoes</label></div><div class="layout"><section class="panel"><canvas id="map"></canvas><div class="legend"><span><i class="key" style="background:#2670ca"></i>Estimated path (fast)</span><span><i class="key" style="background:#d78c28"></i>Slow / stopped</span><span><i class="key" style="background:#22a16c"></i>Planned curve</span><span><i class="key" style="background:#d64945"></i>Braking arc / stop</span><span><i class="key" style="background:#aa64bf"></i>Sonar rays</span></div><small>Drag to pan; scroll to zoom. Dashed centreline and grid are in cm. Circles show mapped posts and required centre clearance.</small></section><section class="panel"><h2>Decision inspector</h2><select id="event"><option value="">Jump to an event…</option></select><p id="status"></p><pre id="details"></pre></section></div><section class="panel"><h2>Speed, sonar and safety timeline</h2><canvas id="chart"></canvas><div class="legend"><span><i class="key" style="background:#2670ca"></i>Motor command</span><span><i class="key" style="background:#aa64bf"></i>Forward range (cm)</span><span><i class="key" style="background:#d64945"></i>Stopping horizon (cm)</span><span><i class="key" style="background:#d78c28"></i>Configured near-range threshold</span></div><small>Click timeline to inspect a particular moment. Left scale: motor command; right scale: distance (cm).</small></section></main><script>\n(() => {\n\nconst rows=__TRACE_DATA__;\nconst settings=rows.find(r=>r.kind===\'metadata\')?.settings||{};\nconst samples=rows.filter(r=>[\'sample\',\'motion\',\'decision\'].includes(r.kind)&&r.pose);\nconst states=rows.filter(r=>r.pose&&r.kind!==\'ping\');\nconst pings=rows.filter(r=>r.kind===\'ping\'&&r.pose);\nconst plans=rows.filter(r=>r.kind===\'plan\');\nconst decisions=rows.filter(r=>r.kind===\'decision\');\nconst events=rows.filter(r=>r.kind===\'event\');\nconst end=Math.max(0.01,...rows.map(r=>r.t));\nconst slider=document.getElementById(\'time\');slider.max=end;slider.value=end;\nlet panX=0,panY=0,zoom=1,playing=false,last=0;\nconst map=document.getElementById(\'map\'),chart=document.getElementById(\'chart\');\nconst eventSelect=document.getElementById(\'event\');\nfor(const e of events){const o=document.createElement(\'option\');o.value=String(e.t);o.textContent=e.t.toFixed(2)+\' s — \'+e.reason;eventSelect.append(o)}\nfunction prior(arr,t){let lo=0,hi=arr.length;while(lo<hi){let m=(lo+hi)>>1;if(arr[m].t<=t+0.00001)lo=m+1;else hi=m}return arr[lo-1]}\nconst pts=states.flatMap(r=>[r.pose,...(r.posts||[])]);let minX=Math.min(0,...pts.map(p=>p[0]))-35,maxX=Math.max(100,...pts.map(p=>p[0]))+35,minY=Math.min(-60,...pts.map(p=>p[1]))-20,maxY=Math.max(60,...pts.map(p=>p[1]))+20;const cx=(minX+maxX)/2,cy=(minY+maxY)/2;\nfunction canvas(c){const rect=c.getBoundingClientRect(),d=devicePixelRatio||1;c.width=Math.max(1,rect.width*d);c.height=Math.max(1,rect.height*d);const g=c.getContext(\'2d\');g.scale(d,d);return[g,rect.width,rect.height]}\nfunction draw(){const t=+slider.value;document.getElementById(\'clock\').textContent=t.toFixed(2)+\' / \'+end.toFixed(2)+\' s\';const state=prior(states,t)||states[0],decision=prior(decisions,t),ev=prior(events,t),plan=prior(plans,t);const[g,w,h]=canvas(map);g.clearRect(0,0,w,h);let sc=Math.min((w-70)/(maxX-minX),(h-65)/(maxY-minY))*zoom;\nfunction project(x,y){return[w/2+(x-cx)*sc+panX,h/2+(y-cy)*sc+panY]}\nfunction line(a,b,color,width=1,dash=[]){g.beginPath();g.setLineDash(dash);g.strokeStyle=color;g.lineWidth=width;g.moveTo(...a);g.lineTo(...b);g.stroke();g.setLineDash([])}\nfunction circle(p,r,color,stroke=false){g.beginPath();g.arc(p[0],p[1],r,0,2*Math.PI);if(stroke){g.strokeStyle=color;g.lineWidth=1;g.stroke()}else{g.fillStyle=color;g.fill()}}\nfunction text(p,s,color=\'#44566a\'){g.fillStyle=color;g.font=\'12px system-ui\';g.fillText(s,p[0]+5,p[1]-5)}\nfor(let x=Math.ceil(minX/50)*50;x<=maxX;x+=50){line(project(x,minY,0),project(x,maxY,0),\'#e0e6ed\');text(project(x,maxY,0),x+\' cm\')}\nfor(let y=Math.ceil(minY/25)*25;y<=maxY;y+=25){line(project(minX,y),project(maxX,y),\'#e0e6ed\');text(project(minX,y),y+\' cm\')}line(project(minX,0,0),project(maxX,0,0),\'#aab8c6\',1,[4,4]);\nconst full=document.getElementById(\'all\').checked;let prev=null;for(const r of samples){if(!full&&r.t>t)break;if(prev){const speed=r.command??(r.wheels?Math.abs((r.wheels[0]+r.wheels[1])/2):0);const color=r.t>t?\'#ced8e4\':speed<220?\'#d78c28\':\'#2670ca\';line(project(prev.pose[0],prev.pose[1],prev.t),project(r.pose[0],r.pose[1],r.t),color,2.1)}prev=r}\nif(state){for(let i=0;i<(state.posts||[]).length;i++){let p=state.posts[i],q=project(p[0],p[1],t),col=p[2]?\'#e29a39\':\'#a9b2be\';circle(q,((settings.ROBOT_RADIUS??15)+(settings.POST_RADIUS??5.3)+(settings.VERIFY_GEOMETRY_MARGIN??2)+0.5)*sc,\'#e5b2af\',true);circle(q,(settings.POST_RADIUS??5.3)*sc,col);text(q,\'P\'+(i+1)+(p[2]?\'\':\' (prior)\'))}\nif(plan&&plan.phase===state.phase)for(let i=1;i<plan.points.length;i++)line(project(...plan.points[i-1],t),project(...plan.points[i],t),\'#22a16c\',2,[4,3]);\nconst special=events.filter(e=>e.preview&&Math.abs(e.t-t)<0.12).at(-1);const preview=special||((decision&&decision.phase===state.phase&&t-decision.t<0.3)?decision:null);if(preview?.preview)for(let i=1;i<preview.preview.length;i++)line(project(...preview.preview[i-1],t),project(...preview.preview[i],t),\'#d64945\',2.7);\nif(document.getElementById(\'echo\').checked){const recent=pings.filter(p=>p.t<=t+0.01&&p.t>=t-1.5);for(const p of recent){if(p.range_cm==null)continue;const a=p.pose[2]*Math.PI/180,b=(p.pose[2]+p.angle_deg)*Math.PI/180;const sx=p.pose[0]+(settings.SENSOR_FWD||12)*Math.cos(a),sy=p.pose[1]+(settings.SENSOR_FWD||12)*Math.sin(a);const ex=sx+p.range_cm*Math.cos(b),ey=sy+p.range_cm*Math.sin(b);line(project(sx,sy,p.t),project(ex,ey,p.t),p.range_cm<=(settings.MIN_SCAN_RANGE||55)?\'#d64945\':\'#aa64bf\',1.3,[3,2]);circle(project(ex,ey,p.t),3,\'#aa64bf\')}}\nfor(const e of events){if(e.t>t||!e.pose)continue;if(e.before_pose)line(project(...e.before_pose.slice(0,2),e.t),project(...e.pose.slice(0,2),e.t),\'#22a16c\',2);if(/failed|triggered|error:|stopped/i.test(e.reason))circle(project(...e.pose.slice(0,2),e.t),4,\'#d64945\')}\nconst p=state.pose,a=p[2]*Math.PI/180,q=project(p[0],p[1],t);circle(q,(settings.ROBOT_RADIUS??15)*sc,\'#182738\',true);circle(q,4,\'#182738\');line(q,project(p[0]+20*Math.cos(a),p[1]+20*Math.sin(a)),\'#182738\',2.5);text(q,\'Cart\');}\nconst recentEvent=ev&&t-ev.t<0.25?ev:null;const currentDecision=decision&&state&&decision.phase===state.phase?decision:null;let out=[];if(state){out.push(\'Phase: \'+state.phase,`Pose: x=${state.pose[0].toFixed(1)} cm  y=${state.pose[1].toFixed(1)} cm  h=${state.pose[2].toFixed(1)}°`);if(state.sigma)out.push(\'EKF σ: \'+state.sigma.map(v=>v.toFixed(1)).join(\' / \')+\' (cm, cm, deg)\');out.push(\'Wheel commands: \'+(state.wheels||[]).join(\' / \'));}if(currentDecision){out.push(\'\\nLast rolling decision (\'+currentDecision.t.toFixed(2)+\' s)\');for(const [k,v] of Object.entries(currentDecision)){if([\'command\',\'desired\',\'velocity_cm_s\',\'front_cm\',\'horizon_cm\',\'matched_post\',\'gap_cm\',\'required_cm\',\'curvature\',\'preview_cm\',\'localized\',\'stopping\'].includes(k))out.push(k+\': \'+(typeof v===\'number\'?v.toFixed(2):String(v)))}out.push(\'\\nSpeed limits (board units):\');for(const[k,v]of Object.entries(currentDecision.caps||{}))out.push(k+\': \'+v.toFixed(1))}if(ev){out.push(\'\\nLast event @ \'+ev.t.toFixed(2)+\' s: \'+ev.reason);for(const[k,v]of Object.entries(ev)){if([\'t\',\'kind\',\'phase\',\'pose\',\'posts\',\'sigma\',\'wheels\',\'reason\',\'preview\'].includes(k))continue;out.push(k+\': \'+JSON.stringify(v))}}const ping=prior(pings,t);if(ping)out.push(\'\\nLast sonar reply @ \'+ping.t.toFixed(2)+\' s\',`angle ${ping.angle_deg}°  range ${ping.range_cm??\'NONE\'} cm`,ping.mode+(ping.rtt_s!==undefined?\' | RTT \'+ping.rtt_s.toFixed(3)+\' s\':\'\'));document.getElementById(\'status\').textContent=recentEvent?.reason||state?.phase||\'No samples\';document.getElementById(\'details\').textContent=out.join(\'\\n\');drawChart(t)}\nfunction drawChart(t){const[g,w,h]=canvas(chart),l=47,r=w-47,b=h-30,u=12;const X=t=>l+(r-l)*t/end;const maxCmd=Math.max(700,...decisions.map(d=>d.command||0)),maxDist=Math.max(100,Math.min(500,Math.max(100,...samples.map(d=>d.front_cm||0))));const Y=(v,max)=>b-(b-u)*v/max;g.font=\'11px system-ui\';for(let i=0;i<=4;i++){let a=i/4,y=Y(a,1);g.strokeStyle=\'#e0e6ed\';g.beginPath();g.moveTo(l,y);g.lineTo(r,y);g.stroke();g.fillStyle=\'#556577\';g.fillText(Math.round(a*maxCmd),3,y+4);g.fillText(Math.round(a*maxDist),r+5,y+4)}for(const [key,max,col] of [[\'command\',maxCmd,\'#2670ca\'],[\'front_cm\',maxDist,\'#aa64bf\'],[\'horizon_cm\',maxDist,\'#d64945\']]){g.beginPath();g.strokeStyle=col;g.lineWidth=1.5;let lastPhase=null;for(const d of (key===\'command\'?decisions:samples.filter(r=>r.kind===\'sample\'))){if(d[key]==null){lastPhase=null;continue}const x=X(d.t),y=Y(Math.min(max,d[key]),max);if(lastPhase!==d.phase)g.moveTo(x,y);else g.lineTo(x,y);lastPhase=d.phase}g.stroke()}g.strokeStyle=\'#d78c28\';g.setLineDash([4,4]);g.beginPath();g.moveTo(l,Y(settings.MIN_SCAN_RANGE||55,maxDist));g.lineTo(r,Y(settings.MIN_SCAN_RANGE||55,maxDist));g.stroke();g.setLineDash([]);g.strokeStyle=\'#182738\';g.beginPath();g.moveTo(X(t),u);g.lineTo(X(t),b);g.stroke();for(let i=0;i<=5;i++){g.fillStyle=\'#556577\';g.fillText((end*i/5).toFixed(1)+\'s\',X(end*i/5)-10,b+17)}}\nslider.oninput=draw;eventSelect.onchange=()=>{if(eventSelect.value!==\'\'){slider.value=eventSelect.value;draw()}};document.getElementById(\'reset\').onclick=()=>{panX=0;panY=0;zoom=1;draw()};document.getElementById(\'all\').onchange=draw;document.getElementById(\'echo\').onchange=draw;document.getElementById(\'play\').onclick=e=>{playing=!playing;e.target.textContent=playing?\'Pause\':\'Play\';if(playing){if(+slider.value>=end-.01)slider.value=0;last=performance.now();requestAnimationFrame(tick)}};function tick(now){if(!playing)return;slider.value=Math.min(end,+slider.value+(now-last)/1000);last=now;draw();if(+slider.value>=end-.01){playing=false;document.getElementById(\'play\').textContent=\'Play\'}else requestAnimationFrame(tick)}let drag=null;map.onpointerdown=e=>{drag=[e.clientX,e.clientY];map.setPointerCapture(e.pointerId)};map.onpointermove=e=>{if(!drag)return;panX+=e.clientX-drag[0];panY+=e.clientY-drag[1];drag=[e.clientX,e.clientY];draw()};map.onpointerup=()=>drag=null;map.onpointercancel=()=>drag=null;map.addEventListener(\'wheel\',e=>{e.preventDefault();zoom=Math.max(.3,Math.min(4,zoom*Math.exp(-e.deltaY*.001)));draw()},{passive:false});chart.onclick=e=>{const w=chart.getBoundingClientRect().width;slider.value=Math.max(0,Math.min(end,(e.offsetX-47)/(w-94)*end));draw()};window.addEventListener(\'resize\',draw);draw();\n\n})();\n</script></body></html>\n'


def finite(value):
    """Replace inf/NaN (for example 'no post ahead, gap = infinity') by None so one
    such value cannot switch the whole trace off."""
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, dict):
        return {k: finite(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [finite(v) for v in value]
    return value


class DiagnosticRecorder:
    """Record an estimated space-time map, without additional sensor requests."""
    def __init__(self, path):
        self.path = os.path.splitext(path)[0] + "_trace.jsonl"
        self.html = os.path.splitext(path)[0] + "_map.html"
        self.file = open(self.path, "w", buffering=65536)
        self.t0 = time.monotonic()
        self.pose = None
        self.phase = "initial scan"
        self.plan = None
        self.target = None
        self.wheels = [0, 0]
        self.last_flush = self.t0
        self.failed = False
        self.write("metadata", settings={name: globals()[name] for name in (
            "COUNTS_PER_CM", "COUNTS_PER_90", "ARC_TRACK", "ARC_YAW_SLIP", "ROLLING_CURVE", "ROLLING_YAW_BIAS", "ROLLING_DIST_GAIN",
            "POST_SPACING", "POST_RADIUS", "ROBOT_RADIUS", "SENSOR_FWD",
            "MIN_SCAN_RANGE", "VERIFY_GEOMETRY_MARGIN", "SNAKE_ASSUMED_BRAKE",
            "SNAKE_FRONT_MAX_AGE", "SNAKE_ARC_PREVIEW_CM", "SNAKE_LOOKAHEAD",
            "SNAKE_CRUISE", "SNAKE_CURVE_SPEED", "SNAKE_CLOSE_SPEED", "SNAKE_SCAN_SPEED",
            "SNAKE_SCAN_MAX_VELOCITY", "SNAKE_SCAN_RTT_FLOOR", "LATERAL", "LOOP_R", "ARC_SPEED")})

    def write(self, kind, **fields):
        if self.failed:
            return
        try:
            now = time.monotonic()
            row = {"t": round(now-self.t0, 4), "kind": kind, "phase": self.phase, **fields}
            self.file.write(json.dumps(finite(row), allow_nan=False, separators=(",", ":"))+"\n")
            if kind == "event" or now-self.last_flush > 1:
                self.file.flush()
                self.last_flush = now
        except Exception as exc:
            self.failed = True
            print("WARNING: diagnostic recording failed:", exc)

    def snapshot(self, pose=None, override=None):
        pose = pose or self.pose
        if pose is None:
            return {}
        out = {"pose": list(override or (pose.x, pose.y, pose.h)), "wheels": self.wheels[:]}
        if pose.filter is not None:
            f = pose.filter
            out["posts"] = [[*f.post(i), i in f.seen] for i in range(f.count)]
            out["sigma"] = [math.sqrt(max(0.,float(f.P[0,0]))), math.sqrt(max(0.,float(f.P[1,1]))), math.degrees(math.sqrt(max(0.,float(f.P[2,2]))))]
        return out

    def finish(self, outcome):
        self.write("event", reason=outcome, **self.snapshot())
        self.file.close()
        # Rendering happens only after motor shutdown. No plotting package needed.
        rows = []
        with open(self.path) as source:
            for line in source:
                try:
                    rows.append(json.loads(line))
                except ValueError:
                    continue
        payload = json.dumps(rows, separators=(",", ":")).replace("<", "\\u003c")
        with open(self.html, "w") as out:
            out.write(DIAGNOSTIC_HTML.replace("__TRACE_DATA__", payload))
        print("Diagnostic trace:", self.path)
        print("Interactive 2D map:", self.html)


def diag(kind, pose=None, override=None, **fields):
    """Diagnostics are observational; a logging error must not affect motion."""
    if DIAGNOSTICS is not None and not DIAGNOSTICS.failed:
        try:
            DIAGNOSTICS.write(kind, **DIAGNOSTICS.snapshot(pose, override), **fields)
        except Exception as exc:
            DIAGNOSTICS.failed = True
            print("WARNING: diagnostic sample failed:", exc)


def diag_phase(name, pose=None):
    if DIAGNOSTICS is not None:
        DIAGNOSTICS.phase = name
        DIAGNOSTICS.plan = None
        DIAGNOSTICS.target = None
        diag("event", pose, reason=name)


def diag_plan(point, span, end, direction, pose):
    if DIAGNOSTICS is not None:
        diag("plan", pose, points=[list(point(i/40)) for i in range(41)], target=list(end), direction=direction)


def diag_preview(pose, curvature, length):
    a = math.radians(pose.h)
    out = []
    for i in range(25):
        d = length*i/24
        if abs(curvature)<1e-8:
            dx,dy=d*math.cos(a),d*math.sin(a)
        else:
            dx=(math.sin(a+curvature*d)-math.sin(a))/curvature
            dy=(math.cos(a)-math.cos(a+curvature*d))/curvature
        out.append([pose.x+dx,pose.y+dy])
    return out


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
    if DIAGNOSTICS is not None:
        if any(DIAGNOSTICS.wheels):
            DIAGNOSTICS.wheels = [0, 0]
            diag("event", reason="Motor stop command")
        else:
            DIAGNOSTICS.wheels = [0, 0]


def drive(bus, left, right):
    set_motors(bus, (left, left, right, right))
    if DIAGNOSTICS is not None:
        DIAGNOSTICS.wheels = [int(left), int(right)]


def read_encoders(bus):
    """Four 32-bit wheel counts.

    The board hands out each count as two 16-bit halves, read in two separate I2C
    transactions. If the low half rolls over between them, the pair is wrong by
    65536 counts (about 770 cm for that wheel, ~190 cm after averaging four wheels):
    the pose jumps and the run aborts. Read the high half again afterwards; if it
    changed, a rollover happened mid-read, so read that wheel again.
    """
    counts = []
    for motor in range(4):
        reg = 0x20 + 2 * motor
        for _attempt in range(5):
            high = bus.read_i2c_block_data(MOTOR_ADDR, reg, 2)
            low = bus.read_i2c_block_data(MOTOR_ADDR, reg + 1, 2)
            again = bus.read_i2c_block_data(MOTOR_ADDR, reg, 2)
            if list(high) == list(again):
                break
        else:
            raise RuntimeError('Encoder read keeps changing between halves; stopped')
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
        # v2: the course is a known layout (nominal spacing, soft prior); every post may be matched and fixed by a forward echo.
        self.seen = set(range(count)) if FORWARD_ONLY else {0}
        self.retired = set()   # posts fully behind us (e.g. the one just circled)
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

    def anchor_relative(self, index, rel, sigma_xy, heading=None, sigma_h=None):
        """Kalman update: (robot - post) should equal `rel`; optionally trust the heading."""
        np = self.np
        j = 3 + 2*index
        n = len(self.state)
        m = 2 if heading is None else 3
        H = np.zeros((m,n))
        H[0,0] = H[1,1] = 1.0
        H[0,j] = H[1,j+1] = -1.0
        residual = np.zeros(m)
        residual[0] = rel[0] - (self.state[0]-self.state[j])
        residual[1] = rel[1] - (self.state[1]-self.state[j+1])
        Rdiag = [sigma_xy**2, sigma_xy**2]
        if heading is not None:
            H[2,2] = 1.0
            residual[2] = math.radians(wrap(heading-math.degrees(self.state[2])))
            Rdiag.append(math.radians(sigma_h)**2)
        R = np.diag(Rdiag)
        S = H @ self.P @ H.T + R
        K = np.linalg.solve(S,H @ self.P).T
        self.state = self.state + K @ residual
        A = np.eye(n) - K @ H
        self.P = A @ self.P @ A.T + K @ R @ K.T
        self.P = (self.P+self.P.T)/2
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
        diag("event", self.pose, reason=f"EKF P{index+1} candidate", range_cm=dist, bearing_deg=bearing, range_only=range_only, gate_score=score, gate_limit=gate, residual_cm=float(residual[0]))
        if score > gate:
            print("  rejected: inconsistent with predicted landmark")
            diag("event", self.pose, reason="EKF rejected: inconsistent with predicted landmark")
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
                    diag("event", self.pose, reason=f"EKF rejected: ambiguous with P{other+1}")
                    return False
        K = np.linalg.solve(S,H @ self.P).T
        delta = K @ residual
        if math.hypot(*delta[:2]) > LOC_MAX_POSE_SHIFT or abs(math.degrees(delta[2])) > LOC_MAX_HEADING_SHIFT:
            print("  rejected: single pose correction exceeds limit")
            diag("event", self.pose, reason="EKF rejected: single pose correction exceeds limit")
            return False
        proposed = self.state + delta
        # Reject corrections that would put the cart inside a mapped post or
        # reverse the order of the posts along the course.
        ux, uy = math.cos(proposed[2]), math.sin(proposed[2])
        for k in (self.seen | {index}) - self.retired:
            j = 3 + 2*k
            rel = proposed[j:j+2]-proposed[:2]
            if rel[0]*ux + rel[1]*uy < 0:
                continue   # behind the cart and receding: cannot be run into
            if math.hypot(*rel) < ROBOT_RADIUS+POST_RADIUS:
                print("  rejected: corrected pose overlaps a post")
                diag("event", self.pose, reason="EKF rejected: corrected pose overlaps a post")
                return False
        for k in range(self.count-1):
            j = 3+2*k
            if not 0.5*POST_SPACING <= proposed[j+2]-proposed[j] <= 1.5*POST_SPACING:
                print("  rejected: implausible post spacing")
                diag("event", self.pose, reason="EKF rejected: implausible post spacing")
                return False
        old_pose = self.state[:3].copy()
        old_post = self.post(index)
        self.state = proposed
        A = np.eye(len(self.state))-K @ H
        self.P = A @ self.P @ A.T + K @ R @ K.T  # Joseph form
        self.P = (self.P+self.P.T)/2
        self.seen.add(index)
        self.sync()
        diag("event", self.pose, reason=f"EKF P{index+1} accepted ({'range only' if range_only else 'range and bearing'})", before_pose=[float(old_pose[0]),float(old_pose[1]),math.degrees(float(old_pose[2]))], correction=[float(delta[0]),float(delta[1]),math.degrees(float(delta[2]))])
        print(f"  pose correction: dx={delta[0]:+.1f} cm dy={delta[1]:+.1f} cm dh={math.degrees(delta[2]):+.1f} deg")
        print(f"  pose: ({old_pose[0]:.1f}, {old_pose[1]:.1f}, {math.degrees(old_pose[2]):.1f} deg) -> "
              f"({self.pose.x:.1f}, {self.pose.y:.1f}, {self.pose.h:.1f} deg)")
        px,py=self.post(index)
        print(f"  map P{index+1}: ({old_post[0]:.1f}, {old_post[1]:.1f}) -> ({px:.1f}, {py:.1f})")
        print(f"  pose sigma: x={math.sqrt(max(0,self.P[0,0])):.1f} cm y={math.sqrt(max(0,self.P[1,1])):.1f} cm h={math.degrees(math.sqrt(max(0,self.P[2,2]))):.1f} deg")
        print("  map: " + "; ".join(f"P{k+1}=({self.post(k)[0]:.1f},{self.post(k)[1]:.1f})" for k in sorted(self.seen)))
        return True


def straight_move(bus, pose, previous, cm, speed=None):
    """Drive straight `cm` (negative = backwards), holding the heading we start with. The pose follows the encoders.

    Returns the encoder reading to use as `previous` afterwards.
    """
    speed = ARC_APPROACH_SPEED if speed is None else speed
    sign = 1 if cm > 0 else -1
    aim = pose.h
    travelled = 0.
    watch = Watchdog()
    try:
        while True:
            previous,ds = rolling_integrate(bus,pose,previous)
            travelled += ds
            remaining = abs(cm) - sign*travelled
            if remaining <= DRIVE_COAST_CM:
                break
            watch.check(sign*travelled)
            command = sign*(SLOW_SPEED if remaining < 15 else speed)
            limit = 0.5*abs(command)
            fix = max(-limit,min(limit,STEER_GAIN*wrap(pose.h-aim)))
            drive(bus,command-fix,command+fix)
            time.sleep(SAMPLE)
    finally:
        stop(bus)
    return previous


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
            enc = read_encoders(bus)
            turned = direction * heading_change(start, enc)
            dh = direction*turned
            ds = distance_travelled(start, enc)
            a = math.radians(pose.h+dh/2)
            diag("motion", pose, override=(pose.x+ds*math.cos(a),pose.y+ds*math.sin(a),pose.h+dh), motion="pivot")
            remaining = target - turned
            if remaining <= lead:
                break
            watch.check(turned)
            speed = SLOW_SPEED if remaining < 25 else SNAKE_PIVOT_SPEED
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
    diag("motion", pose, motion="pivot settled")
    print(f"  turned {actual:+.1f} deg (asked {angle:+.1f})")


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
                    diag("ping", angle_deg=angle, range_cm=None, mode="stationary")
                    return None
                distance = float(parts[2])
                if not math.isfinite(distance) or distance <= 0:
                    raise RuntimeError("Invalid sonar distance")
                diag("ping", angle_deg=angle, range_cm=distance, mode="stationary")
                return distance
        raise RuntimeError("No valid reply from Arduino")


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
    fwd -= SENSOR_FWD
    return math.hypot(fwd, right) - POST_RADIUS, math.degrees(math.atan2(right, fwd))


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
    # Anchor the map only on a pair of mutually consistent first-post pings.
    groups = [[d for d in valid if abs(d-v) <= LOC_CONFIRM_TOL] for v in valid]
    valid = max(groups, key=len)
    if len(valid) < 2 or max(valid)-min(valid) > LOC_CONFIRM_TOL:
        raise RuntimeError("First post readings inconsistent; cannot initialize map")
    distance = (valid[len(valid) // 2] if len(valid) % 2 else
                (valid[len(valid) // 2 - 1] + valid[len(valid) // 2]) / 2.0)
    bearing = 0.0
    if FIRST_ALIGN:
        raw = measure_first_post_bearing(scanner, distance)
        bearing = FIRST_ALIGN_SIGN*raw - FIRST_ALIGN_ZERO_DEG
        print(f"  sweep centre {raw:+.1f} deg -> post is {bearing:+.1f} deg from the chassis axis (sign {FIRST_ALIGN_SIGN:+d}, zero {FIRST_ALIGN_ZERO_DEG:+.1f})")
        # P1 appears `bearing` to our right, so we point that far LEFT of the line to P1.
        # The course axis is the line to P1, so that is our starting heading in the world.
        pose.h = -bearing
    x, y = post_position(pose, distance, bearing)
    print(f"  POST 1 at {distance:.1f} cm, bearing {bearing:+.1f} deg -> world ({x:.1f}, {y:.1f}); start heading {pose.h:+.1f} deg")
    return x, y


def measure_first_post_bearing(scanner, distance):
    """Bearing (deg, + = right of where the robot points) of post 1, from a servo sweep.

    The straight-ahead pings cannot tell a post dead ahead from one 5 degrees off,
    because the beam is wide. Sweeping the servo shows the angles at which the post
    is seen; the middle of that block is the post's bearing.
    """
    angles = list(range(-FIRST_ALIGN_SWEEP_DEG, FIRST_ALIGN_SWEEP_DEG+1, FIRST_ALIGN_STEP_DEG))
    seen = []
    row = []
    for angle in angles:
        r = scanner.look(angle)
        hit = r is not None and abs(r-distance) <= FIRST_ALIGN_TOL_CM
        seen.append(hit)
        row.append(f"{angle:+d}:{'--' if r is None else format(r,'.0f')}{'*' if hit else ''}")
    print("  start alignment sweep (angle:range, * = post): " + " ".join(row))
    scanner.look(0)
    # Contiguous block of hits that contains (or is nearest to) straight ahead.
    blocks, start = [], None
    for i, hit in enumerate(seen + [False]):
        if hit and start is None:
            start = i
        if not hit and start is not None:
            blocks.append((start, i-1))
            start = None
    if not blocks:
        print("  WARNING: alignment sweep did not see the post; assuming it is straight ahead")
        return 0.0
    zero = angles.index(0)
    lo, hi = min(blocks, key=lambda b: 0 if b[0] <= zero <= b[1] else min(abs(b[0]-zero), abs(b[1]-zero)))
    if lo == 0 or hi == len(angles)-1:
        raise RuntimeError("Post 1 fills the whole alignment sweep (wall or wrong object?); re-aim the robot at post 1")
    bearing = (angles[lo]+angles[hi]) / 2.0
    print(f"  post 1 seen from {angles[lo]:+d} to {angles[hi]:+d} deg: centre {bearing:+.1f} deg")
    if abs(bearing) > FIRST_ALIGN_MAX_DEG:
        raise RuntimeError(f"Robot is aimed {abs(bearing):.0f} deg away from post 1; re-aim it and start again")
    return bearing


class PostNotFound(RuntimeError):
    """Valid communications but no acceptable landmark observation."""


@track("scanning")
def locate_post(scanner, pose, scan_side, post_index):
    """Full expected-side sweep, opposite-side fallback, and confirmed EKF update."""
    dist, centre = expected_view(pose, *pose.filter.post(post_index))
    d_lo = max(MIN_SCAN_RANGE, dist - LOC_MAX_RANGE_WINDOW)
    d_hi = min(MAX_SCAN_RANGE, dist + LOC_MAX_RANGE_WINDOW)
    print(f"  expecting P{post_index+1} near {dist:.0f} cm, bearing {centre:+.0f} deg")
    for i, side in enumerate((scan_side, -scan_side)):
        print(f"  {'planned' if i == 0 else 'opposite-side fallback'} scan: {'RIGHT' if side == 1 else 'LEFT'}")
        readings = sweep_side(scanner, side, SIDE_SWEEP_STEP)
        found = find_post(readings, d_lo, d_hi)
        if found is None:
            continue
        dist, bearing = found
        nearby = [(a,d) for a,d in readings if d is not None and d_lo <= d <= d_hi
                  and abs(d-dist) <= CLUSTER_TOL and abs(a-bearing) <= MAX_CLUSTER_DEG/2]
        if not any(0 < abs(a-b) <= SIDE_SWEEP_STEP+0.1 for a,_ in nearby for b,_ in nearby):
            print("  rejected: no adjacent consistent raw returns")
            continue
        confirm = [scanner.look(bearing) for _ in range(3)]
        scanner.look(0)
        valid = sorted(d for d in confirm if d is not None and d_lo <= d <= d_hi and abs(d-dist) <= LOC_CONFIRM_TOL)
        if len(valid) < 2 or max(valid)-min(valid) > LOC_CONFIRM_TOL:
            print("  rejected: repeat sonar readings inconsistent")
            continue
        edge = any(abs(a) <= SIDE_SWEEP_STEP or abs(a) >= SIDE_SWEEP_LIMIT-SIDE_SWEEP_STEP for a,_ in nearby)
        if pose.filter.observe(post_index,sum(valid)/len(valid),bearing,edge):
            return pose.filter.post(post_index)
    raise PostNotFound("Post not found on either servo side")


def plateau(readings, lo, hi, tol=None):
    """Bearing of a post from the FLAT part of a sweep.

    While a post is inside the sonar beam the range is the same on every angle (like a flat-topped
    hill), so the middle of the flat top is the post's direction. The older find_post() averaged every
    angle within 6 cm of the minimum, and the weak side-lobe readings on one side of the post dragged
    the average ~6 degrees toward that side.
    Returns (distance, bearing, edge) or None.
    """
    tol = PLATEAU_TOL if tol is None else tol
    FAR = 1e9
    raw = [d if (d is not None and lo <= d <= hi) else FAR for _, d in readings]
    smooth = []
    for i in range(len(raw)):
        window = sorted(raw[max(0, i-1): i+2])
        smooth.append(window[len(window)//2])
    if not smooth or min(smooth) >= FAR:
        return None
    best = min(smooth)
    flat = [i for i, d in enumerate(smooth) if d <= best + tol]
    runs, run = [], [flat[0]]
    for i in flat[1:]:
        if i == run[-1]+1:
            run.append(i)
        else:
            runs.append(run)
            run = [i]
    runs.append(run)
    run = max(runs, key=len)
    if len(run) < 2:
        return None
    angles = [readings[i][0] for i in run]
    if max(angles)-min(angles) > MAX_CLUSTER_DEG:
        return None
    dist = sorted(smooth[i] for i in run)[len(run)//2]
    edge = any(abs(a) <= SIDE_SWEEP_STEP or abs(a) >= SIDE_SWEEP_LIMIT-SIDE_SWEEP_STEP for a in angles)
    return dist, sum(angles)/len(angles), edge, angles


@track("scanning")
def locate_two_posts(scanner, pose, near, far, scan_side):
    """ONE sonar sweep, TWO posts. Returns True when the nearer post was accepted.

    The near post (a clean flat-topped plateau) gives range AND bearing. The far post usually sits half hidden
    behind the near post's beam, so we only trust its RANGE, and only if a repeat ping agrees and it tells the
    same story as the near post. Two ranges to two known posts pin down where the cart is ALONG the course
    much better than one. Any problem with the far post just drops it; any problem with the near post
    returns False so the old full recovery runs.
    """
    r_n, b_n, _ = pose.filter.measurement(near)
    r_f, b_f, _ = pose.filter.measurement(far)
    print(f'  two-post scan: expecting P{near+1} near {r_n:.0f} cm, {b_n:+.0f} deg; P{far+1} near {r_f:.0f} cm, {b_f:+.0f} deg')
    readings = sweep_side(scanner, scan_side, SIDE_SWEEP_STEP)
    lo, hi = max(MIN_SCAN_RANGE, r_n-LOC_MAX_RANGE_WINDOW), min(MAX_SCAN_RANGE, r_n+LOC_MAX_RANGE_WINDOW)
    found = plateau(readings, lo, hi)
    if found is None:
        print('  two-post scan: no flat-topped near post; falling back')
        return False
    d_n, bearing, edge, flat_angles = found
    print(f'  near post P{near+1}: range {d_n:.1f} cm, flat from {min(flat_angles):+.0f} to {max(flat_angles):+.0f} deg, centre {bearing:+.1f} deg (expected {b_n:+.0f})')
    confirm = [scanner.look(bearing) for _ in range(3)]
    valid = sorted(d for d in confirm if d is not None and lo <= d <= hi and abs(d-d_n) <= LOC_CONFIRM_TOL)
    if len(valid) < 2 or max(valid)-min(valid) > LOC_CONFIRM_TOL:
        scanner.look(0)
        print('  two-post scan: repeat readings of the near post disagree; falling back')
        return False
    d_n = sum(valid)/len(valid)
    # Far post: a reading well beyond the near post that matches where the far post should be.
    f_lo, f_hi = max(d_n+40.0, r_f-RANGE_TOL), min(TWO_POST_MAX_RANGE, r_f+RANGE_TOL)
    cands = [(a, d) for a, d in readings if d is not None and f_lo <= d <= f_hi and a not in flat_angles]
    far_obs = None
    if cands:
        a_f, d_f = min(cands, key=lambda c: abs(c[1]-r_f))
        again = [scanner.look(a_f) for _ in range(2)]
        ok = [d for d in again if d is not None and abs(d-d_f) <= LOC_CONFIRM_TOL/2]
        if len(ok) == 2:
            d_f = (d_f+sum(ok))/3.0
            if abs((d_f-r_f)-(d_n-r_n)) <= TWO_POST_AGREE_CM:
                far_obs = (d_f, a_f)
            else:
                print(f'  far post P{far+1}: echo {d_f:.1f} says {d_f-r_f:+.1f} cm but the near post says {d_n-r_n:+.1f} cm; far echo ignored')
        else:
            print(f'  far post P{far+1}: echo at {a_f:+.0f} deg not repeatable ({again}); ignored')
    else:
        print(f'  far post P{far+1}: not visible past the near post; using the near post only')
    scanner.look(0)
    # A bearing mismatch can be a sideways position error OR a heading error; the filter splits it according to how
    # much it trusts each. Give it honest numbers (never LESS uncertain than it already was about the heading).
    f = pose.filter
    sx, sy = math.sqrt(max(0.,f.P[0,0])), math.sqrt(max(0.,f.P[1,1]))
    sh = max(math.sqrt(max(0.,f.P[2,2])), math.radians(ARC_SCAN_H_SIGMA))
    f.P[:3,3:] = 0.
    f.P[3:,:3] = 0.
    f.P[:3,:3] = 0.
    f.P[0,0], f.P[1,1], f.P[2,2] = min(sx,ARC_SCAN_POS_SIGMA)**2, min(sy,ARC_SCAN_POS_SIGMA)**2, sh**2
    print(f'  two-post scan: uncertainty set to x/y +-{min(sx,ARC_SCAN_POS_SIGMA):.0f}/{min(sy,ARC_SCAN_POS_SIGMA):.0f} cm, heading +-{math.degrees(sh):.0f} deg (was {sx:.0f}/{sy:.0f} cm)')
    if not pose.filter.observe(near, d_n, bearing, edge):
        return False
    if far_obs is not None:
        print(f'  far post P{far+1}: range {far_obs[0]:.1f} cm at {far_obs[1]:+.0f} deg (range only)')
        pose.filter.observe(far, far_obs[0], far_obs[1], edge=True, range_only=True, noise_scale=1.5)
    return True


def _closest(points, posts):
    """Smallest distance from any sampled point on a path to any post centre."""
    return min((math.hypot(x - px, y - py) for x, y in points for px, py in posts), default=math.inf)


@track("driving")
def continuous_arc(bus, sonar, pose, post_index, side, previous, command):
    """Rolling 180-degree arc, concentric with a post, entered and left without stopping.

    side is +1 for the outbound right-hand lane and -1 for the left-hand lane.
    The radius is the cart's ACTUAL distance to the post when the arc starts,
    so a small error in where the arc begins cannot flip into a collision at
    the far end. The arc keeps turning until the heading points straight back
    down the diagonal toward the next apex (180 +/- ARC_EXIT_DIAGONAL_DEG), so it leaves the circle lined up with
    the return lane whether it joined early or at the apex. Afterwards the pose
    is anchored to the start point rotated about the post by the same sweep
    (a Kalman update, not a hard reset).
    Returns (encoders, command) for the rolling segment that follows.
    """
    post = pose.filter.post(post_index)
    rx, ry = pose.x-post[0], pose.y-post[1]
    radius = math.hypot(rx,ry)
    if not ARC_R_MIN <= radius <= ARC_R_MAX:
        raise RuntimeError(f"Arc start {radius:.1f} cm from post; allowed {ARC_R_MIN:.1f}-{ARC_R_MAX:.1f}; stopped")
    tangent = wrap(math.degrees(math.atan2(ry,rx)) - 90.0*side)
    entry_error = wrap(pose.h-tangent)
    if not ARC_STOP_AND_CENTER and abs(entry_error) > ARC_ENTRY_HEADING_MAX:
        # Only a rolling arc has to join the circle as it is; a stopped robot just pivots onto the tangent below.
        raise RuntimeError(f"Arc entry heading {entry_error:+.1f} deg off the tangent; stopped")
    direction = -side            # +1 = turning right (heading increases), -1 = turning left
    if ARC_STOP_AND_CENTER and abs(entry_error) > 2.0:
        print(f'  stopped beside P{post_index+1}: turning {-entry_error:+.1f} deg to face along the circle')
        turn_by(bus,pose,-entry_error)
        previous = read_encoders(bus)
        entry_error = wrap(pose.h-tangent)
        print(f'  now {entry_error:+.1f} deg from the tangent')
        if abs(entry_error) > 6.0:
            raise RuntimeError(f"Still {entry_error:+.1f} deg off the tangent after turning; stopped")
    entry_h = pose.h
    # Sweep until we point along the return lane. From a tangent join at -33 deg that
    # is about 213 deg, from the apex about 180-195 deg.
    exit_heading = 180.0 if ARC_STOP_AND_CENTER else 180.0 + direction*ARC_EXIT_DIAGONAL_DEG
    real_sweep_abs = (exit_heading - pose.h) * direction % 360.0     # the turn we WANT the robot to make
    if not ARC_SWEEP_MIN <= real_sweep_abs <= ARC_SWEEP_MAX:
        raise RuntimeError(f"Arc would sweep {real_sweep_abs:.0f} deg to reach heading {exit_heading:.0f}; stopped")
    target_angle = direction * real_sweep_abs / ARC_YAW_SLIP         # what the wheel counts must show to stop
    ratio = ARC_TRACK / (2.0*radius)
    left_speed = round(ARC_SPEED*(1.0+direction*ratio))
    right_speed = round(ARC_SPEED*(1.0-direction*ratio))
    print(f"  rolling arc around P{post_index+1}: radius {radius:.1f} cm (actual), entry error {entry_error:+.1f} deg, "
          f"turn {direction*real_sweep_abs:+.1f} deg real / {target_angle:+.1f} counted (to heading {exit_heading:.0f}), commands L{left_speed} R{right_speed}")
    diag("event", pose, reason="Rolling arc start", radius_cm=radius, entry_error_deg=entry_error)

    def arc_angle(a,b):
        d = encoder_delta(a,b)
        return sum(sign*d[i]*90.0/ARC_COUNTS_PER_90[i] for i,sign in enumerate((1,1,-1,-1)))/4.0

    turned = 0.0
    watch = Watchdog()
    while True:
        current = read_encoders(bus)
        ds = distance_travelled(previous,current)
        dh = arc_angle(previous,current)
        # 'rolling' noise grows with distance; the 'arc' kind adds a fixed jump per call.
        pose.motion(ds,dh,'rolling')
        previous = current
        turned += direction*dh
        diag("motion", pose, motion="rolling arc")
        if turned >= abs(target_angle):
            break
        watch.check(turned)
        if not ARC_STOP_AND_CENTER:     # the stopped-start arc is a pure encoder semicircle: no sonar during it
            sonar.poll(pose)                # keep the forward echo fresh through the arc
            if sonar.front_distance is not None and sonar.front_distance <= MIN_SCAN_RANGE:
                raise RuntimeError(f'Forward echo {sonar.front_distance:.1f} cm during arc; stopped')
            if sonar.pending is None:
                sonar.request(0,pose)
        drive(bus,left_speed,right_speed)
        time.sleep(SAMPLE)
    # Concentric: the end point is the start point rotated about the post by the sweep
    # (a 180 deg sweep is the plain mirror image).
    real_sweep = direction*real_sweep_abs   # the sweep the robot really made
    sweep_rad = math.radians(real_sweep)
    wanted = (rx*math.cos(sweep_rad)-ry*math.sin(sweep_rad), rx*math.sin(sweep_rad)+ry*math.cos(sweep_rad))
    jump = math.hypot((pose.x-post[0])-wanted[0],(pose.y-post[1])-wanted[1])
    sigma = ARC_ANCHOR_XY_SIGMA + radius*math.radians(abs(entry_error))
    if jump > ARC_ANCHOR_MAX_JUMP:
        raise RuntimeError(f"Arc ended {jump:.1f} cm from the concentric mirror point; stopped")
    before = (pose.x,pose.y,pose.h)
    # Heading is set to the wanted exit heading. Position is NOT pulled to the mirror-image point: sonar echoes after the
    # arc showed the robot ends about 18-20 cm further along than that point, close to the integrated encoder position.
    # (A Kalman heading-only update moved y by 50 cm through the covariance, so the heading is written directly.)
    f = pose.filter
    f.state[2] = math.radians(exit_heading)
    f.P[2,:] = 0.
    f.P[:,2] = 0.
    f.P[2,2] = math.radians(ARC_ANCHOR_H_SIGMA)**2
    f.sync()
    pose.filter.retired.add(post_index)
    print(f"  arc heading change {turned*direction:+.1f} deg; encoder end ({before[0]:.1f},{before[1]:.1f}) -> "
          f"anchored ({pose.x:.1f},{pose.y:.1f}), disagreement {jump:.1f} cm; P{post_index+1} retired")
    diag("event", pose, reason="Rolling arc end, anchored", before_pose=list(before), jump_cm=jump)
    if MEASURE_APEX_STOPS or ARC_FIX_AFTER or ARC_STOP_AND_CENTER:
        previous = rolling_stop(bus,pose,previous,sonar)
        if MEASURE_APEX_STOPS:
            print(f'  [MEASURE] stopped right after the arc. Logged pose: x={pose.x:.1f} y={pose.y:.1f} heading={pose.h:.1f}. Measure the real x, y, heading now.')
            ask('  [MEASURE] Press Enter when done measuring (robot then continues)...')
        return previous, 0.
    return previous, ARC_SPEED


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
        self.worst_rtt = 0.0
        self.side_since_front = 0

    def resume(self):
        self.ser.timeout = 0
        self.ser.write_timeout = 0.2
        self.buf = b''
        self.pending = None
        self.active = True
        self.front_time = None
        self.front_distance = None
        self.front_pose = None
        self.side_since_front = 0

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
            self.worst_rtt = max(self.worst_rtt, now-sent)
            if target is None:
                self.side_since_front = 0
            else:
                self.side_since_front += 1
            ping_pose = ( (before[0]+pose.x)/2, (before[1]+pose.y)/2, before[2]+wrap(pose.h-before[2])/2 )
            diag("ping", pose, override=ping_pose, angle_deg=angle, range_cm=d, mode="rolling forward" if target is None else "rolling side", target_post=None if target is None else target+1, rtt_s=now-sent, request_pose=list(before), reply_pose=[pose.x,pose.y,pose.h], travel_cm=math.hypot(pose.x-before[0],pose.y-before[1]), turn_deg=abs(wrap(pose.h-before[2])))
            if target is None:
                # Use request time as conservative age, not time the reply arrived.
                self.front_time, self.front_distance = sent, d
            elif d is not None and d <= MIN_SCAN_RANGE:
                # A near side echo is expected when the cart passes a mapped post and
                # its heading estimate is a few degrees off. Drop that reading (the
                # forward checks still guard motion); anything unmapped stops the run.
                mid = Pose()
                mid.x,mid.y,mid.h = (before[0]+pose.x)/2,(before[1]+pose.y)/2,before[2]+wrap(pose.h-before[2])/2
                near_mapped = False
                for k in range(pose.filter.count):
                    r_k,b_k = expected_view(mid,*pose.filter.post(k))
                    if abs(r_k-d) <= 2*SNAKE_ECHO_MATCH_TOL and abs(wrap(angle-b_k)) <= 45:
                        near_mapped = True
                if not near_mapped:
                    raise RuntimeError(f'Rolling side echo {d:.1f} cm; stopped')
                diag("event", pose, reason="Near side echo matches a mapped post: reading dropped", range_cm=d, angle_deg=angle)
                print(f'  side echo {d:.1f} cm at {angle:+d} matches a mapped post; reading dropped')
                self.pending = None
                return None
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
    """Range evidence from distinct pings, using their estimated acquisition poses.

    Try the predicted bearing and nearby angles first, skip occluded rays,
    and reuse an unambiguous forward ping when it is looking at the target.
    Require two agreeing observations (at least one deliberate side ping).
    Without bracketed beam edges, never use the servo angle as a precise bearing.
    """
    def __init__(self, index, scan_start=None):
        self.index = index
        self.scan_start = SIDE_SCAN_START_CM if scan_start is None else scan_start
        self.samples = []
        self.used = set()
        self.offsets = (0, -8, 8, -16, 16, -24, 24, -4, 4)
        self.done = False

    def visible(self, pose, angle, target_r, landmark_filter=None):
        landmark_filter = landmark_filter if landmark_filter is not None else pose.filter
        for k in range(landmark_filter.count):
            if k == self.index:
                continue
            r,b = expected_view(pose,*landmark_filter.post(k))
            if r < target_r-15 and abs(wrap(angle-b)) < 24:
                return False
        return True

    def angle(self, pose, advance=True):
        if FORWARD_ONLY or self.done or self.index is None:
            return None
        r,b,_ = pose.filter.measurement(self.index)
        if not 65 <= r <= self.scan_start or abs(b) > SIDE_SWEEP_LIMIT:
            return None
        lo,hi = (-SIDE_SWEEP_LIMIT,0) if b < 0 else (0,SIDE_SWEEP_LIMIT)
        for i,off in enumerate(self.offsets):
            if i in self.used:
                continue
            angle = max(lo,min(hi,round(b+off)))
            if not self.visible(pose,angle,r):
                continue
            if advance:
                self.used.add(i)
            return angle
        return None

    def add(self, result, pose):
        angle, index, d, mid, span, rotation = result
        if self.done or self.index is None or index not in (None,self.index):
            return False
        if span > SNAKE_PING_MAX_TRAVEL or rotation > SNAKE_PING_MAX_TURN:
            if index is not None:
                print(f'  moving ping discarded: motion during ping {span:.1f} cm / {rotation:.1f} deg')
            return False
        er,eb = expected_view(mid,*pose.filter.post(self.index))
        offset = wrap(angle-eb)
        front = index is None
        # A forward reading is only useful for localization if it is closely
        # aligned with the expected target; safety checks still use it as usual.
        if not 60 <= er <= 190 or abs(offset) > (12 if front else 28):
            return False
        if not self.visible(mid,angle,er,pose.filter):
            return False
        valid = d is not None and MIN_SCAN_RANGE <= d <= MAX_SCAN_RANGE and abs(d-er) <= RANGE_TOL
        if valid:
            # Reject alternate landmark matches including farther posts.
            for k in range(pose.filter.count):
                if k == self.index:
                    continue
                r,b = expected_view(mid,*pose.filter.post(k))
                if abs(d-r) <= SNAKE_ECHO_MATCH_TOL and abs(wrap(angle-b)) <= SNAKE_ECHO_MATCH_ANGLE:
                    return False
        if front and (not valid or abs(d-er)>15):
            return False
        residual = d-er if valid else None
        self.samples.append((offset,residual,mid.x,mid.y,front))
        print(f'  moving P{self.index+1}: {"front" if front else "side"} {angle:+d}, range {d}, predicted {er:.1f}, offset {offset:+.1f}')
        good = [v for v in self.samples if v[1] is not None]
        groups = [[v for v in good if abs(v[1]-r[1]) <= LOC_CONFIRM_TOL/2] for r in good]
        if not groups:
            return False
        cluster = max(groups,key=len)
        if len(cluster)<2 or all(v[4] for v in cluster):
            return False
        angles = [v[0] for v in cluster]
        spatial = max(math.hypot(v[2]-w[2],v[3]-w[3]) for v in cluster for w in cluster)
        if max(angles)-min(angles)<7 and spatial<8:
            return False
        early = len(cluster)==2
        if early and (max(abs(a) for a in angles)>18 or max(abs(v[1]) for v in cluster)>15):
            return False
        bad = [v[0] for v in self.samples if v[1] is None and not v[4]]
        bracketed = (not early and not any(v[4] for v in cluster) and
                     any(a < min(angles) for a in bad) and any(a > max(angles) for a in bad))
        if not bracketed and not early and len(self.used)<5:
            return False
        residuals = sorted(v[1] for v in cluster)
        rr = (residuals[(len(residuals)-1)//2]+residuals[len(residuals)//2])/2
        rb = sum(angles)/len(angles)
        er,eb,_ = pose.filter.measurement(self.index)
        distance = er+rr
        if not MIN_SCAN_RANGE <= distance <= MAX_SCAN_RANGE:
            return False
        accepted = pose.filter.observe(self.index,distance,wrap(eb+rb),edge=True,
                                       range_only=not bracketed,noise_scale=2.4 if early else 1.7)
        if accepted:
            self.done = True
            print(f'  moving localization accepted for P{self.index+1} ({"range + bearing" if bracketed else "range only"})')
        else:
            self.samples.clear()
        return accepted


def snake_path(start, end, heading, direction, aim_deg=0.):
    """Smooth cubic in course coordinates. The end tangent points aim_deg toward the course axis (toward the next post); 0 = horizontal."""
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
    m1 = -math.copysign(math.tan(math.radians(aim_deg)),y1) if abs(y1) > 1e-6 else 0.
    # Cubic Hermite, slope is dy per positive course progress.
    def point(u):
        u = max(0., min(1., u))
        y = (2*u**3-3*u**2+1)*y0+(u**3-2*u**2+u)*span*m0+(-2*u**3+3*u**2)*y1+(u**3-u**2)*span*m1
        return x0+direction*span*u, y
    point.end_slope = m1
    return point, span


def snake_obstacles(pose, all_round=False):
    """Mapped posts that the cart could still run into.

    Both seen landmarks and soft-prior locations of unseen posts are included.
    Posts that are retired (already circled) or strictly behind the cart's
    heading are dropped: driving forward only moves away from them. A pivot in
    place sweeps the whole footprint, so pivots ask for `all_round=True`.
    """
    f = pose.filter
    a = math.radians(pose.h)
    ux, uy = math.cos(a), math.sin(a)
    out = []
    for i in range(f.count):
        if i in f.retired:
            continue
        px, py = f.post(i)
        if not all_round and (px-pose.x)*ux + (py-pose.y)*uy < 0:
            continue
        out.append((px,py))
    return out


def snake_plan(pose, end, direction):
    point, span = snake_path((pose.x,pose.y),end,pose.h,direction,SNAKE_AIM[0])
    obstacles = snake_obstacles(pose)
    need = ROBOT_RADIUS+POST_RADIUS+VERIFY_GEOMETRY_MARGIN
    # Dense sampling with an extra 0.5 cm allowance for between-sample distance.
    steps = max(100, math.ceil(span*4))
    gap = _closest([point(i/steps) for i in range(steps+1)],obstacles)
    # if gap < need+0.5:
    #    raise RuntimeError(f'Snake planned curve too close: {gap:.1f} cm vs {need+0.5:.1f}; stopped')
    return point, span, pose.x


def snake_lookahead(point, span, x0, pose, direction):
    progress = max(0., direction*(pose.x-x0))
    # Look ahead beyond the apex on its tangent. Avoid shrinking the pursuit
    # distance to zero, which would command a sharp turn at the waypoint.
    u = (progress+SNAKE_LOOKAHEAD)/span
    tx,ty = point(u)
    if u > 1:
        tx += direction*(u-1)*span
        ty += getattr(point,'end_slope',0.)*(u-1)*span
    a = math.radians(pose.h)
    dx,dy = tx-pose.x,ty-pose.y
    forward = dx*math.cos(a)+dy*math.sin(a)
    lateral = -dx*math.sin(a)+dy*math.cos(a)
    if forward <= 1:
        raise RuntimeError('Snake pursuit target not forward; stopped')
    curvature = 2*lateral/max(1.,dx*dx+dy*dy)
    return curvature, progress


def snake_arc_gap(pose, curvature, length, obstacles):
    """Exact closest mapped centre to a finite straight segment or circular arc.

    Avoid repeated discretized path sampling inside the speed-limit search.
    """
    a = math.radians(pose.h)
    ca, sa = math.cos(a), math.sin(a)
    length = max(0., length)
    if abs(curvature) < 1e-8:
        return min((math.hypot(px-pose.x-t*ca, py-pose.y-t*sa)
                    for px,py in obstacles
                    for t in (max(0.,min(length,(px-pose.x)*ca+(py-pose.y)*sa)),)), default=math.inf)
    k = curvature
    cx,cy = pose.x-sa/k, pose.y+ca/k
    radius = abs(1/k)
    sweep = k*length
    ex = pose.x+(math.sin(a+sweep)-sa)/k
    ey = pose.y+(ca-math.cos(a+sweep))/k
    start_angle = math.atan2(pose.y-cy,pose.x-cx)
    gap=math.inf
    for px,py in obstacles:
        gap=min(gap,math.hypot(px-pose.x,py-pose.y),math.hypot(px-ex,py-ey))
        angle=math.atan2(py-cy,px-cx)
        progress=((angle-start_angle) if k>0 else (start_angle-angle))%(2*math.pi)
        if progress <= abs(sweep)+1e-12:
            gap=min(gap,abs(math.hypot(px-cx,py-cy)-radius))
    return gap


def arc_join_state(pose, post_index, side):
    """Where would a concentric arc around the post start from the CURRENT pose?

    Returns (radius, entry_error): radius is the distance to the post, entry_error is
    how far the heading is from the circle's tangent at this point (0 = tangent).
    """
    px, py = pose.filter.post(post_index)
    rx, ry = pose.x-px, pose.y-py
    tangent = wrap(math.degrees(math.atan2(ry,rx)) - 90.0*side)
    return math.hypot(rx,ry), wrap(pose.h-tangent)


def snake_arc_clear(pose, curvature, length, obstacles):
    return snake_arc_gap(pose,curvature,length,obstacles) >= (ROBOT_RADIUS+POST_RADIUS+VERIFY_GEOMETRY_MARGIN+0.5-SNAKE_ROLLING_SLACK)


def arc_check_length(velocity):
    return max(10.,velocity*0.5+5.,velocity*0.15+velocity**2/(2*SNAKE_ASSUMED_BRAKE)+3.)


ROOM_LOOKAHEAD_CM = 45.0   # only posts within about one braking distance along the held curve limit speed


def free_room(pose, curvature, obstacles, front, front_is_known_post=False):
    """Distance we may still travel before the held curve nears a mapped post ahead,
    or before an UNEXPLAINED forward echo. A big number means "no limit".

    Only posts in front of the robot count, and only within ROOM_LOOKAHEAD_CM: the
    planned path already curves around the post we are passing, so extending the
    current curvature 150 cm sideways into it only made the robot crawl at every apex.
    An echo that matches a mapped post is not an obstacle (the close-echo cap and the
    braking check handle it), so it does not limit speed here."""
    a = math.radians(pose.h)
    ca, sa = math.cos(a), math.sin(a)
    ahead = [(px,py) for px,py in obstacles if (px-pose.x)*ca+(py-pose.y)*sa > 0.]
    room = 1e6
    if ahead and not snake_arc_clear(pose,curvature,ROOM_LOOKAHEAD_CM,ahead):
        lo, hi = 0., ROOM_LOOKAHEAD_CM
        for _ in range(8):
            mid = (lo+hi)/2
            if snake_arc_clear(pose,curvature,mid,ahead):
                lo = mid
            else:
                hi = mid
        room = lo-SNAKE_ARC_PREVIEW_CM
    if front is not None and not front_is_known_post:
        room = min(room,front-15.-SNAKE_RANGE_RESERVE)
    return room


def speed_for_room(room, velocity, command):
    """Highest speed from which we can still stop inside `room` (blind time + braking).

    Never raises a command on an uncalibrated model; the floor is SLOW_SPEED.
    """
    a, t = SNAKE_ASSUMED_BRAKE, SNAKE_FRONT_MAX_AGE
    if room <= 0:
        return SLOW_SPEED
    allowed = max(0., math.sqrt((a*t)**2+2*a*room)-a*t)
    units_per_cm_s = command/max(velocity,1.) if command > 0 else 12.
    units_per_cm_s = max(8.,min(18.,units_per_cm_s))
    return min(DRIVE_SPEED,max(SLOW_SPEED,allowed*units_per_cm_s))


def profile_speed(ratio, first_approach, recovering, near_post):
    """The simple part of the speed rule: how fast this kind of motion may go."""
    if recovering:
        return SNAKE_ARC_RECOVERY_SPEED
    speed = SNAKE_CURVE_SPEED if abs(ratio) > 0.18 else SNAKE_CRUISE
    if first_approach or near_post:
        speed = min(speed,SNAKE_FIRST_APPROACH_SPEED if first_approach else SNAKE_NEAR_POST_SPEED)
    return speed


def recovery_plan(bus, pose, end, direction):
    """Replan at rest. Try bounded heading changes only with pivot clearance."""
    def checked_plan(candidate):
        trial = Pose()
        trial.x,trial.y,trial.h,trial.filter = pose.x,pose.y,candidate,pose.filter
        try:
            plan = snake_plan(trial,end,direction)
            k,_ = snake_lookahead(*plan,trial,direction)
        except RuntimeError:
            return None
        if abs(k*ARC_TRACK/2)>SNAKE_MAX_RATIO or not snake_arc_clear(trial,k,10.,snake_obstacles(trial)):
            return None
        return plan
    if not snake_arc_clear(pose,0.,0.,snake_obstacles(pose)):
        raise RuntimeError("Recovery pose inside mapped clearance boundary; stopped")
    plan=checked_plan(pose.h)
    if plan is not None:
        return plan
    origin=pose.h
    # Choose the smallest feasible rotation; no blind translation or reversal.
    for offset in (10.,-10.,20.,-20.):
        candidate=origin+offset
        if checked_plan(candidate) is None:
            continue
        search_pivot(bus,pose,candidate)
        plan=checked_plan(pose.h)
        if plan is not None:
            return plan
        # The actual encoder-reported pivot did not yield a safe path.
        break
    raise RuntimeError('No safe recovery curve from stopped pose; stopped')


def rolling_integrate(bus, pose, previous):
    current = read_encoders(bus)
    ds = distance_travelled(previous,current)*ROLLING_DIST_GAIN
    delta = encoder_delta(previous,current)
    dh = sum(sign*d*90/c for sign,d,c in zip((1,1,-1,-1),delta,ARC_COUNTS_PER_90))/4
    left,right = (delta[0]+delta[1])/2,(delta[2]+delta[3])/2
    slip = 0.0
    if ds > 0 and abs(left+right) > 10:      # forward motion only; skip the tiny, noisy steps at a standstill
        yaw_gain,dist_gain,slip = rolling_curve((left-right)/(left+right))
        dh *= yaw_gain
        ds *= dist_gain
    if ds > 0:
        dh += ROLLING_YAW_BIAS*ds/100.   # turning the wheel counts do not show (see ROLLING_YAW_BIAS)
    if slip:
        a = math.radians(dh/2.0+slip)    # the ground track is rotated by the slip angle
        pose.motion(ds,dh,'rolling',local_delta=(ds*math.cos(a),ds*math.sin(a)))
    else:
        pose.motion(ds,dh,'rolling')
    return current, ds


def rolling_stop(bus, pose, previous, sonar, observation=None, stop_target=None):
    stop(bus)
    # Account for the actual coast before changing the reference pose.
    results = []
    until = time.monotonic()+SETTLE
    while time.monotonic() < until:
        previous,_ = rolling_integrate(bus,pose,previous)
        diag("motion", pose, motion="coast/settle")
        if sonar.active:
            result = sonar.poll(pose)
            if result is not None:
                results.append(result)
        time.sleep(SAMPLE)
    previous,_ = rolling_integrate(bus,pose,previous)
    diag("motion", pose, motion="settled")
    # Drain any outstanding ping; the chassis is stopped.
    while sonar.pending is not None:
        result = sonar.poll(pose)
        if result is not None:
            results.append(result)
        time.sleep(0.01)
    sonar.pause(pose)
    if stop_target is not None and math.hypot(pose.x-stop_target[0],pose.y-stop_target[1]) > SNAKE_STOP_TOL:
        raise RuntimeError("Snake stopped outside apex tolerance")
    if observation is not None:
        for result in results:
            observation.add(result,pose)
    return previous


def scan_velocity_limit(sonar, curvature):
    """Budget motion during a ping; do not relax validation of actual motion."""
    latency = max(SNAKE_SCAN_RTT_FLOOR, sonar.worst_rtt) + SNAKE_SCAN_RTT_RESERVE
    translation_limit = SNAKE_SCAN_TRAVEL_BUDGET / latency
    yaw_per_cm = abs(math.degrees(curvature))
    rotation_limit = SNAKE_SCAN_TURN_BUDGET / (latency * yaw_per_cm) if yaw_per_cm > 1e-6 else math.inf
    return min(SNAKE_SCAN_MAX_VELOCITY, translation_limit, rotation_limit)


def stopping_horizon(v):
    return max(MIN_SCAN_RANGE, v*SNAKE_FRONT_MAX_AGE + v*v/(2*SNAKE_ASSUMED_BRAKE) + 15.)


def matching_front_post(sonar, pose):
    """Unique association only, using pose at ping midpoint, not current pose."""
    if sonar.front_pose is None or sonar.front_distance is None:
        return None
    d = sonar.front_distance
    if not NEAR_MATCH_MIN_CM < d <= MAX_SCAN_RANGE:
        return None
    candidates = []
    # A 46-55 cm echo can only slow the robot, and the pose heading is rarely perfect
    # while we turn past a post, so accept a wider bearing there.
    angle_tol = NEAR_ECHO_MATCH_ANGLE if d <= MIN_SCAN_RANGE else SNAKE_ECHO_MATCH_ANGLE
    for k in range(pose.filter.count):
        r,b = expected_view(sonar.front_pose,*pose.filter.post(k))
        if abs(r-d)<=SNAKE_ECHO_MATCH_TOL and abs(b)<=angle_tol:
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
                confirm = [scanner.look(angle)]
                if all(v is not None and MIN_SCAN_RANGE<=v<=MAX_SCAN_RANGE and abs(v-best)<=LOC_CONFIRM_TOL/2 for v in confirm):
                    scanner.look(0)
                    if pose.filter.observe(index,(best+sum(confirm))/(1+len(confirm)),angle,edge=True,range_only=True,noise_scale=1.8):
                        print(f'  targeted stationary localization P{index+1} accepted (range only)')
                        return True
                    return False
    scanner.look(0)
    return False


def search_pivot(bus, pose, heading):
    # A pivot sweeps the entire chassis. Never pivot when the mapped clearance
    # is already marginal, or blindly translate while searching for a post.
    need = ROBOT_RADIUS+POST_RADIUS+VERIFY_GEOMETRY_MARGIN+SNAKE_SEARCH_PIVOT_MARGIN
    if any(math.hypot(pose.x-px,pose.y-py)<need for px,py in snake_obstacles(pose,all_round=True)):
        raise RuntimeError('Insufficient mapped clearance for search pivot; stopped')
    error = wrap(heading-pose.h)
    if abs(error)>2.5:
        turn_by(bus,pose,error)


def recover_post(bus, scanner, pose, index, direction, side, prefer_full=False):
    """After reaching a post apex: targeted scan, both sides, bounded chassis search."""
    if not prefer_full and targeted_fix(scanner,pose,index):
        return
    try:
        locate_post(scanner,pose,side,index)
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
            locate_post(scanner,pose,scan_side,index)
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


def passing_post_fix(result, pose, index):
    """Free extra measurement: the forward ping early in a leg points at the post we are about to pass.

    Range only, tight association, and it must be the only mapped post that explains the echo.
    """
    angle,target,d,mid,span,rotation = result
    if target is not None or d is None or not 60.0 <= d <= PASS_FIX_MAX_CM:
        return False
    if span > (PASS_FIX_MAX_TRAVEL if FORWARD_ONLY else SNAKE_PING_MAX_TRAVEL) or rotation > SNAKE_PING_MAX_TURN:
        return False
    er,eb = expected_view(mid,*pose.filter.post(index))
    if abs(eb) > PASS_FIX_MAX_BEARING or abs(d-er) > PASS_FIX_MAX_RESIDUAL:
        return False
    for k in range(pose.filter.count):
        if k == index:
            continue
        r,b = expected_view(mid,*pose.filter.post(k))
        if abs(d-r) <= SNAKE_ECHO_MATCH_TOL and abs(b) <= SNAKE_ECHO_MATCH_ANGLE:
            return False
    er_now,eb_now,_ = pose.filter.measurement(index)
    print(f'  passing-post range P{index+1}: echo {d:.1f}, predicted {er:.1f}')
    return pose.filter.observe(index,er_now+(d-er),eb_now,edge=False,range_only=True,noise_scale=PASS_FIX_NOISE_SCALE)


@track("rolling")
def rolling_segment(bus, scanner, sonar, pose, endpoint, direction, next_index,
                    must_stop, previous, command, exit_speed=None, arc_entry=None, scan_start=None, pass_index=None, yaw_bias=0.0, cruise=None):
    """Move to a post apex and search for the following post concurrently."""
    end = endpoint()
    SNAKE_AIM[0] = SNAKE_APEX_AIM_DEG if next_index is not None else 0.0
    print(f'  snake toward ({end[0]:.1f},{end[1]:.1f}), look ahead for {"none" if next_index is None else "P"+str(next_index+1)}')
    point,span,x0 = snake_plan(pose,end,direction)
    diag_plan(point,span,end,direction,pose)
    distance_limit = span*2+80
    obs = MovingObservation(next_index,scan_start)
    pass_fixes = 0
    fix_counts = {}      # post index -> fixes taken on this leg
    fix_at = {}          # post index -> distance travelled on this leg when its last fix was taken
    launch_from_rest = command == 0
    launch_start = time.monotonic()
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
    arc_recoveries = 0
    first_approach = direction == 1 and (pass_index == 0 if FORWARD_ONLY else len(pose.filter.seen) == 1)
    leg_fixes = 0
    soft_logged = False
    # Prefer frequent front pings; bounded two-side bursts only with ample freshness. At most one request in flight.
    while True:
        previous,ds = rolling_integrate(bus,pose,previous)
        if yaw_bias and ds > 0:
            pose.motion(0.,yaw_bias*ds/100.,'rolling')   # known unseen rotation, see POST_ARC_YAW_BIAS
        now = time.monotonic()
        dt = max(0.001, now-last)
        last = now
        total += max(0.,ds)
        if dt > 0.02:    # the first pass of a leg covers encoder motion from BEFORE `last` was set; dividing it by a tiny dt gave a fake 66 cm/s
            velocity = 0.7*velocity+0.3*max(0.,ds/dt)
        result = sonar.poll(pose)
        if result is not None and next_index is not None:
            if obs.add(result,pose):
                end = endpoint()
                if direction*(end[0]-pose.x) > ARRIVE_TOL:
                    point,span,x0 = snake_plan(pose,end,direction)
                    diag_plan(point,span,end,direction,pose)
                else:
                    # The correction moved us to the apex; stop or advance only
                    # if both coordinate and clearance checks agree below.
                    pass
        if (result is not None and result[1] is None and pass_fixes < 2*PASS_FIX_MAX_PER_LEG):
            fixed_one = False
            # The post being passed, and (v2) the post that follows: the aimed path points the beam at it near the apex.
            # v3: the allowance is per POST, and a second fix on the same post must come from a new spot
            # (PASS_FIX_MIN_SPACING_CM further along). Before, three fixes on the post we were leaving, taken within
            # 2 cm of each other at the start of the leg, used up the whole allowance and the P2 echo near the apex was never used.
            for fix_index in ([pass_index] if not FORWARD_ONLY else [pass_index,next_index]):
                if fix_index is None or fix_index not in pose.filter.seen:
                    continue
                if fix_counts.get(fix_index,0) >= PASS_FIX_MAX_PER_LEG or total-fix_at.get(fix_index,-1e9) < PASS_FIX_MIN_SPACING_CM:
                    continue
                if passing_post_fix(result,pose,fix_index):
                    fixed_one = True
                    fix_counts[fix_index] = fix_counts.get(fix_index,0)+1
                    fix_at[fix_index] = total
                    break
            if fixed_one:
                pass_fixes += 1
                leg_fixes += 1
                end = endpoint()
                if direction*(end[0]-pose.x) > ARRIVE_TOL:
                    point,span,x0 = snake_plan(pose,end,direction)
                    diag_plan(point,span,end,direction,pose)
        # Record the exact pre-check state, even if the next condition aborts.
        diag("sample", pose, velocity_cm_s=velocity, command=command, front_cm=sonar.front_distance,
             front_age_s=None if sonar.front_time is None else now-sonar.front_time,
             horizon_cm=stopping_horizon(velocity), target=list(end), remaining_cm=direction*(end[0]-pose.x),
             next_post=None if next_index is None else next_index+1, localized=obs.done)
        # Check freshness and close echoes before allowing a rolling handoff.
        if now-sonar.front_time > SNAKE_FRONT_MAX_AGE:
            raise RuntimeError('No fresh forward sonar report; stopped')
        if (sonar.front_distance is not None and sonar.front_distance <= MIN_SCAN_RANGE
                and matching_front_post(sonar,pose) is None):
            # Near-range echo that no mapped post explains (or below the hard floor): stop.
            # A 46-55 cm echo that matches a mapped post only slows us (see 'close echo').
            stop(bus)  # stop before doing any extra diagnostic calculations
            # Diagnostic-only preview of the check the controller never reached.
            try:
                k,_ = snake_lookahead(point,span,x0,pose,direction)
                length = arc_check_length(velocity)
                diag("event", pose, reason="Near-range rule triggered BEFORE arc clearance check", front_cm=sonar.front_distance,
                     threshold_cm=MIN_SCAN_RANGE, horizon_cm=stopping_horizon(velocity), velocity_cm_s=velocity,
                     gap_cm=snake_arc_gap(pose,k,length,snake_obstacles(pose)), required_cm=ROBOT_RADIUS+POST_RADIUS+VERIFY_GEOMETRY_MARGIN+0.5,
                     curvature=k, preview_cm=length, preview=diag_preview(pose,k,length), hypothetical=True)
            except Exception:
                diag("event", pose, reason="Near-range rule triggered; preview unavailable", front_cm=sonar.front_distance, threshold_cm=MIN_SCAN_RANGE)
            raise RuntimeError(f'Forward echo {sonar.front_distance:.1f} cm in unreliable near range; stopped')
        remain = direction*(end[0]-pose.x)
        lateral_error = abs(end[1]-pose.y)
        stopping = must_stop or (not FORWARD_ONLY and next_index is not None and not obs.done)
        measure = MEASURE_APEX_STOPS and arc_entry is None
        joined = False
        if arc_entry is not None and not stopping and remain > SNAKE_APEX_TOL and remain < 45.:
            # Join the circle where our heading already matches its tangent, instead of
            # waiting for an apex we usually reach still turning.
            join_r, join_e = arc_join_state(pose,*arc_entry)
            joined = ARC_JOIN_R_MIN <= join_r <= ARC_JOIN_R_MAX and abs(join_e) <= ARC_JOIN_TOL_DEG
            if joined:
                print(f'  tangent join: radius {join_r:.1f} cm, heading {join_e:+.1f} deg from tangent, {remain:.1f} cm before apex')
        if joined or remain <= SNAKE_APEX_TOL:
            if not joined and (lateral_error > (SNAKE_APEX_Y_TOL if stopping else SNAKE_APEX_Y_TOL_ROLLING) or remain < -SNAKE_APEX_Y_TOL):
                raise RuntimeError(f'Snake missed apex: forward {remain:.1f}, lateral {lateral_error:.1f}; stopped')
            if not segment_clear(pose,0,pose.h,snake_obstacles(pose)):
                raise RuntimeError('Insufficient estimated clearance at apex')
            if stopping or measure:
                previous = rolling_stop(bus,pose,previous,sonar,obs,stop_target=end)
                command = 0.
                if not segment_clear(pose,0.,pose.h,snake_obstacles(pose)):
                    raise RuntimeError("Insufficient estimated clearance after final observation")
            if measure:
                print(f'  [MEASURE] robot stopped at apex. Logged pose: x={pose.x:.1f} y={pose.y:.1f} heading={pose.h:.1f} (target x={end[0]:.1f} y={end[1]:.1f}). Measure the real x, y, heading now.')
                ask('  [MEASURE] Press Enter when done measuring (robot then continues)...')
                last = time.monotonic()
            diag("event", pose, reason="Apex reached: stationary" if stopping else ("Tangent join: rolling handoff" if joined else "Apex reached: rolling handoff"), localized=obs.done, target=list(end))
            print(f'  snake apex reached ({pose.x:.1f},{pose.y:.1f}), heading {pose.h:.1f}; {"stopped" if stopping else "rolling"}')
            return previous, command, (leg_fixes > 0 if FORWARD_ONLY else obs.done)
        # Curved-path clearance and forward echoes work together. Never waive
        # the blind-range stop or accept a communication failure as clearance.
        horizon = stopping_horizon(velocity)
        d = sonar.front_distance
        matched = matching_front_post(sonar,pose)
        close = d is not None and d <= max(horizon + SNAKE_RANGE_RESERVE,
                                           SNAKE_CLOSE_RELEASE_CM if close_logged else 0.)
        if d is not None and d <= min(horizon,SNAKE_UNEXPLAINED_MAX_CM) and matched is None:
            if rechecks >= SNAKE_RECHECK_LIMIT:
                raise RuntimeError('Unexplained forward echo persists after rechecks; stopped')
            diag("event", pose, reason="Unexplained forward echo: pause/recheck", front_cm=d, horizon_cm=horizon, velocity_cm_s=velocity)
            print(f'  unexplained forward echo {d:.1f} cm / horizon {horizon:.1f}; pausing to reassess')
            previous = rolling_stop(bus,pose,previous,sonar)
            rechecks += 1
            stationary_front_sample(scanner,sonar,pose)
            command,velocity = 0.,0.
            end = endpoint()
            if direction*(end[0]-pose.x)>SNAKE_APEX_TOL:
                point,span,x0 = snake_plan(pose,end,direction)
                diag_plan(point,span,end,direction,pose)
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
        check_length = arc_check_length(velocity)
        obstacles = snake_obstacles(pose)
        gap = snake_arc_gap(pose,curvature,check_length,obstacles)
        need = ROBOT_RADIUS+POST_RADIUS+VERIFY_GEOMETRY_MARGIN+0.5-SNAKE_ROLLING_SLACK
        if gap < need - (FORWARD_ARC_SOFT_CM if FORWARD_ONLY else 0.):
            # Stop before attempting a new trajectory; never shorten the hard
            # braking horizon simply to make an unsafe check pass.
            print(f'  arc warning: gap {gap:.1f}/{need:.1f} cm, preview {check_length:.1f} cm, velocity {velocity:.1f} cm/s, curvature {curvature:+.4f}, pose ({pose.x:.1f},{pose.y:.1f},{pose.h:.1f})')
            diag("event", pose, reason="Predicted arc clearance failed", gap_cm=gap, required_cm=need, curvature=curvature, preview_cm=check_length, preview=diag_preview(pose,curvature,check_length), velocity_cm_s=velocity)
            if arc_recoveries >= SNAKE_ARC_RECOVERY_LIMIT:
                raise RuntimeError('Predicted rolling arc too close after bounded recovery; stopped')
            previous = rolling_stop(bus,pose,previous,sonar)
            arc_recoveries += 1
            command,velocity = 0.,0.
            end = endpoint()
            if direction*(end[0]-pose.x)<=SNAKE_APEX_TOL:
                raise RuntimeError('Arc recovery stopped too near or beyond apex; stopped')
            point,span,x0 = recovery_plan(bus,pose,end,direction)
            diag_plan(point,span,end,direction,pose)
            previous = read_encoders(bus)  # possible recovery pivot already integrated
            stationary_front_sample(scanner,sonar,pose)
            last = time.monotonic()
            watch.last = last
            print(f'  arc recovery {arc_recoveries}/{SNAKE_ARC_RECOVERY_LIMIT}: checked new curve, cap {SNAKE_ARC_RECOVERY_SPEED}')
            continue
        soft_arc = FORWARD_ONLY and gap < need
        if soft_arc and not soft_logged:
            print(f'  tight pass (gap {gap:.1f}/{need:.1f} cm): slowing, not stopping')
            soft_logged = True
        # Speed = the slowest of a few simple limits.
        near_post = min((math.hypot(pose.x-px,pose.y-py) for px,py in obstacles),default=math.inf) < 100
        scan_angle = obs.angle(pose,advance=False) if not obs.done else None
        side_pending = sonar.pending is not None and sonar.pending[2] is not None
        scan_v_limit = scan_velocity_limit(sonar, curvature)
        profile = profile_speed(ratio,first_approach,arc_recoveries,near_post)
        if cruise is not None and abs(ratio) <= 0.18:
            profile = cruise     # home run only: straight stretches may go faster; curves stay at the calibrated curve speed
        if soft_arc:
            profile = min(profile,FORWARD_ARC_SOFT_SPEED)
        if scan_angle is not None or side_pending:
            # Only while a side measurement is possible or in flight.
            profile = min(profile,SNAKE_SCAN_SPEED)
            if command >= SLOW_SPEED and velocity > 1.0:
                units_per_cm_s = max(8., min(18., command/velocity))
                profile = min(profile, max(SLOW_SPEED, scan_v_limit*units_per_cm_s))
        caps = {"profile": profile,
                "room": max(speed_for_room(free_room(pose,curvature,obstacles,d,matched is not None),velocity,command),FORWARD_ROOM_FLOOR if FORWARD_ONLY else 0)}
        if close and matched is not None and gap < need+SNAKE_CLOSE_PATH_MARGIN:
            # The echo agrees with one observed post and the planned and local
            # swept arcs have passed clearance checks. Decelerate, do not abort.
            travelled = (math.hypot(pose.x-sonar.front_pose.x,pose.y-sonar.front_pose.y)
                         if sonar.front_pose is not None else 0.)
            if d-travelled <= velocity*0.15+velocity**2/(2*SNAKE_ASSUMED_BRAKE)+15.:
                diag("event", pose, reason="Immediate braking clearance failed", front_cm=d, travelled_since_ping_cm=travelled, velocity_cm_s=velocity, matched_post=matched+1, gap_cm=gap, required_cm=need)
                print(f'  mapped P{matched+1} echo {d:.1f} cm is close but the checked curve clears it by {gap:.1f} cm: slowing, not stopping')
            caps["close echo"] = SNAKE_CLOSE_SPEED
            if not close_logged:
                print(f'  mapped P{matched+1} forward echo {d:.1f} cm / horizon {horizon:.1f}; slowing along checked curve')
                close_logged = True
        else:
            close_logged = False
        launching = launch_from_rest and now-launch_start < SNAKE_LAUNCH_SECONDS
        if launching:
            caps["launch"] = SNAKE_LAUNCH_SPEED
        desired = min(caps.values())
        # Slow toward the apex: down to a crawl if we will stop there, or down
        # to the speed the next manoeuvre (the arc) wants if we roll through.
        floor = SLOW_SPEED if (stopping or measure) else exit_speed
        if floor is not None:
            fraction = max(0.,min(1.,(remain-SNAKE_APEX_TOL-(ARC_JOIN_BRAKE_LEAD_CM if arc_entry is not None else 0.))/SNAKE_BRAKE_CM))
            caps["exit"] = floor+fraction*(desired-floor)
            desired = min(desired,caps["exit"])
        command = min(desired,command+(SNAKE_LAUNCH_ACCEL if launching else SNAKE_ACCEL)*dt) if command else min(desired,SLOW_SPEED)
        left,right = command*(1+ratio),command*(1-ratio)
        scale = min(1.,DRIVE_SPEED/max(left,right,1.))
        drive(bus,left*scale,right*scale)
        diag("decision", pose, command=command, desired=desired, caps=caps, velocity_cm_s=velocity,
             front_cm=d, horizon_cm=horizon, matched_post=None if matched is None else matched+1,
             close=close, gap_cm=gap, required_cm=need, curvature=curvature, preview_cm=check_length,
             preview=diag_preview(pose,curvature,check_length), target=list(end), stopping=stopping,
             next_post=None if next_index is None else next_index+1, localized=obs.done,
             scan_velocity_limit_cm_s=scan_v_limit)
        if sonar.pending is None:
            # When a fresh, comfortably distant front echo and measured serial
            # latency allow it, take two adjacent side pings before looking forward.
            # Reserve time for BOTH the next side reply and the following front reply.
            # Otherwise retain the original one-side/one-front schedule.
            time_budget = now-sonar.front_time + 2*(sonar.worst_rtt+0.08)
            can_burst = (sonar.side_since_front == 1 and sonar.worst_rtt > 0
                         and time_budget < SNAKE_FRONT_MAX_AGE-0.10
                         and d is not None and d > max(100.,horizon+30.)
                         and not close)
            angle = obs.angle(pose) if (result is not None and (result[1] is None or can_burst)
                                        and velocity <= scan_v_limit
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
    """Servo-guided rolling out-and-back course."""
    if count < 1:
        raise ValueError('Number of posts must be positive')
    pose = Pose()
    if DIAGNOSTICS is not None:
        DIAGNOSTICS.pose = pose
    diag("motion", pose, motion="start")
    first = locate_first_post(scanner,pose)
    pose.filter = LandmarkFilter(pose,first,count)
    diag("event", pose, reason="Initial post map")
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

    def stationary_fix(index, direction, side, prefer_full=False, far_index=None):
        nonlocal previous,command,stationary_fixes
        stationary_fixes += 1
        if sonar.active or command > 0:
            # v2 rolls through apexes: the chassis and the sonar link must be stopped before the servo scan (this was the 'Arduino did not answer' crash).
            previous = rolling_stop(bus,pose,previous,sonar)
            command = 0.
        diag_phase(f"Stationary localization P{index+1}",pose)
        print(f'  stationary localization P{index+1} (fallback or after turnaround)')
        # The stopped cart should be close to its course tangent. Only pivot
        # when the conservative footprint clearance is adequate.
        base = 0 if direction==1 else 180
        if not segment_clear(pose,0,pose.h,snake_obstacles(pose)):
            raise RuntimeError('Not enough clearance for stationary recovery')
        if not (TWO_POST_SCAN and far_index is not None and locate_two_posts(scanner,pose,index,far_index,side)):
            recover_post(bus,scanner,pose,index,direction,side,prefer_full)
        if MEASURE_APEX_STOPS:
            print(f'  [MEASURE] pose after stationary fix: x={pose.x:.1f} y={pose.y:.1f} heading={pose.h:.1f}')
        if abs(wrap(base-pose.h))>45:
            search_pivot(bus,pose,base)
        previous = read_encoders(bus)
        command = 0.

    def leg(k,side,direction,radius,next_index,exit_speed=None,arc_entry=None,scan_start=None,yaw_bias=0.0,must_stop=False):
        nonlocal previous,command,moving_fixes,stationary_fixes
        diag_phase(f"{'Outbound' if direction==1 else 'Return'} P{k+1}",pose)
        if k not in pose.filter.seen:
            raise RuntimeError(f'Cannot approach unconfirmed P{k+1}')
        previous,command,found = rolling_segment(bus,scanner,sonar,pose,lambda:apex(k,side,radius),direction,next_index,must_stop,previous,command,exit_speed,arc_entry,scan_start,k,yaw_bias)
        if MEASURE_APEX_STOPS:
            print(f'  [MEASURE] pose after this leg: x={pose.x:.1f} y={pose.y:.1f} heading={pose.h:.1f}')
        if next_index is not None:
            if found:
                if command > 0:
                    moving_fixes += 1
                else:
                    stationary_fixes += 1
            else:
                heading_sigma = math.degrees(math.sqrt(max(0.,pose.filter.P[2,2])))
                if FORWARD_ONLY and heading_sigma <= FORWARD_LOST_SIGMA_DEG:
                    print(f'  no forward fix on this leg; heading sigma {heading_sigma:.1f} deg, rolling on the nominal map')
                else:
                    stationary_fix(next_index,direction,-side*direction,prefer_full=heading_sigma>12.)

    def measured_approach(k, side):
        """Replace 'trust the odometry down the last diagonal' with a real look at the last post."""
        nonlocal previous,command
        print(f'  measured approach: backing {ARC_BACKUP_CM:g} cm to look at P{k+1}, then driving level with it again')
        # Face along the course first: backing up along a still-turning diagonal heading (-17 deg) slid the robot 20 cm toward
        # the line of posts and into P3. Backing along the course axis keeps it in its lane.
        if abs(wrap(0.0-pose.h)) > 2.5:
            search_pivot(bus,pose,0.0)
            previous = read_encoders(bus)
            print(f'  faced along the course: heading {pose.h:.1f}')
        hard = ROBOT_RADIUS+POST_RADIUS+0.5                  # touching distance
        need = hard+ARC_BACKUP_MARGIN_CM                      # what we want from posts we pass
        a = math.radians(pose.h)
        posts_now = snake_obstacles(pose,all_round=True)
        closest = math.inf
        for qx,qy in posts_now:
            # The apex sits at the turnaround radius (about 32 cm) from the last post, which is
            # already inside the extra margin. Backing AWAY from a post is safe, so for each post
            # only require not getting closer than the start (but never below touching distance).
            start = math.hypot(pose.x-qx,pose.y-qy)
            limit = min(need,start)
            if start < hard:
                raise RuntimeError(f'Already {start:.1f} cm from a post (touching is {hard:.1f}); not backing up')
            for i in range(0,int(ARC_BACKUP_CM)+1,5):
                x,y = pose.x-i*math.cos(a), pose.y-i*math.sin(a)
                d = math.hypot(x-qx,y-qy)
                closest = min(closest,d)
                if d < limit-0.05:
                    raise RuntimeError(f'Not enough room to back up for the measured approach: {d:.1f} cm from post at ({qx:.0f},{qy:.0f}) after {i} cm, need {limit:.1f}; stopped')
        print(f'  backing path clear: closest approach to any post {closest:.1f} cm (touching {hard:.1f})')
        previous = straight_move(bus,pose,previous,-ARC_BACKUP_CM)
        previous = rolling_stop(bus,pose,previous,sonar)
        command = 0.
        print(f'  backed up to ({pose.x:.1f},{pose.y:.1f}), heading {pose.h:.1f}')
        try:
            stationary_fix(k,1,-side,prefer_full=True)
            print(f'  [measured approach] pose after the range+bearing fix: x={pose.x:.1f} y={pose.y:.1f} heading={pose.h:.1f}')
        except PostNotFound:
            print('  could not find the last post from here; continuing on the estimate')
        error = wrap(0.0-pose.h)
        if abs(error) > 2.5:
            turn_by(bus,pose,error)
        previous = read_encoders(bus)
        command = 0.

    try:
        for k in range(count):
            print(f'\nSNAKE POST {k+1}/{count} (outbound)')
            last = k==count-1
            stop_here = last and ARC_STOP_AND_CENTER
            leg(k,sides[k],1,LOOP_R if last else LATERAL,None if last else k+1,None if (stop_here or not last) else ARC_SPEED,None if stop_here else ((k,sides[k]) if last else None),must_stop=stop_here)
            if stop_here and ARC_MEASURED_APPROACH:
                measured_approach(k,sides[k])
                print(f'\nSNAKE POST {k+1}/{count} (level with it again)')
                leg(k,sides[k],1,LOOP_R,None,None,None,must_stop=True)
        # No stop: the last outbound leg hands over at the apex, rolling at arc speed.
        diag_phase("Turnaround",pose)
        previous,command = continuous_arc(bus,sonar,pose,count-1,sides[-1],previous,command)
        if ARC_FIX_AFTER and count >= 2:
            # The arc is open loop, so its exit heading can be several degrees off. Look at the
            # post we are about to return past, with range AND bearing, and let the filter fix heading.
            _,b_exp,_ = pose.filter.measurement(count-2)
            try:
                stationary_fix(count-2,-1,1 if b_exp > 0 else -1,prefer_full=True,far_index=count-3 if count >= 3 else None)
                print(f'  [post-arc] pose after the bearing fix: x={pose.x:.1f} y={pose.y:.1f} heading={pose.h:.1f}')
            except PostNotFound:
                print('  post-arc scan could not find the post; continuing on the arc estimate')
        print('\nSNAKE RETURN')
        for k in range(count-2,-1,-1):
            print(f'\nSNAKE POST {k+1}/{count} (returning)')
            return_radius = LATERAL + (10 if k == 0 else 0 if k == 1 else 5)
            leg(k,-sides[k],-1,return_radius,k-1 if k>0 else None,scan_start=POST_ARC_SCAN_START_CM if k==count-2 else None,yaw_bias=POST_ARC_YAW_BIAS*(-sides[-1]) if k==count-2 else 0.0)
        diag_phase("Home",pose)
        previous,command,_ = rolling_segment(bus,scanner,sonar,pose,lambda:(-HOME_OVERSHOOT_CM,0.),-1,None,True,previous,command,cruise=HOME_SPEED)
        diag_phase("Final heading",pose)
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


def check_geometry():
    """Check nominal snake transitions, not the removed diagonal route."""
    need = ROBOT_RADIUS+POST_RADIUS+VERIFY_GEOMETRY_MARGIN+0.5
    gaps=[]
    for start,end in ((LATERAL,-LATERAL),(LATERAL,-LOOP_R),(LOOP_R,-LATERAL)):
        point,_=snake_path((0.,start),(POST_SPACING,end),0.,1)
        gaps.append(_closest([point(i/400) for i in range(401)],[(0.,0.),(POST_SPACING,0.)]))
    print("Snake controller v20 scan (two-post post-arc scan; plateau bearing)")
    print(f"  odometry: curve table {ROLLING_CURVE}, yaw bias {ROLLING_YAW_BIAS} deg/100cm, distance gain {ROLLING_DIST_GAIN}")
    print(f"Snake lane {LATERAL:.1f} cm; nominal minimum centre distance {min(gaps):.1f} cm; required {need:.1f} cm")
    print(f"Turnaround radius {LOOP_R:.1f} cm; radial footprint clearance {LOOP_R-ROBOT_RADIUS-POST_RADIUS:.1f} cm")
    if min(gaps+[LOOP_R])<need:
        raise RuntimeError('Nominal snake geometry has insufficient clearance')


# =========================================================
# CALIBRATION: how much does the robot REALLY turn on a curve?
# Run:  python3 slalom_snake_v2.py calibrate
# =========================================================
CAL_SPEED = 550            # same as SNAKE_CURVE_SPEED
CAL_RATIOS = (0.15, 0.25, 0.35, 0.50, 0.70)  # the curve range the snake legs use; each is driven turning right and then left
CAL_TARGET_DEG = 90.0      # drive until the wheel counts say about this much turn
CAL_COAST_DEG = 4.0        # stop commanding this early; the robot coasts a bit
CAL_HEAD_OFFSET_CM = 6.0   # how far ahead of the robot's centre (the middle between the front and rear axles, the point odometry tracks) the point you measure sits. 6 is what your last trials fit best; MEASURE it with a ruler and put the real number here.
CAL_MAX_INCONSISTENT_CM = 10.0  # a real circular curve cannot end farther than this from the circle through your numbers; above it the trial is thrown out


CAL_STRAIGHT_CM = 150.0     # drive about this far in a straight line
CAL_STRAIGHT_COAST_CM = 10.0
CAL_STRAIGHT_TRIALS = 3


def calibrate_straight(bus):
    """Drive straight at the snake's speed and see whether the robot veers more than the wheel counts say.

    If the left and right wheel counts match but the robot still drifts to one side (one side
    grips differently), odometry believes it drove straight while it did not. That error grows
    with every centimetre driven and nothing else corrects it.
    """
    print('STRAIGHT-LINE CALIBRATION')
    print(f'Each trial: put the robot on a taped start line aimed along a long taped line (at least {CAL_STRAIGHT_CM:.0f} cm).')
    print('It drives straight and stops. Measure the same point you use for the curve trials (the head):')
    print('  forward (cm along the taped line), right (cm sideways from the line, left is negative), heading change (deg, clockwise +).')
    rows = []
    for i in range(CAL_STRAIGHT_TRIALS):
        ask(f'\nStraight trial {i+1}/{CAL_STRAIGHT_TRIALS}. Place the robot on the start line, then press Enter to drive...')
        previous = read_encoders(bus)
        x = y = h = s_total = 0.0
        command = float(SLOW_SPEED)
        last = time.monotonic()
        while s_total < CAL_STRAIGHT_CM - CAL_STRAIGHT_COAST_CM:
            time.sleep(SAMPLE)
            now = time.monotonic()
            dt, last = now - last, now
            command = min(CAL_SPEED, command + SNAKE_ACCEL * dt)
            drive(bus, command, command)
            current = read_encoders(bus)
            ds = distance_travelled(previous, current) * ROLLING_DIST_GAIN
            dh = sum(sg*d*90/c for sg, d, c in zip((1, 1, -1, -1), encoder_delta(previous, current), ARC_COUNTS_PER_90)) / 4
            previous = current
            mid = math.radians(h + dh / 2)
            x += ds * math.cos(mid); y += ds * math.sin(mid); h += dh; s_total += ds
        stop(bus)
        until = time.monotonic() + SETTLE
        while time.monotonic() < until:
            time.sleep(SAMPLE)
            current = read_encoders(bus)
            ds = distance_travelled(previous, current) * ROLLING_DIST_GAIN
            dh = sum(sg*d*90/c for sg, d, c in zip((1, 1, -1, -1), encoder_delta(previous, current), ARC_COUNTS_PER_90)) / 4
            previous = current
            mid = math.radians(h + dh / 2)
            x += ds * math.cos(mid); y += ds * math.sin(mid); h += dh; s_total += ds
        print(f'  Robot believes: forward {x:.1f} cm, right {y:.1f} cm, heading {h:+.1f} deg, distance {s_total:.1f} cm')
        try:
            real_x = float(ask('  MEASURED forward cm: '))
            real_y = float(ask('  MEASURED right cm (left = negative): '))
            real_h = float(ask('  MEASURED heading change deg (clockwise +): '))
        except ValueError:
            print('  Not a number; skipping this trial.')
            continue
        th = math.radians(real_h)
        cx = real_x - CAL_HEAD_OFFSET_CM * (math.cos(th) - 1.0)
        cy = real_y - CAL_HEAD_OFFSET_CM * math.sin(th)
        bias = (real_h - h) / (s_total / 100.0)
        print(f'  centre really ended at forward {cx:.1f}, right {cy:.1f}')
        print(f'  odometry error at the centre: forward {x-cx:+.1f} cm, right {y-cy:+.1f} cm, heading {h-real_h:+.1f} deg')
        print(f'  -> unseen turning: {bias:+.2f} deg per 100 cm (+ = really turned clockwise/right more than the counts show); distance real/believed {cx/x:.3f}')
        rows.append((bias, cx / x))
    if rows:
        mean = sum(r[0] for r in rows) / len(rows)
        spread = max(r[0] for r in rows) - min(r[0] for r in rows)
        print(f'\nSTRAIGHT RESULT: unseen turning {mean:+.2f} deg per 100 cm (trials differ by {spread:.2f}), distance real/believed {sum(r[1] for r in rows)/len(rows):.3f}')
        if spread > max(1.0, abs(mean)):
            print('The trials disagree by more than the effect itself: the drift is random, not a steady bias. Do not put a bias in; tell me the numbers.')
        else:
            print('Paste into the file:')
            print(f'  ROLLING_YAW_BIAS = {mean:.2f}')


def calibrate_curves(bus):
    """Drive fixed-radius curves from rest; you tape-measure where the robot really ended up.

    Dead reckoning turns wheel counts into heading with ARC_COUNTS_PER_90, which was measured
    by spinning in place. On a curve the wheels slip differently, so the same counts mean a
    different real turn. This finds the correction from your tape measurements.
    """
    print('CURVE CALIBRATION')
    print('Each trial: put the robot on a taped start line, wheels aligned with a taped line')
    print('pointing forward. It drives one curve and stops. Then measure from the START point,')
    print('using the start heading as the forward axis:')
    print('  forward (cm), right (cm, left is negative), and the heading change (deg, clockwise +).')
    trials = []
    plan = [(r, side) for r in CAL_RATIOS for side in (+1, -1)]
    for ratio, side in plan:
        name = f'ratio {ratio:.2f} turning {"RIGHT" if side > 0 else "LEFT"}'
        ask(f'\nTrial: {name}. Place the robot on the start line, then press Enter to drive...')
        previous = read_encoders(bus)
        x = y = h = s_total = 0.0
        sum_l = sum_r = 0.0
        command = float(SLOW_SPEED)
        last = time.monotonic()
        while True:
            time.sleep(SAMPLE)
            now = time.monotonic()
            dt, last = now - last, now
            command = min(CAL_SPEED, command + SNAKE_ACCEL * dt)
            r = ratio * side
            drive(bus, command * (1 + r), command * (1 - r))
            current = read_encoders(bus)
            ds = distance_travelled(previous, current) * ROLLING_DIST_GAIN
            dl = encoder_delta(previous, current)
            sum_l += (dl[0] / COUNTS_PER_CM[0] + dl[1] / COUNTS_PER_CM[1]) / 2.0
            sum_r += (dl[2] / COUNTS_PER_CM[2] + dl[3] / COUNTS_PER_CM[3]) / 2.0
            dh = sum(sg*d*90/c for sg, d, c in zip((1, 1, -1, -1), encoder_delta(previous, current), ARC_COUNTS_PER_90)) / 4
            previous = current
            mid = math.radians(h + dh / 2)
            x += ds * math.cos(mid); y += ds * math.sin(mid); h += dh; s_total += ds
            if abs(h) >= CAL_TARGET_DEG - CAL_COAST_DEG:
                break
        stop(bus)
        until = time.monotonic() + SETTLE
        while time.monotonic() < until:   # keep counting while it coasts to a halt
            time.sleep(SAMPLE)
            current = read_encoders(bus)
            ds = distance_travelled(previous, current) * ROLLING_DIST_GAIN
            dl = encoder_delta(previous, current)
            sum_l += (dl[0] / COUNTS_PER_CM[0] + dl[1] / COUNTS_PER_CM[1]) / 2.0
            sum_r += (dl[2] / COUNTS_PER_CM[2] + dl[3] / COUNTS_PER_CM[3]) / 2.0
            dh = sum(sg*d*90/c for sg, d, c in zip((1, 1, -1, -1), encoder_delta(previous, current), ARC_COUNTS_PER_90)) / 4
            previous = current
            mid = math.radians(h + dh / 2)
            x += ds * math.cos(mid); y += ds * math.sin(mid); h += dh; s_total += ds
        print(f'  Robot believes: forward {x:.1f} cm, right {y:.1f} cm, heading {h:+.1f} deg, path length {s_total:.1f} cm')
        try:
            real_x = float(ask('  MEASURED forward cm: '))
            real_y = float(ask('  MEASURED right cm (left = negative): '))
            real_h = float(ask('  MEASURED heading change deg (clockwise +): '))
        except ValueError:
            print('  Not a number; skipping this trial.')
            continue
        if abs(h) < 5 or abs(real_h) < 5:
            print('  Too little turn to use; skipping.')
            continue
        # You measured the HEAD (CAL_HEAD_OFFSET_CM ahead of the centre). The head swings sideways
        # as the robot turns, so convert to where the CENTRE ended up (what odometry tracks).
        th = math.radians(real_h)
        d = CAL_HEAD_OFFSET_CM
        cx = real_x - d * (math.cos(th) - 1.0)
        cy = real_y - d * math.sin(th)
        theta = math.radians(abs(real_h))
        chord = math.hypot(cx, cy)
        yaw_gain = abs(real_h) / abs(h)
        # Chord an ideal circular curve with the COUNTED path length and the REAL turn would have.
        ideal_chord = 2.0 * (s_total / theta) * math.sin(theta / 2.0) if theta > 0.05 else s_total
        dist_gain = chord / ideal_chord if ideal_chord > 1 else float('nan')
        # On a circular curve the chord points half the turn away from straight ahead; the rest is slip.
        slip = wrap(math.degrees(math.atan2(cy, cx)) - real_h / 2.0)
        counted_ratio = (sum_l - sum_r) / (sum_l + sum_r) if abs(sum_l + sum_r) > 1 else 0.0
        print(f'  centre really ended at forward {cx:.1f}, right {cy:.1f} (head measurement corrected by {d:.0f} cm)')
        print(f'  odometry error at the centre: forward {x-cx:+.1f} cm, right {y-cy:+.1f} cm, heading {h-real_h:+.1f} deg')
        print(f'  -> counted ratio {counted_ratio:+.3f}: yaw gain {yaw_gain:.3f}, distance gain {dist_gain:.3f}, slip angle {slip:+.1f} deg')
        trials.append((counted_ratio, yaw_gain, dist_gain, slip))
    if not trials:
        print('No usable trials.')
        return
    print('\nRESULTS: one row per trial (counted ratio, yaw gain, distance gain, slip angle)')
    trials.sort()
    for t in trials:
        print(f'  ({t[0]:+.3f}, {t[1]:.3f}, {t[2]:.3f}, {t[3]:+.1f}),')
    # Rows that came out close together in ratio are averaged so noise does not zig-zag the table.
    rows, group = [], [trials[0]]
    for t in trials[1:]:
        if abs(t[0] - group[-1][0]) <= 0.04:
            group.append(t)
        else:
            rows.append(group)
            group = [t]
    rows.append(group)
    table = [tuple(sum(t[i] for t in g) / len(g) for i in range(4)) for g in rows]
    if not any(abs(r[0]) < 0.02 for r in table):
        table.append((0.0, 1.0, 1.0, 0.0))
        table.sort()
    print('\nPaste into the file (replaces the whole ROLLING_CURVE table):')
    print('ROLLING_CURVE = (')
    for r in table:
        print(f'    ({r[0]:.3f}, {r[1]:.3f}, {r[2]:.3f}, {r[3]:.1f}),')
    print(')')
    print('Check the rows: yaw gain should stay near 1.0-1.2 and the slip angle should change smoothly with ratio. A single row far from its neighbours is probably a measurement slip: repeat that trial.')


def main():
    global RECORDER, DIAGNOSTICS
    if 'align' in sys.argv[1:]:
        # No driving. Aim the robot at a post, sweep, read the bearing; turn the robot by a known angle and sweep again.
        scanner = Scanner(ARDUINO_PORT)
        try:
            print('ALIGNMENT CHECK (the robot does not move).')
            print('1) Lay a straightedge along the CHASSIS side, pointing exactly at the middle of post 1.')
            print('2) Sweep. The reading with the chassis exactly aimed is your FIRST_ALIGN_ZERO_DEG.')
            print('3) Turn the robot about 10 degrees CLOCKWISE (to its right) and sweep again. With FIRST_ALIGN_SIGN = 1 the reading should drop by about 10; if it rises by about 10, set FIRST_ALIGN_SIGN = -1.')
            while True:
                ask('\nPress Enter to sweep (Ctrl+C to quit)...')
                reads = [scanner.look(0) for _ in range(3)]
                good = sorted(r for r in reads if r is not None)
                if not good:
                    print('  no echo straight ahead; aim at the post and try again')
                    continue
                distance = good[len(good)//2]
                print(f'  post about {distance:.1f} cm ahead')
                raw = measure_first_post_bearing(scanner, distance)
                print(f'  RAW SWEEP CENTRE {raw:+.1f} deg (+ = servo right of the robot)')
        except KeyboardInterrupt:
            print('\nDone.')
        finally:
            scanner.ser.close()
        return
    if 'calibrate' in sys.argv[1:]:
        with SMBus(1) as bus:
            try:
                stop(bus)
                if 'curves' not in sys.argv[1:]:
                    calibrate_straight(bus)
                if 'straight' not in sys.argv[1:]:
                    calibrate_curves(bus)
            except KeyboardInterrupt:
                print('\nStopped.')
            finally:
                stop(bus)
        return
    args=[a for a in sys.argv[1:] if a not in ('run','snake')]
    if len(args)>1 or any(not a.isdecimal() for a in args):
        raise SystemExit('Usage: python3 slalom.py [number_of_posts]')
    signal.signal(signal.SIGHUP,lambda s,f:sys.exit(0))
    signal.signal(signal.SIGTERM,lambda s,f:sys.exit(0))
    rec=RECORDER=start_recording('snake')
    sys.stdout=rec
    outcome='completed'
    try:
        with SMBus(1) as bus:
            scanner=None
            try:
                stop(bus)
                check_geometry()
                num=int(args[0]) if args else int(ask('Number of posts [4]: ') or 4)
                if num<1:
                    raise ValueError('Number of posts must be positive')
                scanner=Scanner(ARDUINO_PORT)
                ask('Robot on the start line, facing post 1. Press Enter to go (Ctrl+C stops)...')
                start_timer()
                try:
                    DIAGNOSTICS = DiagnosticRecorder(rec.path)
                except OSError as exc:
                    print("WARNING: cannot open diagnostic trace:", exc)
                run_snake(bus,scanner,num)
            finally:
                try:
                    stop(bus)
                    print('Motors stopped')
                finally:
                    if scanner is not None:
                        scanner.ser.close()
    except KeyboardInterrupt:
        outcome='stopped by user (Ctrl+C)'
        print('MANUAL STOP')
    except SystemExit:
        outcome='terminated by signal'
        raise
    except Exception as error:
        outcome=f'error: {error}'
        print('ERROR:',error)
        diag("event", reason=str(error))
    finally:
        ended = time.monotonic()
        archive_files = [rec.path] + ([DIAGNOSTICS.path, DIAGNOSTICS.html] if DIAGNOSTICS is not None else [])
        if DIAGNOSTICS is not None:
            try:
                DIAGNOSTICS.finish(outcome)
            except Exception as exc:
                print("WARNING: diagnostic export failed:", exc)
            finally:
                DIAGNOSTICS = None
        try:
            finish_recording(rec,outcome,ended)
        finally:
            sys.stdout=rec.console
            RECORDER=None
        print(f'Log saved to {os.path.relpath(rec.path)}')
        if outcome == 'completed' and sys.stdin.isatty():
            offer_to_archive(archive_files)


if __name__=='__main__':
    main()