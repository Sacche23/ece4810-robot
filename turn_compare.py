#!/usr/bin/env python3
"""
Compare the existing four-chord semicircle (from slalom.py) with a continuous
differential-drive semicircle.

Usage:
    python3 turn_compare.py chord right
    python3 turn_compare.py arc right
    python3 turn_compare.py arc right 40      # start 40 cm from the post (robustness test)

Replace "right" with "left" to test the opposite side. The optional last number is the
centre-to-centre distance from the robot to the post at the start (default LOOP_R).

Set-up: put a post (or a marker) at the post position, and place the robot
LOOP_R cm to the chosen side of the post centre (centre to centre), level with
the post, facing straight along the line of posts (heading 0).
Mark the robot's centre at the start. After the run, mark where its centre ended.

Each run is logged to test_results/turn_compare/turn_compare_<method>_<side>_<date>_<time>.txt
"""

import math
import signal
import sys
import time

import slalom as nav
from smbus2 import SMBus


# =========================================================
# EXPERIMENTAL PARAMETERS
# =========================================================

# THREE different "tracks" appear in this project, and none of them is wrong:
#   12.0 cm  the geometric distance between the left and right wheels (a ruler measurement)
#   21.5 cm  the EFFECTIVE track when spinning in place: 4 * COUNTS_PER_90 / (pi * COUNTS_PER_CM)
#   19.5 cm  the effective track measured on a 32 cm radius arc at ARC_SPEED 150 (your result)
# The ratio effective / geometric (about 1.8 in place, 1.6 on the arc) is the skid-steer slip factor:
# the wheels scrub sideways, so the body turns less than the geometry suggests, and by an amount that
# depends on the floor, the turning radius and the speed. So treat ARC_TRACK as an EMPIRICAL number,
# calibrated at the speed and radius you will really use, and do not expect it to equal the others.
TRACK_FROM_CALIBRATION = 4.0 * (sum(nav.COUNTS_PER_90) / 4) / (math.pi * (sum(nav.COUNTS_PER_CM) / 4))
ARC_TRACK = 19.5         # cm, empirical (see above); this script suggests a corrected value after a run

ARC_SPEED = 150          # your data: heading error ~3 deg at 150 but ~9 deg at 300, so stay at 150
ARC_COAST_DEG = 1.5      # initial estimate; tune from results
# Physical heading minus believed heading at the end of the arc (you saw about +3 deg at speed 150).
# Leave 0 until it repeats. If it does, set it to 3: the arc then stops 3 deg early.
ARC_HEADING_BIAS_DEG = 0.0
ARC_R_MIN = nav.ROBOT_HALF_WIDTH + nav.POST_RADIUS + 5.0    # closer than this the body could touch the post
ARC_R_MAX = 55.0                                            # further than this the lane geometry is wrong


def update_pose(pose, previous, current):
    """Update estimated position using the encoder movement since the last sample."""
    distance = nav.distance_travelled(previous, current)
    heading = nav.heading_change(previous, current)

    midpoint = math.radians(pose.h + heading / 2.0)

    pose.x += distance * math.cos(midpoint)
    pose.y += distance * math.sin(midpoint)
    pose.h += heading


def continuous_arc(bus, pose, side, cx=0.0, cy=0.0):
    """
    Drive one continuous 180-degree arc around the post at (cx, cy).

    side = +1: start on the right side of the post (post on the robot's left)
    side = -1: start on the left side of the post

    The radius is NOT a fixed constant: it is the distance from the robot to the post at the moment
    the arc starts, so the arc stays concentric with the post wherever the robot happens to be.

    Returns the end position estimated from the encoders. `pose` is then set to the geometric
    estimate instead (the mirror image of the start point through the post), because on skid-steer
    arcs the wheels slip and the encoders overestimate the size of the arc by about 10%.
    """
    start_x, start_y = pose.x, pose.y
    radius = math.hypot(start_x - cx, start_y - cy)
    if not (ARC_R_MIN <= radius <= ARC_R_MAX):
        raise RuntimeError(f"Robot is {radius:.1f} cm from the post: outside the safe arc range "
                           f"{ARC_R_MIN:.1f}-{ARC_R_MAX:.1f} cm")

    # Starting on the right requires a left turn, and vice versa.
    angle = -side * 180.0
    direction = 1 if angle > 0 else -1

    ratio = ARC_TRACK / (2.0 * radius)

    # Positive heading change means a right turn.
    left_speed = ARC_SPEED * (1 + direction * ratio)
    right_speed = ARC_SPEED * (1 - direction * ratio)

    print("\nCONTINUOUS ARC")
    print(f"Radius (distance to post at the start): {radius:.1f} cm")
    print(f"ARC_TRACK used: {ARC_TRACK:.1f} cm (in-place calibration gives {TRACK_FROM_CALIBRATION:.1f} cm)")
    print(f"ARC_SPEED: {ARC_SPEED}   ARC_COAST_DEG: {ARC_COAST_DEG}   ARC_HEADING_BIAS_DEG: {ARC_HEADING_BIAS_DEG}")
    print(f"Left motor command: {left_speed:.1f}")
    print(f"Right motor command: {right_speed:.1f}")
    print(f"Target heading change: {angle:+.1f} degrees")
    if min(left_speed, right_speed) < 0.8 * nav.SLOW_SPEED:
        print(f"WARNING: the slower wheel ({min(left_speed, right_speed):.0f}) is below SLOW_SPEED "
              f"({nav.SLOW_SPEED}); if the robot stutters or stalls, raise ARC_SPEED.")

    start = nav.read_encoders(bus)
    previous = start
    watchdog = nav.Watchdog()

    target = abs(angle) - ARC_HEADING_BIAS_DEG
    lead = min(ARC_COAST_DEG, target / 2.0)

    try:
        while True:
            current = nav.read_encoders(bus)

            # Update the estimated position incrementally.
            update_pose(pose, previous, current)
            previous = current

            turned = direction * nav.heading_change(start, current)
            remaining = target - turned

            if remaining <= lead:
                break

            watchdog.check(turned)

            # Both sides move forward at different speeds.
            nav.drive(
                bus,
                round(left_speed),
                round(right_speed)
            )

            time.sleep(nav.SAMPLE)

    finally:
        nav.stop(bus)

    time.sleep(nav.SETTLE)

    # Include any movement that occurred while the robot was settling.
    final = nav.read_encoders(bus)
    update_pose(pose, previous, final)

    actual_turn = nav.heading_change(start, final)
    print(f"Actual (believed) heading change: {actual_turn:+.1f} degrees")

    encoder_end = (pose.x, pose.y)
    # Anchor the position to the post: a concentric half-circle ends opposite where it started.
    pose.x, pose.y = 2 * cx - start_x, 2 * cy - start_y
    pose.h += direction * ARC_HEADING_BIAS_DEG
    print(f"Encoder estimate of the end: ({encoder_end[0]:.1f}, {encoder_end[1]:.1f}) cm")
    print(f"Anchored to the post (used from now on): ({pose.x:.1f}, {pose.y:.1f}) cm")
    return encoder_end


def existing_chord_method(bus, pose, side):
    """Run the same four-waypoint semicircle used in slalom.py."""
    radius = nav.LOOP_R

    print("\nEXISTING FOUR-SEGMENT METHOD")
    print(f"Radius: {radius:.1f} cm")
    print(f"Number of segments: {nav.LOOP_SEGMENTS}")

    for j in range(1, nav.LOOP_SEGMENTS + 1):
        phi = math.radians(180.0 * j / nav.LOOP_SEGMENTS)

        x = radius * math.sin(phi)
        y = side * radius * math.cos(phi)

        print(f"\nWaypoint {j}: ({x:.1f}, {y:.1f})")
        nav.go_to(bus, pose, x, y)

    # The chords end pointing about 22 degrees short of "home". The real course turns to face
    # home next, so do it here too: both methods are then compared in the same end state.
    print("\nTurning to face home (as the real course does next)")
    nav.turn_to(bus, pose, 180.0)


def report_end(pose, ideal, encoder_end=None):
    """Print where we believe the robot ended, next to where it should have ended."""
    if encoder_end is not None:
        err = math.hypot(encoder_end[0] - ideal[0], encoder_end[1] - ideal[1])
        print(f"Encoder-only estimate:    ({encoder_end[0]:.1f}, {encoder_end[1]:.1f}) cm  "
              f"(off from ideal by {err:.1f} cm)")
    err = math.hypot(pose.x - ideal[0], pose.y - ideal[1])
    print(f"Pose the course would use: ({pose.x:.1f}, {pose.y:.1f}) cm  (off from ideal by {err:.1f} cm)")
    print(f"Ideal end position:        ({ideal[0]:.1f}, {ideal[1]:.1f}) cm (the other side of the post)")
    print(f"Final estimated heading: {pose.h:.1f} degrees (ideal +/-180)")


def main():
    if len(sys.argv) < 3:
        print("Usage: python3 turn_compare.py chord|arc right|left")
        return

    method = sys.argv[1].lower()
    side_text = sys.argv[2].lower()

    if method not in ("chord", "arc"):
        print("Method must be 'chord' or 'arc'.")
        return

    if side_text not in ("right", "left"):
        print("Side must be 'right' or 'left'.")
        return

    side = 1 if side_text == "right" else -1

    start_dist = nav.LOOP_R
    if len(sys.argv) > 3:
        try:
            start_dist = float(sys.argv[3])
        except ValueError:
            print("The optional third argument must be a distance in cm.")
            return

    # If the SSH session drops or the process is killed, still run the `finally` below
    # (otherwise the motors keep their last command and the robot keeps circling).
    signal.signal(signal.SIGHUP, lambda s, f: sys.exit(0))
    signal.signal(signal.SIGTERM, lambda s, f: sys.exit(0))

    # The robot starts at (0, side * radius), facing heading 0; the post is at the origin.
    pose = nav.Pose()
    pose.y = side * start_dist

    name = nav.recording_name("turn_compare", sys.argv[:1] + sys.argv[1:4])
    recorder = nav.start_recording("turn_compare", name)
    nav.RECORDER = recorder
    sys.stdout = recorder

    outcome = "completed"

    try:
        print(f"METHOD: {method}")
        print(f"STARTING SIDE: {side_text}")
        print(f"STARTING POSITION: (0, {pose.y:.1f})")
        print("STARTING HEADING: 0 degrees")
        print(f"START DISTANCE FROM POST: {start_dist:.1f} cm   (LOOP_R is {nav.LOOP_R:.1f} cm)")
        print(f"ARC_TRACK: {ARC_TRACK:.1f} cm   ARC_SPEED: {ARC_SPEED}   ARC_COAST_DEG: {ARC_COAST_DEG}")

        with SMBus(1) as bus:
            nav.stop(bus)

            nav.ask(
                "\nPlace the robot at the marked starting position, "
                "facing forward, with the post beside it. Press Enter to begin (Ctrl+C to stop)..."
            )
            nav.start_timer()
            start_time = time.monotonic()

            encoder_end = None
            if method == "chord":
                existing_chord_method(bus, pose, side)
                ideal = (0.0, -side * nav.LOOP_R)
            else:
                encoder_end = continuous_arc(bus, pose, side)
                ideal = (0.0, -side * start_dist)

            elapsed = time.monotonic() - start_time

            print("\n--- RESULTS ---")
            print(f"Method: {method}")
            print(f"Elapsed time: {elapsed:.2f} seconds")
            report_end(pose, ideal, encoder_end)

            # Record what you actually measured, so it lives in the log next to the data.
            if method == "arc":
                text = nav.ask("Measured distance between your START mark and END mark, in cm "
                               "(Enter to skip): ").strip()
                if text:
                    try:
                        real_radius = float(text) / 2.0
                        suggested = ARC_TRACK * real_radius / start_dist
                        print(f"Real arc radius is about {real_radius:.1f} cm (wanted {start_dist:.1f}). "
                              f"Suggested ARC_TRACK = {suggested:.1f} cm.")
                    except ValueError:
                        print("(could not read that number)")
            nav.ask("Notes / what you measured: distance of the robot centre from the ideal end point, "
                    "heading error, closest approach to the post (Enter to skip): ")

    except KeyboardInterrupt:
        outcome = "stopped by user"
        print("\nMANUAL STOP")

    except (RuntimeError, OSError, ValueError) as error:
        outcome = f"error: {error}"
        print("\nERROR:", error)

    except SystemExit:
        outcome = "terminated by a signal (SSH hang-up or kill)"
        raise

    finally:
        try:
            with SMBus(1) as bus:
                nav.stop(bus)
        except OSError:
            pass

        print("Motors stopped")
        nav.finish_recording(recorder, outcome)
        sys.stdout = recorder.console
        nav.RECORDER = None
        print(f"Log saved to {recorder.path}")


if __name__ == "__main__":
    main()