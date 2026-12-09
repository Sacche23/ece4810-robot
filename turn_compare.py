#!/usr/bin/env python3
"""
Compare the existing four-chord semicircle (from slalom.py) with a continuous
differential-drive semicircle.

Usage:
    python3 turn_compare.py chord right
    python3 turn_compare.py arc right

Replace "right" with "left" to test the opposite side.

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

# The wheel "track" that matters for a skid-steer robot is NOT the distance between the wheels:
# the wheels scrub sideways, so the body turns less than the geometry suggests. Your calibration
# already contains the right number: in-place rotation needs COUNTS_PER_90 counts for 90 degrees,
# and distance needs COUNTS_PER_CM counts per cm, so
#     effective track = 4 * COUNTS_PER_90 / (pi * COUNTS_PER_CM)      (about 21.5 cm for your robot)
# A 12 cm guess made the simulated arc about twice as wide as intended.
TRACK_FROM_CALIBRATION = 4.0 * (sum(nav.COUNTS_PER_90) / 4) / (math.pi * (sum(nav.COUNTS_PER_CM) / 4))
WHEEL_TRACK = TRACK_FROM_CALIBRATION     # cm; after a real arc run this script suggests a corrected value

ARC_SPEED = 150          # the slower wheel runs at ARC_SPEED * (1 - ratio): keep it near SLOW_SPEED or above
ARC_COAST_DEG = 1.5      # initial estimate; tune from results


def update_pose(pose, previous, current):
    """Update estimated position using the encoder movement since the last sample."""
    distance = nav.distance_travelled(previous, current)
    heading = nav.heading_change(previous, current)

    midpoint = math.radians(pose.h + heading / 2.0)

    pose.x += distance * math.cos(midpoint)
    pose.y += distance * math.sin(midpoint)
    pose.h += heading


def continuous_arc(bus, pose, side):
    """
    Drive one continuous 180-degree arc.

    side = +1: start on the right side of the post
    side = -1: start on the left side of the post

    The robot moves forward throughout the turn.
    """
    radius = nav.LOOP_R

    # Starting on the right requires a left turn, and vice versa.
    angle = -side * 180.0
    direction = 1 if angle > 0 else -1

    ratio = WHEEL_TRACK / (2.0 * radius)

    # Positive heading change means a right turn.
    left_speed = ARC_SPEED * (1 + direction * ratio)
    right_speed = ARC_SPEED * (1 - direction * ratio)

    print("\nCONTINUOUS ARC")
    print(f"Radius: {radius:.1f} cm")
    print(f"Wheel track used: {WHEEL_TRACK:.1f} cm (from calibration: {TRACK_FROM_CALIBRATION:.1f} cm)")
    print(f"ARC_SPEED: {ARC_SPEED}   ARC_COAST_DEG: {ARC_COAST_DEG}")
    print(f"Left motor command: {left_speed:.1f}")
    print(f"Right motor command: {right_speed:.1f}")
    print(f"Target heading change: {angle:+.1f} degrees")
    if min(left_speed, right_speed) < 0.8 * nav.SLOW_SPEED:
        print(f"WARNING: the slower wheel ({min(left_speed, right_speed):.0f}) is below SLOW_SPEED "
              f"({nav.SLOW_SPEED}); if the robot stutters or stalls, raise ARC_SPEED.")

    start = nav.read_encoders(bus)
    previous = start
    watchdog = nav.Watchdog()

    target = abs(angle)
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

    print(f"Actual heading change: {actual_turn:+.1f} degrees")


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


def report_end(pose, side):
    """Print where we believe the robot ended, next to where it should have ended."""
    ideal_x, ideal_y = 0.0, -side * nav.LOOP_R
    error = math.hypot(pose.x - ideal_x, pose.y - ideal_y)
    print(f"Final estimated position: ({pose.x:.1f}, {pose.y:.1f}) cm")
    print(f"Ideal end position:       ({ideal_x:.1f}, {ideal_y:.1f}) cm (the other side of the post)")
    print(f"Estimated error from ideal: {error:.1f} cm")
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

    # If the SSH session drops or the process is killed, still run the `finally` below
    # (otherwise the motors keep their last command and the robot keeps circling).
    signal.signal(signal.SIGHUP, lambda s, f: sys.exit(0))
    signal.signal(signal.SIGTERM, lambda s, f: sys.exit(0))

    # The robot starts at (0, side * radius), facing heading 0; the post is at the origin.
    pose = nav.Pose()
    pose.y = side * nav.LOOP_R

    name = nav.recording_name("turn_compare", ["turn_compare", method, side_text])
    recorder = nav.start_recording("turn_compare", name)
    nav.RECORDER = recorder
    sys.stdout = recorder

    outcome = "completed"

    try:
        print(f"METHOD: {method}")
        print(f"STARTING SIDE: {side_text}")
        print(f"STARTING POSITION: (0, {pose.y:.1f})")
        print("STARTING HEADING: 0 degrees")
        print(f"LOOP RADIUS: {nav.LOOP_R:.1f} cm")
        print(f"WHEEL TRACK: {WHEEL_TRACK:.1f} cm   ARC_SPEED: {ARC_SPEED}   ARC_COAST_DEG: {ARC_COAST_DEG}")

        with SMBus(1) as bus:
            nav.stop(bus)

            nav.ask(
                "\nPlace the robot at the marked starting position, "
                "facing forward, with the post beside it. Press Enter to begin (Ctrl+C to stop)..."
            )
            nav.start_timer()
            start_time = time.monotonic()

            if method == "chord":
                existing_chord_method(bus, pose, side)
            else:
                continuous_arc(bus, pose, side)

            elapsed = time.monotonic() - start_time

            print("\n--- RESULTS ---")
            print(f"Method: {method}")
            print(f"Elapsed time: {elapsed:.2f} seconds")
            report_end(pose, side)

            # Record what you actually measured, so it lives in the log next to the data.
            if method == "arc":
                text = nav.ask("Measured distance between your START mark and END mark, in cm "
                               "(Enter to skip): ").strip()
                if text:
                    try:
                        real_radius = float(text) / 2.0
                        suggested = WHEEL_TRACK * real_radius / nav.LOOP_R
                        print(f"Real arc radius is about {real_radius:.1f} cm (wanted {nav.LOOP_R:.1f}). "
                              f"Suggested WHEEL_TRACK = {suggested:.1f} cm.")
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
