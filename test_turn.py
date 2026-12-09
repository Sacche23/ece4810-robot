#!/usr/bin/env python3
"""
Compare the existing (from v4) four-segment semicircle with a continuous
differential-drive semicircle.

Usage:
    python3 turn_compare.py chord right
    python3 turn_compare.py arc right

Replace "right" with "left" to test the opposite side.

The robot must be manually placed at the starting point:
    - LOOP_R cm to the chosen side of the post center
    - Facing the original direction (heading = 0)
"""

import math
import sys
import time

import slalom as nav
from smbus2 import SMBus


# =========================================================
# EXPERIMENTAL PARAMETERS
# =========================================================

# IMPORTANT: Measure this before running the arc test.
WHEEL_TRACK = 12.0       # cm

ARC_SPEED = 120          # start conservatively
ARC_COAST_DEG = 1.5       # initial estimate; tune from results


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
    print(f"Wheel track: {WHEEL_TRACK:.1f} cm")
    print(f"Left motor command: {left_speed:.1f}")
    print(f"Right motor command: {right_speed:.1f}")
    print(f"Target heading change: {angle:+.1f} degrees")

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
    print(f"Final estimated position: ({pose.x:.1f}, {pose.y:.1f})")
    print(f"Final estimated heading: {pose.h:.1f} degrees")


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

    print(f"\nFinal estimated position: ({pose.x:.1f}, {pose.y:.1f})")
    print(f"Final estimated heading: {pose.h:.1f} degrees")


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

    # The robot starts at (0, side * radius), facing heading 0.
    pose = nav.Pose()
    pose.y = side * nav.LOOP_R

    recorder = nav.start_recording("turn_compare")
    nav.RECORDER = recorder
    sys.stdout = recorder

    outcome = "completed"

    try:
        print(f"METHOD: {method}")
        print(f"STARTING SIDE: {side_text}")
        print(f"STARTING POSITION: (0, {pose.y:.1f})")
        print("STARTING HEADING: 0 degrees")
        print(f"WHEEL TRACK: {WHEEL_TRACK:.1f} cm")
        print(f"LOOP RADIUS: {nav.LOOP_R:.1f} cm")

        with SMBus(1) as bus:
            nav.stop(bus)

            input(
                "\nPlace the robot at the marked starting position, "
                "facing forward. Press Enter to begin (Ctrl+C to stop)..."
            )

            start_time = time.monotonic()

            if method == "chord":
                existing_chord_method(bus, pose, side)
            else:
                continuous_arc(bus, pose, side)

            elapsed = time.monotonic() - start_time

            print("\n--- RESULTS ---")
            print(f"Method: {method}")
            print(f"Elapsed time: {elapsed:.2f} seconds")
            print(f"Final x: {pose.x:.2f} cm")
            print(f"Final y: {pose.y:.2f} cm")
            print(f"Final heading: {pose.h:.2f} degrees")

    except KeyboardInterrupt:
        outcome = "stopped by user"
        print("\nMANUAL STOP")

    except (RuntimeError, OSError, ValueError) as error:
        outcome = f"error: {error}"
        print("\nERROR:", error)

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
