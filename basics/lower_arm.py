#!/usr/bin/env python3
"""Lower an MG996R arm servo on BCM GPIO 26 (Pi 4 header pin 37).

Run: python3 lower_arm.py
Opposite mounting direction: python3 lower_arm.py --direction 1

The arm must already be at the declared starting command (default 90).
There is no angle feedback: the first pulse commands that start position.
This moves the SERVO shaft by a nominal 90 degrees, not necessarily the arm
linkage by 90 degrees. Match the pulse/angle calibration to your actual servo.

Use a separate servo supply and connect its ground to the Pi ground.
Support the arm before Ctrl+C: exiting disables PWM and holding torque.
GPIO Zero API: https://gpiozero.readthedocs.io/en/stable/api_output.html#angularservo
"""

import argparse
import time


GPIO_PIN = 26
MOVE_DEGREES = 90
STEP_DELAY = 0.03  # 1 command-degree every 30 ms: about 2.7 seconds total.

# Nominal pulse-to-angle mapping; adjust these for the actual servo.
# Start with this conservative 1000..2000 us signal range. Physical angular
# travel must be measured; a command-degree is not automatically a real degree.
MIN_PULSE_US = 1000
MAX_PULSE_US = 2000


def lower_arm(servo, start_angle=90, direction=-1):
    """Move 90 command-degrees and leave the existing servo object holding."""
    end_angle = start_angle + direction * MOVE_DEGREES
    if direction not in (-1, 1) or not 0 <= start_angle <= 180 or not 0 <= end_angle <= 180:
        raise ValueError("Starting and ending commands must be within 0..180 degrees")
    servo.angle = start_angle
    time.sleep(0.5)
    for step in range(1, MOVE_DEGREES + 1):
        time.sleep(STEP_DELAY)
        servo.angle = start_angle + direction * step
    return end_angle


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--start", type=int, default=90, help="known starting command; default 90")
    parser.add_argument("--direction", type=int, choices=(-1, 1), default=-1,
                        help="-1 moves toward 0; +1 moves toward 180")
    args = parser.parse_args()
    end_angle = args.start + args.direction * MOVE_DEGREES
    if not 0 <= args.start <= 180 or not 0 <= end_angle <= 180:
        parser.error("The requested 90-degree movement must stay within 0..180")

    from gpiozero import AngularServo
    servo = AngularServo(GPIO_PIN, initial_angle=None, min_angle=0, max_angle=180,
                         min_pulse_width=MIN_PULSE_US / 1_000_000,
                         max_pulse_width=MAX_PULSE_US / 1_000_000,
                         frame_width=0.02)
    try:
        print("GPIO 26: moving from %d to %d command-degrees" % (args.start, end_angle))
        lower_arm(servo, args.start, args.direction)
        print("Holding lowered position. Support arm before Ctrl+C to disable PWM.")
        while True:
            time.sleep(0.25)
    except KeyboardInterrupt:
        print("PWM disabled. Arm may no longer hold its position.")
    finally:
        servo.close()


if __name__ == "__main__":
    main()
