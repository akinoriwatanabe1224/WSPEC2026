"""Move a TowerPro MG92B servo through three absolute positions.

The control signal is connected to BCM GPIO13 (physical pin 33). Power the
servo from a suitable 5.0 V to 6.6 V supply and connect the servo supply GND
to the Raspberry Pi GND.

The MG92B datasheet specifies approximately 150 degrees for a 700 to 2300 us
pulse range. This program starts with that conservative range. Adjust the
values in the configuration section below to determine the two positions for
the final program.
"""

from __future__ import annotations

import time

from gpiozero import AngularServo


# ---------------------------------------------------------------------------
# User-adjustable settings
# Edit the values in this section when testing the mechanism.
# ---------------------------------------------------------------------------

# BCM GPIO number connected to the MG92B control signal.
SERVO_GPIO = 13

# Commanded angle range. The safe starting range is 0 to 150 degrees.
MIN_ANGLE_DEGREES = 0.0
MAX_ANGLE_DEGREES = 150.0

# PWM pulse widths corresponding to MIN_ANGLE_DEGREES and MAX_ANGLE_DEGREES.
# MG92B datasheet: 700 to 2300 us is approximately 150 degrees.
MIN_PULSE_WIDTH_SECONDS = 0.0007
MAX_PULSE_WIDTH_SECONDS = 0.0023

# First position immediately after the test starts. Start near the center so
# that the servo does not unexpectedly move to a mechanical end stop.
INITIAL_POSITION_DEGREES = 75.0

# Candidate absolute position 1 for the final mechanism.
ABSOLUTE_POSITION_1_DEGREES = 60.0

# Candidate absolute position 2 for the final mechanism.
ABSOLUTE_POSITION_2_DEGREES = 90.0

# Waiting time after each movement. Increase this when observing the mechanism.
WAIT_SECONDS = 2.0

# Delay before the first movement, allowing time to check the mechanism.
START_DELAY_SECONDS = 2.0

# ---------------------------------------------------------------------------
# End of user-adjustable settings
# ---------------------------------------------------------------------------


def validate_configuration() -> None:
    """Reject settings outside the configured servo range."""

    if MIN_ANGLE_DEGREES >= MAX_ANGLE_DEGREES:
        raise ValueError("MIN_ANGLE_DEGREES must be less than MAX_ANGLE_DEGREES")
    if MIN_PULSE_WIDTH_SECONDS >= MAX_PULSE_WIDTH_SECONDS:
        raise ValueError(
            "MIN_PULSE_WIDTH_SECONDS must be less than "
            "MAX_PULSE_WIDTH_SECONDS"
        )
    if WAIT_SECONDS < 0 or START_DELAY_SECONDS < 0:
        raise ValueError("wait times must not be negative")

    positions = {
        "INITIAL_POSITION_DEGREES": INITIAL_POSITION_DEGREES,
        "ABSOLUTE_POSITION_1_DEGREES": ABSOLUTE_POSITION_1_DEGREES,
        "ABSOLUTE_POSITION_2_DEGREES": ABSOLUTE_POSITION_2_DEGREES,
    }
    for name, angle in positions.items():
        if not MIN_ANGLE_DEGREES <= angle <= MAX_ANGLE_DEGREES:
            raise ValueError(
                f"{name}={angle} is outside the configured range "
                f"{MIN_ANGLE_DEGREES} to {MAX_ANGLE_DEGREES} degrees"
            )


def move_to(servo: AngularServo, label: str, angle: float) -> None:
    """Move the servo to one absolute angle and wait for it to settle."""

    print(f"Moving to {label}: {angle:.1f} degrees", flush=True)
    servo.angle = angle
    time.sleep(WAIT_SECONDS)


def main() -> int:
    """Run the initial -> position 1 -> position 2 test sequence."""

    validate_configuration()

    servo = AngularServo(
        SERVO_GPIO,
        min_angle=MIN_ANGLE_DEGREES,
        max_angle=MAX_ANGLE_DEGREES,
        min_pulse_width=MIN_PULSE_WIDTH_SECONDS,
        max_pulse_width=MAX_PULSE_WIDTH_SECONDS,
        initial_angle=None,
    )

    try:
        print("MG92B absolute-position test")
        print(f"Signal: BCM GPIO{SERVO_GPIO} (physical pin 33)")
        print(
            f"Configured range: {MIN_ANGLE_DEGREES:.1f} to "
            f"{MAX_ANGLE_DEGREES:.1f} degrees"
        )
        print(f"Starting in {START_DELAY_SECONDS:.1f} seconds")
        print("Press Ctrl+C to stop")
        print("-" * 56)
        time.sleep(START_DELAY_SECONDS)

        move_to(servo, "INITIAL", INITIAL_POSITION_DEGREES)
        move_to(servo, "ABSOLUTE POSITION 1", ABSOLUTE_POSITION_1_DEGREES)
        move_to(servo, "ABSOLUTE POSITION 2", ABSOLUTE_POSITION_2_DEGREES)

        print("Sequence finished")
        return 0
    except KeyboardInterrupt:
        print("\nServo test stopped")
        return 130
    finally:
        servo.close()


if __name__ == "__main__":
    raise SystemExit(main())
