"""Test the TowerPro MG92B brake-servo positions.

The control signal GPIO and servo positions are read from config.py. Power
the servo from a suitable 5.0 V to 6.6 V supply and connect the servo supply
GND to the Raspberry Pi GND.

The MG92B datasheet specifies approximately 150 degrees for a 700 to 2300 us
pulse range. The confirmed mechanism positions are 110 degrees with the brake
released and 0 degrees with the brake applied.
"""

from __future__ import annotations

import sys
import time
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[2]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from config import (  # noqa: E402
    BRAKE_APPLIED_ANGLE_DEGREES as BRAKE_APPLIED_POSITION_DEGREES,
    BRAKE_RELEASED_ANGLE_DEGREES as BRAKE_RELEASED_POSITION_DEGREES,
    SERVO_GPIO,
    SERVO_MAX_ANGLE_DEGREES as MAX_ANGLE_DEGREES,
    SERVO_MAX_PULSE_WIDTH_SECONDS as MAX_PULSE_WIDTH_SECONDS,
    SERVO_MIN_ANGLE_DEGREES as MIN_ANGLE_DEGREES,
    SERVO_MIN_PULSE_WIDTH_SECONDS as MIN_PULSE_WIDTH_SECONDS,
)

from gpiozero import AngularServo


# ---------------------------------------------------------------------------
# User-adjustable settings
# Edit the values in this section when testing the mechanism.
# ---------------------------------------------------------------------------

# GPIO、角度範囲、パルス幅、ブレーキ位置はルートのconfig.py。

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
        "BRAKE_RELEASED_POSITION_DEGREES": BRAKE_RELEASED_POSITION_DEGREES,
        "BRAKE_APPLIED_POSITION_DEGREES": BRAKE_APPLIED_POSITION_DEGREES,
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
    """Run the released -> applied -> released brake test sequence."""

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
        print(f"Signal: BCM GPIO{SERVO_GPIO}")
        print(
            f"Configured range: {MIN_ANGLE_DEGREES:.1f} to "
            f"{MAX_ANGLE_DEGREES:.1f} degrees"
        )
        print(f"Starting in {START_DELAY_SECONDS:.1f} seconds")
        print("Press Ctrl+C to stop")
        print("-" * 56)
        time.sleep(START_DELAY_SECONDS)

        move_to(servo, "POWER ON / BRAKE RELEASED", BRAKE_RELEASED_POSITION_DEGREES)
        move_to(servo, "BRAKE APPLIED", BRAKE_APPLIED_POSITION_DEGREES)
        move_to(servo, "BRAKE RELEASED", BRAKE_RELEASED_POSITION_DEGREES)

        print("Sequence finished")
        return 0
    except KeyboardInterrupt:
        print("\nServo test stopped")
        return 130
    finally:
        servo.close()


if __name__ == "__main__":
    raise SystemExit(main())
