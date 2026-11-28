"""Test the emergency-stop input on BCM GPIO12.

Expected wiring::

    Raspberry Pi 5 V --- NC emergency contact --- 10 kOhm ---+--- GPIO12
                                                             |
                                                           18 kOhm
                                                             |
                                                            GND

With the emergency switch released, GPIO12 is about 3.2 V (HIGH). Pressing
the switch, or breaking the wire on the 5 V side, lets the 18 kOhm resistor
pull GPIO12 LOW. LOW is therefore treated as the emergency state.
"""

from __future__ import annotations

import time

from gpiozero import DigitalInputDevice


EMERGENCY_GPIO = 12
BOUNCE_TIME_SECONDS = 0.05


def print_state(emergency_active: bool) -> None:
    """Print the current emergency-stop state and GPIO logic level."""

    timestamp = time.strftime("%H:%M:%S")
    if emergency_active:
        state = "EMERGENCY ACTIVE (LOW)"
    else:
        state = "ready (HIGH)"
    print(f"[{timestamp}] EM GPIO{EMERGENCY_GPIO}: {state}", flush=True)


def main() -> int:
    """Monitor the emergency-stop input until Ctrl+C is pressed."""

    emergency = DigitalInputDevice(
        EMERGENCY_GPIO,
        pull_up=None,
        active_state=False,
        bounce_time=BOUNCE_TIME_SECONDS,
    )

    emergency.when_activated = lambda: print_state(True)
    emergency.when_deactivated = lambda: print_state(False)

    print("Emergency-stop input test")
    print("Input: BCM GPIO12 (physical pin 32)")
    print("Normal: HIGH / Emergency or wire break: LOW")
    print("External divider: 10 kOhm / 18 kOhm; internal pull disabled")
    print("Press Ctrl+C to stop")
    print("-" * 62)
    print_state(emergency.is_active)

    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        print("\nEmergency-stop test finished")
        return 0
    finally:
        emergency.close()


if __name__ == "__main__":
    raise SystemExit(main())
