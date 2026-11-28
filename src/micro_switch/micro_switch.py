"""Test the front and back bumper microswitches.

BCM GPIO assignments:

* Front bumper: GPIO23
* Back bumper: GPIO24

The inputs are active-high. Wire 3.3 V to COM and NO to the GPIO input.
This program enables the Raspberry Pi's internal pull-down resistor, so an
open switch reads LOW and a pressed switch reads HIGH.
"""

from __future__ import annotations

import time

from gpiozero import Button


FRONT_GPIO = 23
BACK_GPIO = 24
BOUNCE_TIME_SECONDS = 0.05


def print_state(name: str, gpio: int, pressed: bool) -> None:
    """Print one bumper state with its GPIO logic level."""

    timestamp = time.strftime("%H:%M:%S")
    state = "PRESSED (HIGH)" if pressed else "released (LOW)"
    print(f"[{timestamp}] {name:<5} GPIO{gpio}: {state}", flush=True)


def main() -> int:
    """Monitor both bumper switches until Ctrl+C is pressed."""

    front = Button(
        FRONT_GPIO,
        pull_up=False,
        bounce_time=BOUNCE_TIME_SECONDS,
    )
    back = Button(
        BACK_GPIO,
        pull_up=False,
        bounce_time=BOUNCE_TIME_SECONDS,
    )

    front.when_pressed = lambda: print_state("FRONT", FRONT_GPIO, True)
    front.when_released = lambda: print_state("FRONT", FRONT_GPIO, False)
    back.when_pressed = lambda: print_state("BACK", BACK_GPIO, True)
    back.when_released = lambda: print_state("BACK", BACK_GPIO, False)

    print("Bumper microswitch test")
    print("Front: BCM GPIO23 / Back: BCM GPIO24")
    print("Active HIGH with internal pull-down")
    print("Press Ctrl+C to stop")
    print("-" * 52)
    print_state("FRONT", FRONT_GPIO, front.is_pressed)
    print_state("BACK", BACK_GPIO, back.is_pressed)

    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        print("\nBumper test finished")
        return 0
    finally:
        front.close()
        back.close()


if __name__ == "__main__":
    raise SystemExit(main())
