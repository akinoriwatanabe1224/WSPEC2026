"""config.pyで指定したEM入力とVESC Kill出力を確認する。

Expected wiring::

    Raspberry Pi 5 V --- NC emergency contact --- 10 kOhm ---+--- GPIO12
                                                             |
                                                           18 kOhm
                                                             |
                                                            GND

EM解除時はGPIO12が約3.2 VのHIGHになる。EMを押す、または5 V側の
配線が切れると18 kOhmでLOWになり、非常停止として扱う。非常停止中
だけGPIO20をLOWにし、EMを解除するとHIGHへ戻す。
"""

from __future__ import annotations

import sys
import time
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[2]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from config import (  # noqa: E402
    EMERGENCY_ACTIVE_STATE,
    EMERGENCY_BOUNCE_SECONDS as BOUNCE_TIME_SECONDS,
    EMERGENCY_GPIO,
    VESC_KILL_ACTIVE_HIGH,
    VESC_KILL_GPIO,
)

from gpiozero import DigitalInputDevice, DigitalOutputDevice


def print_state(emergency_active: bool) -> None:
    """EM入力とVESC Kill出力の状態を表示する。"""

    timestamp = time.strftime("%H:%M:%S")
    if emergency_active:
        state = "EMERGENCY ACTIVE (LOW)"
    else:
        state = "ready (HIGH)"
    kill_state = "LOW (KILL)" if emergency_active else "HIGH (READY)"
    print(
        f"[{timestamp}] EM GPIO{EMERGENCY_GPIO}: {state} | "
        f"Kill GPIO{VESC_KILL_GPIO}: {kill_state}",
        flush=True,
    )


def main() -> int:
    """Ctrl+Cが押されるまでEM入力を監視する。"""

    emergency = DigitalInputDevice(
        EMERGENCY_GPIO,
        pull_up=None,
        active_state=EMERGENCY_ACTIVE_STATE,
        bounce_time=BOUNCE_TIME_SECONDS,
    )
    # initial_value=Trueは論理Kill作動。active_high=Falseなので物理出力はLOW。
    kill_output = DigitalOutputDevice(
        VESC_KILL_GPIO,
        active_high=VESC_KILL_ACTIVE_HIGH,
        initial_value=True,
    )

    def update_output(active: bool) -> None:
        if active:
            kill_output.on()
        else:
            kill_output.off()
        print_state(active)

    emergency.when_activated = lambda: update_output(True)
    emergency.when_deactivated = lambda: update_output(False)

    print("Emergency-stop input test")
    print(f"Input: BCM GPIO{EMERGENCY_GPIO}")
    print(f"VESC Kill: BCM GPIO{VESC_KILL_GPIO}")
    print("Normal: HIGH / Emergency or wire break: LOW")
    print("External divider: 10 kOhm / 18 kOhm; internal pull disabled")
    print("Press Ctrl+C to stop")
    print("-" * 62)
    update_output(emergency.is_active)

    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        print("\nEmergency-stop test finished")
        return 0
    finally:
        # テスト終了後にモーターが許可されたままにならないようにする。
        kill_output.on()
        emergency.close()
        kill_output.close()


if __name__ == "__main__":
    raise SystemExit(main())
