"""前後バンパーのマイクロスイッチとVESC Kill出力を確認する。

スイッチは3.3 VをCOM、NOをGPIOへ接続し、内部プルダウンを使用する。
前後どちらかが設定時間連続で押された場合にVESC KillをLOWにし、確認済みの
スイッチを離すとHIGHへ戻す。GPIOと確認時間はconfig.pyから読み込む。
"""

from __future__ import annotations

import sys
import time
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[2]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from config import (  # noqa: E402
    BACK_BUMPER_GPIO as BACK_GPIO,
    BUMPER_BOUNCE_SECONDS as BOUNCE_TIME_SECONDS,
    BUMPER_CONFIRM_SECONDS,
    BUMPER_PULL_UP,
    FRONT_BUMPER_GPIO as FRONT_GPIO,
    VESC_KILL_ACTIVE_HIGH,
    VESC_KILL_GPIO,
)

from gpiozero import Button, DigitalOutputDevice


POLL_INTERVAL_SECONDS = 0.02


def print_state(name: str, gpio: int, pressed: bool) -> None:
    """バンパー名とGPIO論理レベルを表示する。"""

    timestamp = time.strftime("%H:%M:%S")
    state = "PRESSED (HIGH)" if pressed else "released (LOW)"
    print(f"[{timestamp}] {name:<5} GPIO{gpio}: {state}", flush=True)


def update_hold_state(
    pressed: bool,
    started_at: float | None,
    now: float,
) -> tuple[float | None, bool]:
    """HIGHの開始時刻と、0.5秒連続確認できたかを返す。"""

    if not pressed:
        return None, False
    if started_at is None:
        started_at = now
    confirmed = now - started_at >= BUMPER_CONFIRM_SECONDS
    return started_at, confirmed


def main() -> int:
    """Ctrl+Cが押されるまで前後バンパーを監視する。"""

    front = Button(
        FRONT_GPIO,
        pull_up=BUMPER_PULL_UP,
        bounce_time=BOUNCE_TIME_SECONDS,
    )
    back = Button(
        BACK_GPIO,
        pull_up=BUMPER_PULL_UP,
        bounce_time=BOUNCE_TIME_SECONDS,
    )
    # initial_value=Trueは論理Kill作動。active_high=Falseなので物理出力はLOW。
    kill_output = DigitalOutputDevice(
        VESC_KILL_GPIO,
        active_high=VESC_KILL_ACTIVE_HIGH,
        initial_value=True,
    )

    print("Bumper microswitch test")
    print(f"Front: BCM GPIO{FRONT_GPIO} / Back: BCM GPIO{BACK_GPIO}")
    print(f"VESC Kill: BCM GPIO{VESC_KILL_GPIO}")
    print("Active HIGH with internal pull-down")
    print(f"Kill condition: HIGH continuously for {BUMPER_CONFIRM_SECONDS:.1f} s")
    print("Press Ctrl+C to stop")
    print("-" * 52)
    previous_front = front.is_pressed
    previous_back = back.is_pressed
    print_state("FRONT", FRONT_GPIO, previous_front)
    print_state("BACK", BACK_GPIO, previous_back)

    front_started_at: float | None = None
    back_started_at: float | None = None
    front_confirmed = False
    back_confirmed = False
    kill_active = True

    try:
        while True:
            now = time.monotonic()
            front_pressed = front.is_pressed
            back_pressed = back.is_pressed

            if front_pressed != previous_front:
                print_state("FRONT", FRONT_GPIO, front_pressed)
                previous_front = front_pressed
            if back_pressed != previous_back:
                print_state("BACK", BACK_GPIO, back_pressed)
                previous_back = back_pressed

            front_started_at, new_front_confirmed = update_hold_state(
                front_pressed,
                front_started_at,
                now,
            )
            back_started_at, new_back_confirmed = update_hold_state(
                back_pressed,
                back_started_at,
                now,
            )

            if new_front_confirmed and not front_confirmed:
                print("FRONT confirmed after 0.5 s", flush=True)
            if new_back_confirmed and not back_confirmed:
                print("BACK confirmed after 0.5 s", flush=True)
            front_confirmed = new_front_confirmed
            back_confirmed = new_back_confirmed

            should_kill = front_confirmed or back_confirmed
            if should_kill != kill_active:
                kill_active = should_kill
                if kill_active:
                    kill_output.on()
                    state = "LOW (KILL)"
                else:
                    kill_output.off()
                    state = "HIGH (READY)"
                print(f"VESC Kill GPIO{VESC_KILL_GPIO}: {state}", flush=True)

            time.sleep(POLL_INTERVAL_SECONDS)
    except KeyboardInterrupt:
        print("\nBumper test finished")
        return 0
    finally:
        # テスト終了後にモーターが許可されたままにならないようにする。
        kill_output.on()
        front.close()
        back.close()
        kill_output.close()


if __name__ == "__main__":
    raise SystemExit(main())
