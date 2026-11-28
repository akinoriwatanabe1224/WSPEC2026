"""前後バンパーのマイクロスイッチとVESC Kill出力を確認する。

スイッチは3.3 VをCOM、NOをGPIOへ接続し、内部プルダウンを使用する。
前後どちらかが押されている間だけGPIO21をHIGHにし、両方を離すと
LOWへ戻す。VESC ToolはKill Switch ModeをADC2 Highに設定する。
"""

from __future__ import annotations

import time

from gpiozero import Button, DigitalOutputDevice


FRONT_GPIO = 23
BACK_GPIO = 24
VESC_KILL_GPIO = 21
BOUNCE_TIME_SECONDS = 0.05


def print_state(name: str, gpio: int, pressed: bool) -> None:
    """バンパー名とGPIO論理レベルを表示する。"""

    timestamp = time.strftime("%H:%M:%S")
    state = "PRESSED (HIGH)" if pressed else "released (LOW)"
    print(f"[{timestamp}] {name:<5} GPIO{gpio}: {state}", flush=True)


def update_kill(
    front: Button,
    back: Button,
    kill_output: DigitalOutputDevice,
) -> None:
    """押されているバンパーがあればVESC KillをHIGHにする。"""

    if front.is_pressed or back.is_pressed:
        kill_output.on()
        state = "HIGH (KILL)"
    else:
        kill_output.off()
        state = "LOW (READY)"
    print(f"VESC Kill GPIO{VESC_KILL_GPIO}: {state}", flush=True)


def main() -> int:
    """Ctrl+Cが押されるまで前後バンパーを監視する。"""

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
    # 初期化中はVESCを動かさないため、KillをHIGHから開始する。
    kill_output = DigitalOutputDevice(
        VESC_KILL_GPIO,
        active_high=True,
        initial_value=True,
    )

    def report(name: str, gpio: int, pressed: bool) -> None:
        print_state(name, gpio, pressed)
        update_kill(front, back, kill_output)

    front.when_pressed = lambda: report("FRONT", FRONT_GPIO, True)
    front.when_released = lambda: report("FRONT", FRONT_GPIO, False)
    back.when_pressed = lambda: report("BACK", BACK_GPIO, True)
    back.when_released = lambda: report("BACK", BACK_GPIO, False)

    print("Bumper microswitch test")
    print("Front: BCM GPIO23 / Back: BCM GPIO24")
    print("VESC Kill: BCM GPIO21 / physical pin 40")
    print("Active HIGH with internal pull-down")
    print("Press Ctrl+C to stop")
    print("-" * 52)
    print_state("FRONT", FRONT_GPIO, front.is_pressed)
    print_state("BACK", BACK_GPIO, back.is_pressed)
    update_kill(front, back, kill_output)

    try:
        while True:
            time.sleep(1.0)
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
