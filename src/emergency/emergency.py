"""config.pyで指定したEM入力とVESC Kill出力を確認する。

R25位置へ追加したNch MOSFETをGPIO20で駆動する。GPIO20 HIGHで
PC817を有効化し、NCのEM接点が閉じている場合だけGPIO12がHIGHになる。
EM押下・断線時はGPIO12とVESC ADC2がLOWのままになる。GPIO20 LOW中は
GPIO12もLOWになるため、この単体試験ではGPIO20をHIGHに保ってEMを読む。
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
    EMERGENCY_READY_SETTLE_SECONDS,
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
    kill_state = (
        "HIGH (READY REQUEST) / VESC LOW (KILL)"
        if emergency_active
        else "HIGH (READY)"
    )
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

    def report_input(active: bool) -> None:
        print_state(active)

    print("Emergency-stop input test")
    print(f"Input: BCM GPIO{EMERGENCY_GPIO}")
    print(f"VESC Kill: BCM GPIO{VESC_KILL_GPIO}")
    print("Normal: HIGH / Emergency or wire break: LOW")
    print("GPIO20 HIGH requests Ready; PC817 keeps VESC Kill LOW while EM is active")
    print("Press Ctrl+C to stop")
    print("-" * 62)
    # ブレーキとVESCを安全にした状態で使う単体試験。GPIO20 HIGH中だけ
    # GPIO12が実際のEM状態を表す。EM押下中はハード側がReadyを遮断する。
    kill_output.off()
    time.sleep(EMERGENCY_READY_SETTLE_SECONDS)
    report_input(emergency.is_active)
    emergency.when_activated = lambda: report_input(True)
    emergency.when_deactivated = lambda: report_input(False)

    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        print("\nEmergency-stop test finished")
        return 0
    finally:
        # テスト終了後にモーターが許可されたままにならないようにする。
        emergency.when_activated = None
        emergency.when_deactivated = None
        kill_output.on()
        emergency.close()
        kill_output.close()


if __name__ == "__main__":
    raise SystemExit(main())
