"""main系プログラムで安定したpigpio PWMを使用する。"""

from __future__ import annotations

from typing import Any


def configure_gpiozero_for_pigpio() -> Any:
    """GPIO Zeroをpigpiodへ接続し、全GPIOの共通Factoryに設定する。"""

    try:
        from gpiozero import Device
        from gpiozero.pins.pigpio import PiGPIOFactory

        factory = PiGPIOFactory()
    except Exception as exc:
        raise RuntimeError(
            "pigpioへ接続できません。"
            "'sudo systemctl start pigpiod'を実行し、"
            "python3-pigpioがインストールされていることを確認してください"
        ) from exc

    Device.pin_factory = factory
    print("GPIO制御: pigpio（サーボの安定PWMを使用）")
    return factory
