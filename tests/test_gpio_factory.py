import io
import sys
import types
import unittest
from contextlib import redirect_stdout
from unittest.mock import patch

from src.gpio_factory import configure_gpiozero_for_pigpio


class GpioFactoryTests(unittest.TestCase):
    def fake_modules(self, factory_type: type) -> dict[str, types.ModuleType]:
        gpiozero = types.ModuleType("gpiozero")
        gpiozero_pins = types.ModuleType("gpiozero.pins")
        gpiozero_pigpio = types.ModuleType("gpiozero.pins.pigpio")

        class FakeDevice:
            pin_factory = None

        gpiozero.Device = FakeDevice
        gpiozero_pigpio.PiGPIOFactory = factory_type
        return {
            "gpiozero": gpiozero,
            "gpiozero.pins": gpiozero_pins,
            "gpiozero.pins.pigpio": gpiozero_pigpio,
        }

    def test_configures_pigpio_as_the_common_factory(self) -> None:
        class FakeFactory:
            pass

        modules = self.fake_modules(FakeFactory)
        with patch.dict(sys.modules, modules):
            with redirect_stdout(io.StringIO()):
                factory = configure_gpiozero_for_pigpio()

        self.assertIs(modules["gpiozero"].Device.pin_factory, factory)

    def test_connection_failure_has_actionable_message(self) -> None:
        class FailingFactory:
            def __init__(self) -> None:
                raise OSError("connection refused")

        modules = self.fake_modules(FailingFactory)
        with patch.dict(sys.modules, modules):
            with self.assertRaisesRegex(RuntimeError, "systemctl start pigpiod"):
                configure_gpiozero_for_pigpio()


if __name__ == "__main__":
    unittest.main()
