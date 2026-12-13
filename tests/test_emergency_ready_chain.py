from __future__ import annotations

import sys
import types
import unittest
from unittest.mock import patch

# Windows上ではRaspberry Pi専用モジュールを最小限のダミーへ置き換える。
try:
    import gpiozero  # noqa: F401
except ImportError:
    gpiozero_stub = types.ModuleType("gpiozero")
    dummy = type("DummyGpioDevice", (), {})
    for name in (
        "AngularServo",
        "Button",
        "DigitalInputDevice",
        "DigitalOutputDevice",
        "Device",
    ):
        setattr(gpiozero_stub, name, dummy)
    sys.modules["gpiozero"] = gpiozero_stub

try:
    import spidev  # noqa: F401
except ImportError:
    spidev_stub = types.ModuleType("spidev")
    spidev_stub.SpiDev = type("DummySpiDev", (), {})
    sys.modules["spidev"] = spidev_stub

import main_auto


class FakeInput:
    def __init__(self, active: bool = False) -> None:
        self.is_active = active


class FakeButton:
    is_pressed = False


class FakeKillOutput:
    """gpiozeroの論理値を模擬する。True=Kill、False=Ready要求。"""

    def __init__(self, value: bool = True) -> None:
        self.value = value

    def on(self) -> None:
        self.value = True

    def off(self) -> None:
        self.value = False


class EmergencyReadyChainTests(unittest.TestCase):
    def make_safety(
        self,
        emergency_active: bool,
        kill_active: bool = True,
    ) -> main_auto.SafetyMonitor:
        return main_auto.SafetyMonitor(
            FakeButton(),
            FakeButton(),
            FakeInput(emergency_active),
            FakeKillOutput(kill_active),
            type("Servo", (), {"angle": 0.0})(),
        )

    def test_commanded_kill_low_is_not_misread_as_emergency(self) -> None:
        safety = self.make_safety(emergency_active=True, kill_active=True)
        self.assertFalse(safety.emergency_active)
        safety.handle_emergency_input()
        self.assertFalse(safety.event.is_set())

    @patch("main_auto.time.sleep", return_value=None)
    def test_ready_request_accepts_high_feedback(self, _sleep: object) -> None:
        safety = self.make_safety(emergency_active=False)
        safety.request_ready()
        self.assertFalse(safety.kill_output.value)
        self.assertFalse(safety.event.is_set())

    @patch("main_auto.time.sleep", return_value=None)
    def test_ready_request_rejects_low_feedback(self, _sleep: object) -> None:
        safety = self.make_safety(emergency_active=True)
        with self.assertRaises(main_auto.AutoControlError):
            safety.request_ready()
        self.assertTrue(safety.kill_output.value)
        self.assertTrue(safety.event.is_set())
        self.assertEqual(safety.reason, "EMERGENCY_NOT_READY")

    def test_low_feedback_during_ready_trips(self) -> None:
        safety = self.make_safety(emergency_active=True, kill_active=False)
        safety.handle_emergency_input()
        self.assertTrue(safety.kill_output.value)
        self.assertTrue(safety.event.is_set())
        self.assertEqual(safety.reason, "EMERGENCY")


if __name__ == "__main__":
    unittest.main()
