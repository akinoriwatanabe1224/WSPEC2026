from __future__ import annotations

import sys
import types
import unittest


try:
    import gpiozero  # noqa: F401
except ImportError:
    gpiozero_stub = types.ModuleType("gpiozero")
    dummy = type("DummyGpioDevice", (), {})
    for name in ("AngularServo", "Button", "DigitalInputDevice", "DigitalOutputDevice"):
        setattr(gpiozero_stub, name, dummy)
    sys.modules["gpiozero"] = gpiozero_stub

from src.motor_test.safety_motor_test import (  # noqa: E402
    ContinuousHighDetector,
    MAX_ALLOWED_TEST_DUTY_PERCENT,
    validate_arguments,
)


class ContinuousHighDetectorTests(unittest.TestCase):
    def test_requires_continuous_high(self) -> None:
        detector = ContinuousHighDetector(0.5)
        self.assertFalse(detector.update(True, 1.0))
        self.assertFalse(detector.update(True, 1.49))
        self.assertTrue(detector.update(True, 1.50))

    def test_low_resets_confirmation_time(self) -> None:
        detector = ContinuousHighDetector(0.5)
        detector.update(True, 1.0)
        self.assertFalse(detector.update(False, 1.4))
        self.assertFalse(detector.update(True, 1.6))
        self.assertFalse(detector.update(True, 2.0))
        self.assertTrue(detector.update(True, 2.1))


class SafetyMotorTestArgumentTests(unittest.TestCase):
    def test_accepts_normal_test_values(self) -> None:
        validate_arguments(10.0, 5.0)
        validate_arguments(-10.0, 5.0)

    def test_rejects_zero_and_excessive_duty(self) -> None:
        with self.assertRaises(ValueError):
            validate_arguments(0.0, 5.0)
        with self.assertRaises(ValueError):
            validate_arguments(MAX_ALLOWED_TEST_DUTY_PERCENT + 0.1, 5.0)

    def test_rejects_nonpositive_duration(self) -> None:
        with self.assertRaises(ValueError):
            validate_arguments(10.0, 0.0)


if __name__ == "__main__":
    unittest.main()
