import sys
import types
import unittest
import csv
import io


# Windows上の単体テストではRaspberry Pi専用モジュールだけを置き換える。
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
from main_remote_auto import RemoteCommandManager
from src.twelite.remote_protocol import parse_remote_command, parse_remote_reply


class FakeTelemetry:
    def __init__(self) -> None:
        self.sent: list[str] = []

    def publish_priority(self, message: str) -> None:
        self.sent.append(message)

    def get_received(self):
        return None


class RemoteCommandManagerTests(unittest.TestCase):
    def setUp(self) -> None:
        self.telemetry = FakeTelemetry()
        self.manager = RemoteCommandManager(self.telemetry)  # type: ignore[arg-type]
        config = parse_remote_command(
            "C,000001,CONFIG,5.000,20.00,15.00,A202"
        )
        self.assertIsNotNone(self.manager.apply_config(config))

    def test_first_up_is_accepted_without_confirmation(self) -> None:
        command = parse_remote_command("C,000002,UP,5.000,20.00")
        plan = self.manager.build_move_plan(command, 0.0)
        self.assertIsNotNone(plan)
        assert plan is not None
        self.assertFalse(self.manager.confirmation_required(plan))
        self.assertAlmostEqual(plan.target_position_m, 5.0)

    def test_repeated_up_requires_token_confirmation(self) -> None:
        self.manager.last_completed_direction = "UP"
        command = parse_remote_command("C,000002,UP,0.100,5.00")
        plan = self.manager.build_move_plan(command, 5.0)
        assert plan is not None
        self.assertTrue(self.manager.confirmation_required(plan))
        self.manager.request_confirmation(plan)
        reply = parse_remote_reply(self.telemetry.sent[-1])
        self.assertEqual(reply.status, "CONFIRM")
        token = reply.arguments[0]
        confirmed = self.manager.confirm(
            parse_remote_command(f"C,000003,CONFIRM,{token}")
        )
        self.assertEqual(confirmed, plan)

    def test_normal_down_returns_to_saved_up_start(self) -> None:
        self.manager.last_completed_direction = "UP"
        self.manager.cycle_home_position_m = 0.25
        command = parse_remote_command("C,000004,DOWN,HOME,15.00")
        plan = self.manager.build_move_plan(command, 5.25)
        assert plan is not None
        self.assertFalse(self.manager.confirmation_required(plan))
        self.assertTrue(plan.exact_target)
        self.assertAlmostEqual(plan.distance_m, 5.0)
        self.assertAlmostEqual(plan.target_position_m, 0.25)

    def test_repeated_down_correction_requires_confirmation(self) -> None:
        self.manager.last_completed_direction = "DOWN"
        command = parse_remote_command("C,000005,DOWN,0.100,5.00")
        plan = self.manager.build_move_plan(command, 0.02)
        assert plan is not None
        self.assertTrue(self.manager.confirmation_required(plan))
        self.assertAlmostEqual(plan.target_position_m, -0.08)

    def test_duty_above_pi_limit_is_rejected(self) -> None:
        command = parse_remote_command("C,000006,UP,1.000,500.00")
        self.assertIsNone(self.manager.build_move_plan(command, 0.0))
        reply = parse_remote_reply(self.telemetry.sent[-1])
        self.assertEqual(reply.status, "NG")
        self.assertEqual(reply.arguments, ("MOVE_RANGE",))


class AutoCsvRemoteColumnsTests(unittest.TestCase):
    def test_header_and_row_have_same_number_of_columns(self) -> None:
        output = io.StringIO()
        logger = main_auto.AutoCsvLogger(
            output,
            target_distance_m=5.0,
            tolerance_m=0.0,
            session_mode="REMOTE_AUTO",
        )
        logger.set_remote_context(
            cycle_number=1,
            move_id=2,
            requested_direction="DOWN",
            state_transition="TOP_HOLD>DOWN_READY",
        )
        tracker = types.SimpleNamespace(
            raw_count=10,
            relative_count=10,
            position_m=0.1,
            rpm=0.0,
        )
        inactive = types.SimpleNamespace(is_pressed=False, is_active=False)
        safety = types.SimpleNamespace(
            front=inactive,
            back=inactive,
            emergency=inactive,
            event=types.SimpleNamespace(is_set=lambda: False),
            reason="",
            servo=types.SimpleNamespace(angle=0.0),
            kill_output=types.SimpleNamespace(value=True),
        )
        logger.write(None, tracker, "REMOTE_WAIT", 0.0, 0.0, safety)
        rows = list(csv.reader(io.StringIO(output.getvalue())))
        self.assertEqual(len(rows), 2)
        self.assertEqual(len(rows[0]), len(rows[1]))
        transition_index = rows[0].index("state_transition")
        self.assertEqual(rows[1][transition_index], "TOP_HOLD>DOWN_READY")
        self.assertEqual(logger.remote_context["state_transition"], "")


if __name__ == "__main__":
    unittest.main()
