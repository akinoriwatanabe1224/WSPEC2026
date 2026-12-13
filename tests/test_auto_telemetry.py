import time
import unittest
from unittest.mock import patch

from src.twelite.auto_telemetry import (
    AUTO_SENSOR_CSV_HEADER,
    AutoTelemetryWorker,
    MotionTelemetrySnapshot,
    SensorTelemetrySnapshot,
    build_auto_event_message,
    build_auto_status_message,
)
from src.twelite.remote_protocol import AppUartFrame


class AutoTelemetryMessageTests(unittest.TestCase):
    def test_periodic_state_message_fits_twelite_packet(self) -> None:
        message = build_auto_status_message(
            123,
            MotionTelemetrySnapshot(
                state="FRONT_RELEASE_3",
                position_m=123.45,
                remaining_m=98.76,
                duty_percent=-50.0,
                motor_rpm=-12345.0,
                motor_temperature_c=70.2,
            ),
        )
        self.assertTrue(message.startswith("S,000123,FRONT_RELEASE_3,"))
        self.assertLessEqual(len(message.encode("utf-8")), 80)

    def test_long_japanese_event_is_truncated_to_packet_limit(self) -> None:
        message = build_auto_event_message(9, "異常内容" * 30)
        self.assertTrue(message.startswith("E,000009,"))
        self.assertLessEqual(len(message.encode("utf-8")), 80)

    def test_empty_sensor_snapshot_matches_csv_header(self) -> None:
        values = SensorTelemetrySnapshot().csv_values(
            "READY",
            time.monotonic(),
            "serial unavailable",
        )
        self.assertEqual(len(values), len(AUTO_SENSOR_CSV_HEADER))


class AutoTelemetryIsolationTests(unittest.TestCase):
    def test_received_command_is_filtered_by_monostick_address(self) -> None:
        worker = AutoTelemetryWorker(
            allowed_remote_addresses={0x810640CD},
        )
        allowed = AppUartFrame(1, 120, 0x810640CD, 200, 1, "C,000001,UP,1,10", 0)
        rejected = AppUartFrame(1, 120, 0x81234567, 200, 2, "C,000002,UP,1,10", 0)
        worker._queue_received(rejected)
        worker._queue_received(allowed)
        self.assertEqual(worker.get_received(), allowed)
        self.assertIsNone(worker.get_received())

    def test_wireless_and_sensor_failure_do_not_escape_to_caller(self) -> None:
        worker = AutoTelemetryWorker(
            state_rate_hz=20.0,
            sensor_rate_hz=20.0,
            minimum_packet_gap_seconds=0.0,
            reconnect_seconds=0.05,
        )
        with (
            patch(
                "src.twelite.auto_telemetry.TweliteUart",
                side_effect=OSError("wireless test failure"),
            ),
            patch(
                "src.twelite.auto_telemetry._SensorBundle",
                side_effect=OSError("sensor test failure"),
            ),
        ):
            worker.start()
            try:
                # 制御側の更新はUART/I2Cを呼ばず、例外を返さない。
                worker.update_motion("UP_ACCEL", 1.0, 2.0, 10.0, None)
                worker.publish_event("TEST_EVENT")
                deadline = time.monotonic() + 0.5
                while (
                    "wireless test failure" not in worker.twelite_error()
                    and time.monotonic() < deadline
                ):
                    time.sleep(0.01)
                self.assertEqual(worker.current_state(), "UP_ACCEL")
                self.assertIn("wireless test failure", worker.twelite_error())
            finally:
                worker.stop()


if __name__ == "__main__":
    unittest.main()
