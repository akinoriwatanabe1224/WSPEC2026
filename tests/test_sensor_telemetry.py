import unittest

from src.sensors.ads1015 import Ads1015ChannelReading
from src.sensors.bme280 import Bme280Reading
from src.sensors.bno055 import Bno055Reading
from src.twelite.sensor_telemetry import build_telemetry_messages


def make_imu() -> Bno055Reading:
    return Bno055Reading(
        acceleration_m_s2=(0.12, -0.34, 9.81),
        magnetic_field_ut=(12.3, -45.6, 78.9),
        gyroscope_deg_s=(1.2, -3.4, 5.6),
        euler_deg=(123.45, -6.78, 9.01),
        quaternion=(1.0, 0.0, 0.0, 0.0),
        linear_acceleration_m_s2=(0.0, 0.0, 0.0),
        gravity_m_s2=(0.0, 0.0, 9.81),
        temperature_c=25,
        calibration=(3, 2, 1, 0),
        system_status=5,
        system_error=0,
    )


def make_batteries() -> tuple[Ads1015ChannelReading, ...]:
    return tuple(
        Ads1015ChannelReading(
            channel=index,
            raw_count=1000,
            adc_voltage_v=voltage,
            battery_voltage_v=voltage,
        )
        for index, voltage in enumerate((25.2, 25.1, 8.4))
    )


class SensorTelemetryTests(unittest.TestCase):
    def test_builds_five_short_messages_with_shared_sequence(self) -> None:
        environment = Bme280Reading(23.45, 101325.0, 45.67, 12.34)
        messages = build_telemetry_messages(
            42,
            make_imu(),
            environment,
            make_batteries(),
        )
        self.assertEqual(len(messages), 5)
        self.assertEqual([message[0] for message in messages], list("IAMBV"))
        self.assertTrue(all(",000042," in message for message in messages))
        self.assertTrue(all(len(message.encode("utf-8")) <= 80 for message in messages))

    def test_sequence_wraps_at_six_digits(self) -> None:
        environment = Bme280Reading(23.45, 101325.0, 45.67, 12.34)
        messages = build_telemetry_messages(
            1_000_007,
            make_imu(),
            environment,
            make_batteries(),
        )
        self.assertTrue(all(",000007," in message for message in messages))

    def test_requires_three_battery_channels(self) -> None:
        environment = Bme280Reading(23.45, 101325.0, 45.67, 12.34)
        with self.assertRaises(ValueError):
            build_telemetry_messages(
                0,
                make_imu(),
                environment,
                make_batteries()[:2],
            )


if __name__ == "__main__":
    unittest.main()
