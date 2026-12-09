import unittest

from src.control.motion import (
    counts_per_meter,
    duty_ramp_distance_m,
    dynamic_encoder_speed_limit_m_s,
    encoder_delta_limit_counts,
    encoder_speed_m_s,
    return_origin_reached,
    slew_limited_duty_magnitude,
    startup_trapezoid_duty_magnitude,
    theoretical_drive_speed_m_s,
    theoretical_peak_duty_percent,
    time_ramp_duty_magnitude,
)


class StartupTrapezoidDutyTests(unittest.TestCase):
    def duty(self, progress_m: float, active_seconds: float) -> float:
        return startup_trapezoid_duty_magnitude(
            progress_m=progress_m,
            remaining_m=3.0 - progress_m,
            active_seconds=active_seconds,
            startup_initial_duty_percent=2.0,
            moving_minimum_duty_percent=7.0,
            maximum_duty_percent=10.0,
            startup_ramp_seconds=2.0,
            startup_exit_distance_m=0.005,
            acceleration_distance_m=0.5,
            deceleration_distance_m=0.5,
        )

    def test_stationary_startup_uses_time_ramp(self) -> None:
        self.assertAlmostEqual(self.duty(0.0, 0.0), 2.0)
        self.assertAlmostEqual(self.duty(0.0, 0.5), 3.25)
        self.assertAlmostEqual(self.duty(0.0, 1.0), 4.5)
        self.assertAlmostEqual(self.duty(0.0, 2.0), 7.0)

    def test_distance_profile_starts_after_five_millimeters(self) -> None:
        duty = self.duty(0.005, 0.1)
        self.assertGreaterEqual(duty, 7.0)
        self.assertLess(duty, 10.0)

    def test_invalid_duty_order_is_rejected(self) -> None:
        with self.assertRaises(ValueError):
            startup_trapezoid_duty_magnitude(
                progress_m=0.0,
                remaining_m=3.0,
                active_seconds=0.0,
                startup_initial_duty_percent=8.0,
                moving_minimum_duty_percent=7.0,
                maximum_duty_percent=10.0,
                startup_ramp_seconds=1.0,
                startup_exit_distance_m=0.005,
                acceleration_distance_m=0.5,
                deceleration_distance_m=0.5,
            )


class RobotMotionConversionTests(unittest.TestCase):
    def test_encoder_ratio_is_applied_to_counts_per_meter(self) -> None:
        direct = counts_per_meter(0.03, 5120, 4)
        doubled = counts_per_meter(0.03, 5120, 4, 2.0)
        self.assertAlmostEqual(doubled, direct * 2.0)

    def test_theoretical_speed_uses_reduction_and_maximum_duty(self) -> None:
        speed = theoretical_drive_speed_m_s(
            motor_kv_rpm_per_v=1005.0,
            battery_voltage_v=25.2,
            maximum_duty_percent=10.0,
            motor_to_drive_ratio=57.0 / 17.0,
            wheel_diameter_m=0.030,
        )
        self.assertAlmostEqual(speed, 1.1864, places=3)

    def test_theoretical_speed_rejects_invalid_settings(self) -> None:
        with self.assertRaises(ValueError):
            theoretical_drive_speed_m_s(1005.0, 25.2, 101.0, 57.0 / 17.0, 0.03)

    def test_dynamic_limit_uses_floor_below_seven_percent(self) -> None:
        limit = dynamic_encoder_speed_limit_m_s(
            1005.0,
            25.2,
            7.0,
            57.0 / 17.0,
            0.030,
            1.5,
            1.5,
        )
        self.assertEqual(limit, 1.5)

    def test_dynamic_limit_tracks_ten_percent_maximum_duty(self) -> None:
        limit = dynamic_encoder_speed_limit_m_s(
            1005.0,
            25.2,
            10.0,
            57.0 / 17.0,
            0.030,
            1.5,
            1.5,
        )
        self.assertAlmostEqual(limit, 1.7796, places=3)


class TimeRampDutyTests(unittest.TestCase):
    def test_front_release_ramps_from_two_to_ten_percent(self) -> None:
        self.assertAlmostEqual(time_ramp_duty_magnitude(0.0, 2.0, 10.0, 2.0), 2.0)
        self.assertAlmostEqual(time_ramp_duty_magnitude(1.0, 2.0, 10.0, 2.0), 6.0)
        self.assertAlmostEqual(time_ramp_duty_magnitude(2.0, 2.0, 10.0, 2.0), 10.0)
        self.assertAlmostEqual(time_ramp_duty_magnitude(5.0, 2.0, 10.0, 2.0), 10.0)

    def test_time_ramp_rejects_invalid_duty_order(self) -> None:
        with self.assertRaises(ValueError):
            time_ramp_duty_magnitude(0.0, 11.0, 10.0, 2.0)


class DutySlewRateTests(unittest.TestCase):
    def test_twenty_percent_per_second_is_one_percent_per_cycle(self) -> None:
        duty = slew_limited_duty_magnitude(2.0, 10.0, 0.05, 20.0, 20.0)
        self.assertAlmostEqual(duty, 3.0)

    def test_two_to_ten_percent_takes_eight_cycles(self) -> None:
        duty = 2.0
        for _ in range(8):
            duty = slew_limited_duty_magnitude(
                duty,
                10.0,
                0.05,
                20.0,
                20.0,
            )
        self.assertAlmostEqual(duty, 10.0)

    def test_ramp_does_not_overshoot_target(self) -> None:
        duty_up = slew_limited_duty_magnitude(9.5, 10.0, 0.05, 20.0, 20.0)
        duty_down = slew_limited_duty_magnitude(7.5, 7.0, 0.05, 20.0, 20.0)
        self.assertAlmostEqual(duty_up, 10.0)
        self.assertAlmostEqual(duty_down, 7.0)

    def test_invalid_slew_rate_is_rejected(self) -> None:
        with self.assertRaises(ValueError):
            slew_limited_duty_magnitude(2.0, 10.0, 0.05, 0.0, 20.0)


class DutyRampDistanceTests(unittest.TestCase):
    def ramp_distance(self, start: float, end: float, rate: float = 20.0) -> float:
        return duty_ramp_distance_m(
            start,
            end,
            rate,
            motor_kv_rpm_per_v=1005.0,
            battery_voltage_v=22.2,
            motor_to_drive_ratio=57.0 / 17.0,
            wheel_diameter_m=0.030,
        )

    def test_two_to_fifty_and_fifty_to_zero_distances(self) -> None:
        self.assertAlmostEqual(self.ramp_distance(2.0, 50.0), 6.522, places=3)
        self.assertAlmostEqual(self.ramp_distance(50.0, 0.0), 6.533, places=3)

    def test_short_distance_uses_triangular_profile(self) -> None:
        peak = theoretical_peak_duty_percent(
            available_distance_m=1.9,
            initial_duty_percent=2.0,
            maximum_duty_percent=50.0,
            ramp_up_percent_per_second=20.0,
            ramp_down_percent_per_second=20.0,
            motor_kv_rpm_per_v=1005.0,
            battery_voltage_v=22.2,
            motor_to_drive_ratio=57.0 / 17.0,
            wheel_diameter_m=0.030,
        )
        self.assertGreater(peak, 2.0)
        self.assertLess(peak, 50.0)

    def test_long_distance_reaches_maximum_duty(self) -> None:
        peak = theoretical_peak_duty_percent(
            available_distance_m=99.5,
            initial_duty_percent=2.0,
            maximum_duty_percent=50.0,
            ramp_up_percent_per_second=20.0,
            ramp_down_percent_per_second=20.0,
            motor_kv_rpm_per_v=1005.0,
            battery_voltage_v=22.2,
            motor_to_drive_ratio=57.0 / 17.0,
            wheel_diameter_m=0.030,
        )
        self.assertEqual(peak, 50.0)


class EncoderDeltaLimitTests(unittest.TestCase):
    def test_measured_test_run_delta_is_allowed(self) -> None:
        counts_per_m = 217299.5
        sample_seconds = 0.05
        measured_delta = 12077
        measured_speed = encoder_speed_m_s(
            measured_delta,
            counts_per_m,
            sample_seconds,
        )
        allowed_delta = encoder_delta_limit_counts(
            maximum_speed_m_s=1.5,
            counts_per_m=counts_per_m,
            sample_seconds=sample_seconds,
            safety_margin=1.0,
        )

        self.assertAlmostEqual(measured_speed, 1.1116, places=4)
        self.assertLess(measured_delta, allowed_delta)
        self.assertAlmostEqual(allowed_delta, 16297.4625)

    def test_ten_percent_dynamic_limit_uses_motor_model(self) -> None:
        theoretical_speed = theoretical_drive_speed_m_s(
            1005.0,
            25.2,
            10.0,
            57.0 / 17.0,
            0.030,
        )
        allowed_delta = encoder_delta_limit_counts(
            maximum_speed_m_s=theoretical_speed,
            counts_per_m=217299.5,
            sample_seconds=0.05,
            safety_margin=1.5,
        )
        self.assertAlmostEqual(allowed_delta, 19337.2, delta=1.0)

    def test_large_jump_still_exceeds_limit(self) -> None:
        allowed_delta = encoder_delta_limit_counts(
            maximum_speed_m_s=1.5,
            counts_per_m=217299.5,
            sample_seconds=0.05,
            safety_margin=1.0,
        )
        self.assertGreater(30000, allowed_delta)


class ReturnOriginTests(unittest.TestCase):
    def test_positive_start_stops_inside_tolerance(self) -> None:
        self.assertTrue(return_origin_reached(1.0, 0.04, 0.05))

    def test_positive_start_stops_after_crossing_zero(self) -> None:
        self.assertTrue(return_origin_reached(1.0, -0.10, 0.05))

    def test_positive_start_keeps_running_before_tolerance(self) -> None:
        self.assertFalse(return_origin_reached(1.0, 0.06, 0.05))

    def test_negative_start_is_symmetric(self) -> None:
        self.assertTrue(return_origin_reached(-1.0, -0.04, 0.05))
        self.assertTrue(return_origin_reached(-1.0, 0.10, 0.05))
        self.assertFalse(return_origin_reached(-1.0, -0.06, 0.05))


if __name__ == "__main__":
    unittest.main()
