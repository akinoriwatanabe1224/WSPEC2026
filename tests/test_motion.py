import unittest

from src.control.motion import startup_trapezoid_duty_magnitude


class StartupTrapezoidDutyTests(unittest.TestCase):
    def duty(self, progress_m: float, active_seconds: float) -> float:
        return startup_trapezoid_duty_magnitude(
            progress_m=progress_m,
            remaining_m=3.0 - progress_m,
            active_seconds=active_seconds,
            startup_initial_duty_percent=2.0,
            moving_minimum_duty_percent=7.0,
            maximum_duty_percent=10.0,
            startup_ramp_seconds=1.0,
            startup_exit_distance_m=0.005,
            acceleration_distance_m=0.5,
            deceleration_distance_m=0.5,
        )

    def test_stationary_startup_uses_time_ramp(self) -> None:
        self.assertAlmostEqual(self.duty(0.0, 0.0), 2.0)
        self.assertAlmostEqual(self.duty(0.0, 0.5), 4.5)
        self.assertAlmostEqual(self.duty(0.0, 1.0), 7.0)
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


if __name__ == "__main__":
    unittest.main()
