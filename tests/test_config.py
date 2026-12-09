import unittest

import config


class RobotConfigTests(unittest.TestCase):
    def test_vesc_kill_uses_verified_gpio20(self) -> None:
        self.assertEqual(config.VESC_KILL_GPIO, 20)

    def test_current_climber_drive_ratio(self) -> None:
        self.assertAlmostEqual(config.MOTOR_TO_DRIVE_RATIO, 57.0 / 17.0)

    def test_scorpion_motor_has_five_pole_pairs(self) -> None:
        self.assertEqual(config.MOTOR_POLE_PAIRS, 5.0)

    def test_duty_directions_are_opposite(self) -> None:
        self.assertEqual(config.UP_DUTY_SIGN, 1.0)
        self.assertEqual(config.RETURN_DUTY_SIGN, -1.0)


if __name__ == "__main__":
    unittest.main()
