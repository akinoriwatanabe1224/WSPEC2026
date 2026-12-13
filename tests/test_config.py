import unittest

import config


class RobotConfigTests(unittest.TestCase):
    def test_vesc_kill_software_output_remains_gpio20(self) -> None:
        self.assertEqual(config.VESC_KILL_GPIO, 20)
        self.assertFalse(config.VESC_KILL_ACTIVE_HIGH)

    def test_bumpers_match_wspec_2026_v1_board(self) -> None:
        self.assertEqual(config.FRONT_BUMPER_GPIO, 5)
        self.assertEqual(config.BACK_BUMPER_GPIO, 6)

    def test_encoder_uses_standard_spi_ce0(self) -> None:
        self.assertEqual(config.ENCODER_SPI_CHIP_SELECT_GPIO, 8)
        self.assertEqual(config.ENCODER_SPI_DEVICE, 0)

    def test_i2c_sensor_addresses(self) -> None:
        self.assertEqual(config.BNO055_I2C_ADDRESS, 0x28)
        self.assertEqual(config.BME280_I2C_ADDRESSES, (0x76, 0x77))
        self.assertEqual(config.ADS1015_I2C_ADDRESS, 0x48)

    def test_twelite_uses_primary_uart(self) -> None:
        self.assertEqual(config.TWELITE_TX_GPIO, 14)
        self.assertEqual(config.TWELITE_RX_GPIO, 15)
        self.assertEqual(config.TWELITE_SERIAL_PORT, "/dev/serial0")
        self.assertEqual(config.TWELITE_BAUDRATE, 115_200)

    def test_battery_divider_ratios(self) -> None:
        self.assertEqual(config.ADS1015_DIVIDER_RATIOS, (7.8, 7.8, 2.8))

    def test_current_climber_drive_ratio(self) -> None:
        self.assertAlmostEqual(config.MOTOR_TO_DRIVE_RATIO, 57.0 / 17.0)

    def test_scorpion_motor_has_five_pole_pairs(self) -> None:
        self.assertEqual(config.MOTOR_POLE_PAIRS, 5.0)

    def test_duty_directions_are_opposite(self) -> None:
        self.assertEqual(config.UP_DUTY_SIGN, 1.0)
        self.assertEqual(config.RETURN_DUTY_SIGN, -1.0)


if __name__ == "__main__":
    unittest.main()
