import unittest

from src.sensors.ads1015 import Ads1015
from src.sensors.bme280 import Bme280, Bme280Calibration
from src.sensors.bno055 import Bno055
from src.sensors.i2c_common import signed_16_le


class I2cDecodeTests(unittest.TestCase):
    def test_signed_little_endian(self) -> None:
        self.assertEqual(signed_16_le([0x34, 0x12]), 0x1234)
        self.assertEqual(signed_16_le([0x00, 0x80]), -32768)


class Bno055DecodeTests(unittest.TestCase):
    def test_calibration_fields(self) -> None:
        self.assertEqual(Bno055.decode_calibration(0b11_10_01_00), (3, 2, 1, 0))


class Ads1015ConversionTests(unittest.TestCase):
    def test_positive_full_scale_conversion(self) -> None:
        self.assertEqual(Ads1015.decode_conversion(0x7FF0), 2047)
        self.assertAlmostEqual(Ads1015.raw_to_voltage(2047), 4.094, places=3)

    def test_negative_conversion(self) -> None:
        self.assertEqual(Ads1015.decode_conversion(0xFFF0), -1)
        self.assertEqual(Ads1015.decode_conversion(0x8000), -2048)


class Bme280CompensationTests(unittest.TestCase):
    def test_bosch_temperature_and_pressure_example(self) -> None:
        calibration = Bme280Calibration(
            t1=27504,
            t2=26435,
            t3=-1000,
            p1=36477,
            p2=-10685,
            p3=3024,
            p4=2855,
            p5=140,
            p6=-7,
            p7=15500,
            p8=-14600,
            p9=6000,
            h1=0,
            h2=0,
            h3=0,
            h4=0,
            h5=0,
            h6=0,
        )
        temperature, pressure, humidity = Bme280.compensate(
            calibration,
            raw_temperature=519888,
            raw_pressure=415148,
            raw_humidity=0,
        )
        self.assertAlmostEqual(temperature, 25.08, places=2)
        self.assertAlmostEqual(pressure, 100653.3, delta=0.2)
        self.assertEqual(humidity, 0.0)


if __name__ == "__main__":
    unittest.main()
