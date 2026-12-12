"""AE-BME280の温度・気圧・湿度をI2Cで確認する。"""

from __future__ import annotations

import argparse
import math
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

PROJECT_ROOT = Path(__file__).resolve().parents[2]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from config import BME280_I2C_ADDRESSES, SENSOR_I2C_BUS
from src.sensors.i2c_common import (
    open_smbus,
    signed_8,
    signed_16_le,
    unsigned_16_le,
)


@dataclass(frozen=True)
class Bme280Calibration:
    t1: int
    t2: int
    t3: int
    p1: int
    p2: int
    p3: int
    p4: int
    p5: int
    p6: int
    p7: int
    p8: int
    p9: int
    h1: int
    h2: int
    h3: int
    h4: int
    h5: int
    h6: int


@dataclass(frozen=True)
class Bme280Reading:
    temperature_c: float
    pressure_pa: float
    humidity_percent: float
    altitude_m: float


class Bme280:
    CHIP_ID = 0x60
    CHIP_ID_REGISTER = 0xD0
    RESET_REGISTER = 0xE0
    CTRL_HUM_REGISTER = 0xF2
    CTRL_MEAS_REGISTER = 0xF4
    CONFIG_REGISTER = 0xF5
    DATA_REGISTER = 0xF7

    def __init__(
        self,
        bus_number: int = SENSOR_I2C_BUS,
        address: int | None = None,
        bus: Any | None = None,
    ) -> None:
        self._owns_bus = bus is None
        self.bus = open_smbus(bus_number) if bus is None else bus
        try:
            self.address = self._detect_address(address)
            self.calibration = self._read_calibration()
            self._configure()
        except BaseException:
            self.close()
            raise

    def _detect_address(self, requested: int | None) -> int:
        candidates = (requested,) if requested is not None else BME280_I2C_ADDRESSES
        for address in candidates:
            try:
                chip_id = self.bus.read_byte_data(address, self.CHIP_ID_REGISTER)
            except OSError:
                continue
            if chip_id == self.CHIP_ID:
                return address
        addresses = ", ".join(f"0x{x:02X}" for x in candidates)
        raise RuntimeError(f"BME280が見つかりません: 候補={addresses}")

    @staticmethod
    def _signed_12(value: int) -> int:
        return value - 0x1000 if value & 0x800 else value

    def _read_calibration(self) -> Bme280Calibration:
        first = self.bus.read_i2c_block_data(self.address, 0x88, 26)
        humidity = self.bus.read_i2c_block_data(self.address, 0xE1, 7)
        return Bme280Calibration(
            t1=unsigned_16_le(first, 0),
            t2=signed_16_le(first, 2),
            t3=signed_16_le(first, 4),
            p1=unsigned_16_le(first, 6),
            p2=signed_16_le(first, 8),
            p3=signed_16_le(first, 10),
            p4=signed_16_le(first, 12),
            p5=signed_16_le(first, 14),
            p6=signed_16_le(first, 16),
            p7=signed_16_le(first, 18),
            p8=signed_16_le(first, 20),
            p9=signed_16_le(first, 22),
            h1=first[25],
            h2=signed_16_le(humidity, 0),
            h3=humidity[2],
            h4=self._signed_12((humidity[3] << 4) | (humidity[4] & 0x0F)),
            h5=self._signed_12((humidity[5] << 4) | (humidity[4] >> 4)),
            h6=signed_8(humidity[6]),
        )

    def _configure(self) -> None:
        # 湿度・温度・気圧をx1オーバーサンプリング、通常モードで測定する。
        self.bus.write_byte_data(self.address, self.CTRL_HUM_REGISTER, 0x01)
        self.bus.write_byte_data(self.address, self.CONFIG_REGISTER, 0xA0)
        self.bus.write_byte_data(self.address, self.CTRL_MEAS_REGISTER, 0x27)
        time.sleep(0.1)

    @staticmethod
    def compensate(
        calibration: Bme280Calibration,
        raw_temperature: int,
        raw_pressure: int,
        raw_humidity: int,
    ) -> tuple[float, float, float]:
        """Boschデータシートの浮動小数点補正式を適用する。"""

        c = calibration
        var1 = (raw_temperature / 16384.0 - c.t1 / 1024.0) * c.t2
        var2 = ((raw_temperature / 131072.0 - c.t1 / 8192.0) ** 2) * c.t3
        t_fine = var1 + var2
        temperature_c = t_fine / 5120.0

        var1 = t_fine / 2.0 - 64000.0
        var2 = var1 * var1 * c.p6 / 32768.0
        var2 = var2 + var1 * c.p5 * 2.0
        var2 = var2 / 4.0 + c.p4 * 65536.0
        var1 = (c.p3 * var1 * var1 / 524288.0 + c.p2 * var1) / 524288.0
        var1 = (1.0 + var1 / 32768.0) * c.p1
        if var1 == 0:
            raise RuntimeError("BME280気圧補正で0除算を検出しました")
        pressure_pa = 1048576.0 - raw_pressure
        pressure_pa = (pressure_pa - var2 / 4096.0) * 6250.0 / var1
        var1 = c.p9 * pressure_pa * pressure_pa / 2147483648.0
        var2 = pressure_pa * c.p8 / 32768.0
        pressure_pa = pressure_pa + (var1 + var2 + c.p7) / 16.0

        humidity = t_fine - 76800.0
        humidity = (
            raw_humidity - (c.h4 * 64.0 + c.h5 / 16384.0 * humidity)
        ) * (
            c.h2
            / 65536.0
            * (
                1.0
                + c.h6 / 67108864.0 * humidity
                * (1.0 + c.h3 / 67108864.0 * humidity)
            )
        )
        humidity = humidity * (1.0 - c.h1 * humidity / 524288.0)
        humidity = max(0.0, min(100.0, humidity))
        return temperature_c, pressure_pa, humidity

    def read(self, sea_level_pressure_hpa: float = 1013.25) -> Bme280Reading:
        data = self.bus.read_i2c_block_data(self.address, self.DATA_REGISTER, 8)
        raw_pressure = (data[0] << 12) | (data[1] << 4) | (data[2] >> 4)
        raw_temperature = (data[3] << 12) | (data[4] << 4) | (data[5] >> 4)
        raw_humidity = (data[6] << 8) | data[7]
        temperature_c, pressure_pa, humidity = self.compensate(
            self.calibration,
            raw_temperature,
            raw_pressure,
            raw_humidity,
        )
        if sea_level_pressure_hpa <= 0:
            raise ValueError("海面気圧は0より大きくしてください")
        altitude_m = 44330.0 * (
            1.0 - math.pow((pressure_pa / 100.0) / sea_level_pressure_hpa, 0.1903)
        )
        return Bme280Reading(
            temperature_c=temperature_c,
            pressure_pa=pressure_pa,
            humidity_percent=humidity,
            altitude_m=altitude_m,
        )

    def close(self) -> None:
        if self._owns_bus and self.bus is not None:
            self.bus.close()
            self.bus = None

    def __enter__(self) -> "Bme280":
        return self

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        self.close()


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="BME280気圧センサー単体テスト")
    parser.add_argument("--bus", type=int, default=SENSOR_I2C_BUS)
    parser.add_argument(
        "--address",
        type=lambda text: int(text, 0),
        default=None,
        help="省略時は0x76、0x77を順に検索",
    )
    parser.add_argument("--interval", type=float, default=1.0)
    parser.add_argument("--sea-level-hpa", type=float, default=1013.25)
    return parser


def main() -> int:
    args = build_parser().parse_args()
    if args.interval <= 0:
        raise SystemExit("--intervalは0より大きくしてください")
    try:
        with Bme280(args.bus, args.address) as sensor:
            print(f"BME280 initialized: bus={args.bus}, address=0x{sensor.address:02X}")
            print("高度は指定した海面気圧からの換算値です。Ctrl+Cで終了します")
            while True:
                value = sensor.read(args.sea_level_hpa)
                print(
                    f"Temperature={value.temperature_c:+.2f} C | "
                    f"Pressure={value.pressure_pa / 100.0:.2f} hPa | "
                    f"Humidity={value.humidity_percent:.2f} % | "
                    f"Altitude={value.altitude_m:+.2f} m",
                    flush=True,
                )
                time.sleep(args.interval)
    except KeyboardInterrupt:
        print("\nBME280 test finished")
        return 0
    except (OSError, RuntimeError, ValueError) as exc:
        print(f"BME280 error: {exc}")
        return 1


if __name__ == "__main__":
    raise SystemExit(main())

