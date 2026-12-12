"""AE-ADS1015と基板上のバッテリー分圧回路を確認する。"""

from __future__ import annotations

import argparse
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

PROJECT_ROOT = Path(__file__).resolve().parents[2]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from config import (
    ADS1015_DIVIDER_RATIOS,
    ADS1015_I2C_ADDRESS,
    SENSOR_I2C_BUS,
)
from src.sensors.i2c_common import open_smbus


@dataclass(frozen=True)
class Ads1015ChannelReading:
    channel: int
    raw_count: int
    adc_voltage_v: float
    battery_voltage_v: float


class Ads1015:
    CONVERSION_REGISTER = 0x00
    CONFIG_REGISTER = 0x01
    FULL_SCALE_VOLTAGE_V = 4.096
    COUNTS_PER_FULL_SCALE = 2048.0

    def __init__(
        self,
        bus_number: int = SENSOR_I2C_BUS,
        address: int = ADS1015_I2C_ADDRESS,
        bus: Any | None = None,
    ) -> None:
        self._owns_bus = bus is None
        self.bus = open_smbus(bus_number) if bus is None else bus
        self.address = address
        try:
            # ADS1015にはIDレジスタがないため、Configレジスタの応答を確認する。
            self._read_register(self.CONFIG_REGISTER)
        except Exception as exc:
            self.close()
            raise RuntimeError(
                f"ADS1015が0x{address:02X}で応答しません"
            ) from exc

    def _read_register(self, register: int) -> int:
        data = self.bus.read_i2c_block_data(self.address, register, 2)
        return (data[0] << 8) | data[1]

    def _write_register(self, register: int, value: int) -> None:
        self.bus.write_i2c_block_data(
            self.address,
            register,
            [(value >> 8) & 0xFF, value & 0xFF],
        )

    @staticmethod
    def decode_conversion(register_value: int) -> int:
        """左詰め12 bit変換値を符号付き整数へ変換する。"""

        if register_value & 0x8000:
            register_value -= 0x10000
        return register_value >> 4

    @classmethod
    def raw_to_voltage(cls, raw_count: int) -> float:
        return raw_count * cls.FULL_SCALE_VOLTAGE_V / cls.COUNTS_PER_FULL_SCALE

    def read_channel(self, channel: int) -> Ads1015ChannelReading:
        if channel not in (0, 1, 2, 3):
            raise ValueError("ADS1015 channelは0～3です")
        mux = 0x04 + channel
        # 単発変換、AINx-GND、±4.096 V、1600 SPS、比較器無効。
        config = 0x8000 | (mux << 12) | 0x0200 | 0x0100 | 0x0080 | 0x0003
        self._write_register(self.CONFIG_REGISTER, config)

        deadline = time.monotonic() + 0.05
        while time.monotonic() < deadline:
            if self._read_register(self.CONFIG_REGISTER) & 0x8000:
                break
            time.sleep(0.001)
        else:
            raise TimeoutError(f"ADS1015 A{channel}変換が完了しません")

        raw_count = self.decode_conversion(
            self._read_register(self.CONVERSION_REGISTER)
        )
        adc_voltage = self.raw_to_voltage(raw_count)
        divider_ratio = (
            ADS1015_DIVIDER_RATIOS[channel]
            if channel < len(ADS1015_DIVIDER_RATIOS)
            else 1.0
        )
        return Ads1015ChannelReading(
            channel=channel,
            raw_count=raw_count,
            adc_voltage_v=adc_voltage,
            battery_voltage_v=max(0.0, adc_voltage) * divider_ratio,
        )

    def read_battery_channels(self) -> tuple[Ads1015ChannelReading, ...]:
        return tuple(self.read_channel(channel) for channel in range(3))

    def close(self) -> None:
        if self._owns_bus and self.bus is not None:
            self.bus.close()
            self.bus = None

    def __enter__(self) -> "Ads1015":
        return self

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        self.close()


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="ADS1015バッテリー監視単体テスト")
    parser.add_argument("--bus", type=int, default=SENSOR_I2C_BUS)
    parser.add_argument(
        "--address",
        type=lambda text: int(text, 0),
        default=ADS1015_I2C_ADDRESS,
    )
    parser.add_argument("--interval", type=float, default=1.0)
    return parser


def main() -> int:
    args = build_parser().parse_args()
    if args.interval <= 0:
        raise SystemExit("--intervalは0より大きくしてください")
    try:
        with Ads1015(args.bus, args.address) as sensor:
            print(f"ADS1015 initialized: bus={args.bus}, address=0x{sensor.address:02X}")
            print("A0=6S_1、A1=6S_2、A2=2S_1。A2は基板の導通確認が必要です")
            print("Ctrl+Cで終了します")
            while True:
                values = sensor.read_battery_channels()
                labels = ("6S_1", "6S_2", "2S_1")
                print(
                    " | ".join(
                        f"A{value.channel}/{labels[value.channel]}: "
                        f"raw={value.raw_count:+5d}, "
                        f"ADC={value.adc_voltage_v:.4f} V, "
                        f"Battery={value.battery_voltage_v:.3f} V"
                        for value in values
                    ),
                    flush=True,
                )
                time.sleep(args.interval)
    except KeyboardInterrupt:
        print("\nADS1015 test finished")
        return 0
    except (OSError, RuntimeError, TimeoutError, ValueError) as exc:
        print(f"ADS1015 error: {exc}")
        return 1


if __name__ == "__main__":
    raise SystemExit(main())

