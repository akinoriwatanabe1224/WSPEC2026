"""AE-BNO055-BOの九軸・姿勢データをI2Cで確認する。"""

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

from config import BNO055_I2C_ADDRESS, SENSOR_I2C_BUS
from src.sensors.i2c_common import open_smbus, signed_8, signed_16_le


@dataclass(frozen=True)
class Bno055Reading:
    acceleration_m_s2: tuple[float, float, float]
    magnetic_field_ut: tuple[float, float, float]
    gyroscope_deg_s: tuple[float, float, float]
    euler_deg: tuple[float, float, float]
    quaternion: tuple[float, float, float, float]
    linear_acceleration_m_s2: tuple[float, float, float]
    gravity_m_s2: tuple[float, float, float]
    temperature_c: int
    calibration: tuple[int, int, int, int]
    system_status: int
    system_error: int


class Bno055:
    """BNO055をNDOFモードで読み取る最小ドライバー。"""

    CHIP_ID = 0xA0
    CHIP_ID_REGISTER = 0x00
    PAGE_ID_REGISTER = 0x07
    ACCEL_DATA_REGISTER = 0x08
    MAG_DATA_REGISTER = 0x0E
    GYRO_DATA_REGISTER = 0x14
    EULER_DATA_REGISTER = 0x1A
    QUATERNION_DATA_REGISTER = 0x20
    LINEAR_ACCEL_DATA_REGISTER = 0x28
    GRAVITY_DATA_REGISTER = 0x2E
    TEMPERATURE_REGISTER = 0x34
    CALIBRATION_REGISTER = 0x35
    UNIT_SELECTION_REGISTER = 0x3B
    OPERATION_MODE_REGISTER = 0x3D
    POWER_MODE_REGISTER = 0x3E
    SYSTEM_TRIGGER_REGISTER = 0x3F
    SYSTEM_STATUS_REGISTER = 0x39
    SYSTEM_ERROR_REGISTER = 0x3A

    CONFIG_MODE = 0x00
    NDOF_MODE = 0x0C
    NORMAL_POWER_MODE = 0x00

    def __init__(
        self,
        bus_number: int = SENSOR_I2C_BUS,
        address: int | None = BNO055_I2C_ADDRESS,
        bus: Any | None = None,
    ) -> None:
        self._owns_bus = bus is None
        self.bus = open_smbus(bus_number) if bus is None else bus
        try:
            self.address = self._detect_address(address)
            self._initialize()
        except BaseException:
            self.close()
            raise

    def _detect_address(self, requested: int | None) -> int:
        candidates = (requested,) if requested is not None else (0x28, 0x29)
        for address in candidates:
            try:
                chip_id = self.bus.read_byte_data(address, self.CHIP_ID_REGISTER)
            except OSError:
                continue
            if chip_id == self.CHIP_ID:
                return address
        addresses = ", ".join(f"0x{x:02X}" for x in candidates)
        raise RuntimeError(f"BNO055が見つかりません: 候補={addresses}")

    def _initialize(self) -> None:
        self.bus.write_byte_data(
            self.address,
            self.OPERATION_MODE_REGISTER,
            self.CONFIG_MODE,
        )
        time.sleep(0.03)
        self.bus.write_byte_data(self.address, self.PAGE_ID_REGISTER, 0x00)
        self.bus.write_byte_data(
            self.address,
            self.POWER_MODE_REGISTER,
            self.NORMAL_POWER_MODE,
        )
        # m/s^2、deg/s、degree、摂氏を選択する。
        self.bus.write_byte_data(self.address, self.UNIT_SELECTION_REGISTER, 0x00)
        # AE-BNO055-BOに実装された外部32.768 kHz水晶を使用する。
        self.bus.write_byte_data(self.address, self.SYSTEM_TRIGGER_REGISTER, 0x80)
        time.sleep(0.01)
        self.bus.write_byte_data(
            self.address,
            self.OPERATION_MODE_REGISTER,
            self.NDOF_MODE,
        )
        time.sleep(0.02)

    def _read_vector(self, register: int, count: int, scale: float) -> tuple[float, ...]:
        data = self.bus.read_i2c_block_data(self.address, register, count * 2)
        return tuple(signed_16_le(data, index * 2) / scale for index in range(count))

    @staticmethod
    def decode_calibration(value: int) -> tuple[int, int, int, int]:
        """SYS、GYR、ACC、MAGの各校正レベル（0～3）を返す。"""

        return (
            (value >> 6) & 0x03,
            (value >> 4) & 0x03,
            (value >> 2) & 0x03,
            value & 0x03,
        )

    def read(self) -> Bno055Reading:
        calibration = self.decode_calibration(
            self.bus.read_byte_data(self.address, self.CALIBRATION_REGISTER)
        )
        return Bno055Reading(
            acceleration_m_s2=self._read_vector(self.ACCEL_DATA_REGISTER, 3, 100.0),
            magnetic_field_ut=self._read_vector(self.MAG_DATA_REGISTER, 3, 16.0),
            gyroscope_deg_s=self._read_vector(self.GYRO_DATA_REGISTER, 3, 16.0),
            euler_deg=self._read_vector(self.EULER_DATA_REGISTER, 3, 16.0),
            quaternion=self._read_vector(self.QUATERNION_DATA_REGISTER, 4, 16384.0),
            linear_acceleration_m_s2=self._read_vector(
                self.LINEAR_ACCEL_DATA_REGISTER,
                3,
                100.0,
            ),
            gravity_m_s2=self._read_vector(self.GRAVITY_DATA_REGISTER, 3, 100.0),
            temperature_c=signed_8(
                self.bus.read_byte_data(self.address, self.TEMPERATURE_REGISTER)
            ),
            calibration=calibration,
            system_status=self.bus.read_byte_data(
                self.address,
                self.SYSTEM_STATUS_REGISTER,
            ),
            system_error=self.bus.read_byte_data(
                self.address,
                self.SYSTEM_ERROR_REGISTER,
            ),
        )

    def close(self) -> None:
        if self._owns_bus and self.bus is not None:
            self.bus.close()
            self.bus = None

    def __enter__(self) -> "Bno055":
        return self

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        self.close()


def vector_text(values: tuple[float, ...], digits: int = 2) -> str:
    return "(" + ", ".join(f"{x:+.{digits}f}" for x in values) + ")"


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="BNO055九軸センサー単体テスト")
    parser.add_argument("--bus", type=int, default=SENSOR_I2C_BUS)
    parser.add_argument(
        "--address",
        type=lambda text: int(text, 0),
        default=BNO055_I2C_ADDRESS,
        help="I2Cアドレス。通常は0x28",
    )
    parser.add_argument("--interval", type=float, default=1.0)
    return parser


def main() -> int:
    args = build_parser().parse_args()
    if args.interval <= 0:
        raise SystemExit("--intervalは0より大きくしてください")

    try:
        with Bno055(args.bus, args.address) as sensor:
            print(f"BNO055 initialized: bus={args.bus}, address=0x{sensor.address:02X}")
            print("校正はSYS/GYR/ACC/MAGがすべて3で完了です。Ctrl+Cで終了します")
            while True:
                value = sensor.read()
                sys_cal, gyr_cal, acc_cal, mag_cal = value.calibration
                print(
                    f"Euler(H,R,P)={vector_text(value.euler_deg)} deg | "
                    f"Accel={vector_text(value.acceleration_m_s2)} m/s^2 | "
                    f"Gyro={vector_text(value.gyroscope_deg_s)} deg/s | "
                    f"Mag={vector_text(value.magnetic_field_ut)} uT | "
                    f"Temp={value.temperature_c:+d} C | "
                    f"Cal={sys_cal}/{gyr_cal}/{acc_cal}/{mag_cal} | "
                    f"Status=0x{value.system_status:02X} Error=0x{value.system_error:02X}",
                    flush=True,
                )
                time.sleep(args.interval)
    except KeyboardInterrupt:
        print("\nBNO055 test finished")
        return 0
    except (OSError, RuntimeError) as exc:
        print(f"BNO055 error: {exc}")
        return 1


if __name__ == "__main__":
    raise SystemExit(main())

