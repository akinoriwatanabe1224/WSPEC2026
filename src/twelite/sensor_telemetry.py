"""BNO055、BME280、ADS1015の値をTWELITEで送信する単体テスト。"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[2]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from config import TWELITE_BAUDRATE, TWELITE_MAX_PAYLOAD_BYTES, TWELITE_SERIAL_PORT
from src.sensors.ads1015 import Ads1015, Ads1015ChannelReading
from src.sensors.bme280 import Bme280, Bme280Reading
from src.sensors.bno055 import Bno055, Bno055Reading
from src.twelite.twelite_uart import APP_UART, TweliteUart


# 調整頻度が高い送信設定。TWELITEは1メッセージ80 byte以内。
TELEMETRY_INTERVAL_SECONDS = 1.0
PACKET_GAP_SECONDS = 0.05
SEA_LEVEL_PRESSURE_HPA = 1013.25
SEQUENCE_MODULUS = 1_000_000


def _check_message(message: str) -> str:
    byte_count = len(message.encode("utf-8"))
    if byte_count > TWELITE_MAX_PAYLOAD_BYTES:
        raise ValueError(
            f"テレメトリが{TWELITE_MAX_PAYLOAD_BYTES} byteを超えました: "
            f"{byte_count} byte: {message}"
        )
    return message


def build_telemetry_messages(
    sequence: int,
    imu: Bno055Reading,
    environment: Bme280Reading,
    batteries: tuple[Ads1015ChannelReading, ...],
) -> tuple[str, ...]:
    """同じ連番を持つ5個の人間可読テレメトリを生成する。"""
    if len(batteries) < 3:
        raise ValueError("ADS1015はA0、A1、A2の3チャンネルが必要です")

    seq = sequence % SEQUENCE_MODULUS
    heading, roll, pitch = imu.euler_deg
    accel_x, accel_y, accel_z = imu.acceleration_m_s2
    gyro_x, gyro_y, gyro_z = imu.gyroscope_deg_s
    mag_x, mag_y, mag_z = imu.magnetic_field_ut
    sys_cal, gyr_cal, acc_cal, mag_cal = imu.calibration

    messages = (
        # I: 姿勢角[deg]、校正SYS/GYR/ACC/MAG、状態、エラー
        f"I,{seq:06d},E,{heading:.2f},{roll:.2f},{pitch:.2f},"
        f"C,{sys_cal}{gyr_cal}{acc_cal}{mag_cal},"
        f"S,{imu.system_status},X,{imu.system_error}",
        # A: 加速度[m/s^2]と角速度[deg/s]
        f"A,{seq:06d},{accel_x:.2f},{accel_y:.2f},{accel_z:.2f},"
        f"G,{gyro_x:.2f},{gyro_y:.2f},{gyro_z:.2f}",
        # M: 地磁気[uT]
        f"M,{seq:06d},{mag_x:.2f},{mag_y:.2f},{mag_z:.2f}",
        # B: 温度[C]、気圧[hPa]、湿度[%]、換算高度[m]
        f"B,{seq:06d},T,{environment.temperature_c:.2f},"
        f"P,{environment.pressure_pa / 100.0:.2f},"
        f"H,{environment.humidity_percent:.2f},Z,{environment.altitude_m:.2f}",
        # V: ADS1015 A0/A1/A2の分圧補正後電圧[V]
        f"V,{seq:06d},{batteries[0].battery_voltage_v:.3f},"
        f"{batteries[1].battery_voltage_v:.3f},"
        f"{batteries[2].battery_voltage_v:.3f}",
    )
    return tuple(_check_message(message) for message in messages)


def _discard_uart_responses(twelite: TweliteUart, duration: float = 0.1) -> None:
    """送信完了応答を読み捨て、TWELITEのUART出力バッファを空ける。"""
    deadline = time.monotonic() + duration
    while time.monotonic() < deadline:
        twelite.read_available()


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="I2Cセンサー値をTWELITE App_Uartで連続送信する"
    )
    parser.add_argument("--port", default=TWELITE_SERIAL_PORT)
    parser.add_argument("--baud", type=int, default=TWELITE_BAUDRATE)
    parser.add_argument("--interval", type=float, default=TELEMETRY_INTERVAL_SECONDS)
    parser.add_argument("--packet-gap", type=float, default=PACKET_GAP_SECONDS)
    parser.add_argument("--sea-level-hpa", type=float, default=SEA_LEVEL_PRESSURE_HPA)
    parser.add_argument(
        "--count",
        type=int,
        default=0,
        help="送信周期数。0ならCtrl+Cまで継続",
    )
    return parser


def main() -> int:
    args = build_parser().parse_args()
    if args.interval <= 0:
        raise SystemExit("--intervalは0より大きくしてください")
    if args.packet_gap < 0:
        raise SystemExit("--packet-gapは0以上にしてください")
    if args.count < 0:
        raise SystemExit("--countは0以上にしてください")

    try:
        with (
            Bno055() as bno055,
            Bme280() as bme280,
            Ads1015() as ads1015,
            TweliteUart(
                port=args.port,
                baudrate=args.baud,
                firmware=APP_UART,
            ) as twelite,
        ):
            print("Sensor telemetry started")
            print(f"TWELITE: {args.port} / {args.baud} bps / App_Uart")
            print(
                f"Rate: {1.0 / args.interval:.2f} Hz | "
                f"5 packets/cycle | gap={args.packet_gap:.3f} s"
            )
            print("I=姿勢 A=加速度/角速度 M=地磁気 B=環境 V=バッテリー")
            print("Ctrl+Cで終了します")

            sequence = 0
            next_cycle = time.monotonic()
            while args.count == 0 or sequence < args.count:
                imu = bno055.read()
                environment = bme280.read(args.sea_level_hpa)
                batteries = ads1015.read_battery_channels()
                messages = build_telemetry_messages(
                    sequence,
                    imu,
                    environment,
                    batteries,
                )

                for message in messages:
                    twelite.send(message)
                    print(f"[TX] {message}", flush=True)
                    if args.packet_gap:
                        time.sleep(args.packet_gap)
                _discard_uart_responses(twelite)

                sequence += 1
                next_cycle += args.interval
                sleep_seconds = next_cycle - time.monotonic()
                if sleep_seconds > 0:
                    time.sleep(sleep_seconds)
                else:
                    # 読取りや送信が周期を超えた場合は、遅れを次周期へ持ち越さない。
                    next_cycle = time.monotonic()
        print("Sensor telemetry finished")
        return 0
    except KeyboardInterrupt:
        print("\nSensor telemetry finished")
        return 0
    except (OSError, RuntimeError, TimeoutError, ValueError) as exc:
        print(f"Sensor telemetry error: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
