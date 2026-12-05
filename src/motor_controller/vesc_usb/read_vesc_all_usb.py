#!/usr/bin/env python3
import argparse
import csv
import math
import sys
import time
from datetime import datetime
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[3]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from config import MOTOR_POLE_PAIRS  # noqa: E402

from vesc_usb import VescUsb, list_serial_ports


def fmt(x, digits=2):
    if x is None:
        return "N/A"
    return f"{x:.{digits}f}"


def rad_to_deg(x):
    if x is None:
        return None
    return x * 180.0 / math.pi


def main():
    parser = argparse.ArgumentParser(
        description="Read VESC voltage, current, RPM and IMU data via USB CDC serial"
    )

    parser.add_argument("--port", default="auto", help="例: auto, /dev/serial/by-id/..., /dev/ttyACM0")
    parser.add_argument("--baud", type=int, default=115200, help="USB CDCでは実質重要でないがpyserial用に指定")
    parser.add_argument("--hz", type=float, default=20.0)
    parser.add_argument("--timeout", type=float, default=0.3)
    parser.add_argument("--list-ports", action="store_true", help="接続されているシリアルポート一覧を表示して終了")

    parser.add_argument(
        "--motor-pole-pairs",
        type=float,
        default=MOTOR_POLE_PAIRS,
    )

    parser.add_argument("--csv", default="")

    args = parser.parse_args()

    if args.list_ports:
        ports = list_serial_ports()
        if not ports:
            print("No serial ports found")
        else:
            for line in ports:
                print(line)
        return

    # roll, pitch, yaw + gyro_x, gyro_y, gyro_z
    IMU_MASK = 0x01C7

    csv_file = None
    writer = None

    if args.csv:
        csv_file = open(args.csv, "w", newline="")
        writer = csv.writer(csv_file)

        writer.writerow([
            "time",
            "voltage_in_v",
            "current_in_a",
            "current_motor_a",
            "duty_now_ratio",
            "duty_now_percent",
            "erpm",
            "motor_mechanical_rpm",
            "temp_fet_c",
            "temp_motor_c",
            "fault_code",
            "fault_name",
            "tachometer",
            "tachometer_abs",
            "roll_rad",
            "pitch_rad",
            "yaw_rad",
            "roll_deg",
            "pitch_deg",
            "yaw_deg",
            "gyro_x_rad_s",
            "gyro_y_rad_s",
            "gyro_z_rad_s",
            "gyro_x_deg_s",
            "gyro_y_deg_s",
            "gyro_z_deg_s",
        ])

    dt_sleep = 1.0 / args.hz

    with VescUsb(
        port=args.port,
        baudrate=args.baud,
        timeout=args.timeout,
    ) as vesc:

        print("Start reading VESC data")
        print(f"USB port  : {vesc.port}")
        print(f"Baudrate  : {args.baud}")
        print(f"Rate      : {args.hz} Hz")
        print(f"Pole pairs: {args.motor_pole_pairs}")
        print("Ctrl+C to stop")

        try:
            while True:
                now_text = datetime.now().isoformat(timespec="milliseconds")

                values = vesc.get_values()
                imu = vesc.get_imu_data(IMU_MASK)

                motor_mechanical_rpm = None
                if values.erpm is not None and args.motor_pole_pairs > 0:
                    motor_mechanical_rpm = values.erpm / args.motor_pole_pairs

                duty_percent = None
                if values.duty_now is not None:
                    duty_percent = values.duty_now * 100.0

                roll_deg = rad_to_deg(imu.roll_rad)
                pitch_deg = rad_to_deg(imu.pitch_rad)
                yaw_deg = rad_to_deg(imu.yaw_rad)

                gyro_x_deg_s = rad_to_deg(imu.gyro_x_rad_s)
                gyro_y_deg_s = rad_to_deg(imu.gyro_y_rad_s)
                gyro_z_deg_s = rad_to_deg(imu.gyro_z_rad_s)

                print(
                    f"{now_text} | "
                    f"Vin={fmt(values.voltage_in_v)} V | "
                    f"Iin={fmt(values.current_in_a)} A | "
                    f"Imotor={fmt(values.current_motor_a)} A | "
                    f"Duty={fmt(duty_percent, 1)} % | "
                    f"ERPM={fmt(values.erpm, 0)} | "
                    f"MechRPM={fmt(motor_mechanical_rpm, 0)} | "
                    f"FET={fmt(values.temp_fet_c)} °C | "
                    f"Motor={fmt(values.temp_motor_c)} °C | "
                    f"Roll={fmt(roll_deg, 1)} deg | "
                    f"Pitch={fmt(pitch_deg, 1)} deg | "
                    f"Yaw={fmt(yaw_deg, 1)} deg | "
                    f"Gyro=({fmt(imu.gyro_x_rad_s, 3)}, "
                    f"{fmt(imu.gyro_y_rad_s, 3)}, "
                    f"{fmt(imu.gyro_z_rad_s, 3)}) rad/s | "
                    f"Fault={values.fault_name}"
                )

                if writer is not None:
                    writer.writerow([
                        now_text,
                        values.voltage_in_v,
                        values.current_in_a,
                        values.current_motor_a,
                        values.duty_now,
                        duty_percent,
                        values.erpm,
                        motor_mechanical_rpm,
                        values.temp_fet_c,
                        values.temp_motor_c,
                        values.fault_code,
                        values.fault_name,
                        values.tachometer,
                        values.tachometer_abs,
                        imu.roll_rad,
                        imu.pitch_rad,
                        imu.yaw_rad,
                        roll_deg,
                        pitch_deg,
                        yaw_deg,
                        imu.gyro_x_rad_s,
                        imu.gyro_y_rad_s,
                        imu.gyro_z_rad_s,
                        gyro_x_deg_s,
                        gyro_y_deg_s,
                        gyro_z_deg_s,
                    ])

                    csv_file.flush()

                time.sleep(dt_sleep)

        except KeyboardInterrupt:
            print("\nStopped")

        finally:
            if csv_file is not None:
                csv_file.close()


if __name__ == "__main__":
    main()
