#!/usr/bin/env python3
"""Record VESC USB telemetry as CSV on a mounted USB memory device."""

from __future__ import annotations

import argparse
import csv
import getpass
import math
import os
import re
import sys
import time
from datetime import datetime
from pathlib import Path
from typing import Any

PROJECT_ROOT = Path(__file__).resolve().parents[3]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from config import MOTOR_POLE_PAIRS as DEFAULT_MOTOR_POLE_PAIRS  # noqa: E402

try:
    from .vesc_usb import VescUsb, list_serial_ports
except ImportError:
    # Support direct execution: python3 log_vesc_usb.py
    from vesc_usb import VescUsb, list_serial_ports


# ---------------------------------------------------------------------------
# User-adjustable defaults
# ---------------------------------------------------------------------------

# Number of telemetry samples written per second.
DEFAULT_LOG_RATE_HZ = 20.0

# Force buffered CSV data to the USB memory at this interval.
SYNC_INTERVAL_SECONDS = 5.0

# VESC IMU fields: roll, pitch, yaw and three gyro axes.
IMU_MASK = 0x01C7

# ---------------------------------------------------------------------------


CSV_HEADER = [
    "timestamp",
    "elapsed_s",
    "voltage_in_v",
    "current_in_a",
    "current_motor_a",
    "duty_now_ratio",
    "duty_now_percent",
    "erpm",
    "motor_mechanical_rpm",
    "motor_revolutions_signed",
    "motor_revolutions_abs",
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
    "read_error",
]


def rad_to_deg(value: float | None) -> float | None:
    """Convert radians to degrees while preserving missing values."""

    if value is None:
        return None
    return value * 180.0 / math.pi


def get_value(obj: Any, name: str) -> Any:
    """Read an attribute from an optional telemetry object."""

    if obj is None:
        return None
    return getattr(obj, name, None)


def tachometer_revolutions(
    tachometer: int | None,
    start_tachometer: int | None,
    motor_pole_pairs: float,
) -> float | None:
    """Convert VESC 60-degree electrical tachometer steps to motor turns."""

    if tachometer is None or start_tachometer is None:
        return None
    return (tachometer - start_tachometer) / (6.0 * motor_pole_pairs)


def sanitize_suffix(text: str) -> str:
    """Convert a terminal-entered note into a safe filename suffix."""

    suffix = re.sub(r"[^\w.-]+", "_", text.strip(), flags=re.UNICODE)
    return suffix.strip("._")[:60]


def mounted_usb_candidates() -> list[Path]:
    """Return mounted directories normally used for removable USB media."""

    user = getpass.getuser()
    roots = [
        Path("/media") / user,
        Path("/run/media") / user,
        Path("/mnt"),
    ]

    candidates: list[Path] = []
    for root in roots:
        if not root.is_dir():
            continue
        for path in sorted(root.iterdir()):
            if path.is_dir() and os.path.ismount(path):
                resolved = path.resolve()
                if resolved not in candidates:
                    candidates.append(resolved)
    return candidates


def select_usb_root(requested: str | None) -> Path:
    """Use the requested mount path or interactively choose a detected one."""

    if requested:
        root = Path(requested).expanduser().resolve()
        if not root.is_dir():
            raise FileNotFoundError(f"USB memory path does not exist: {root}")
        return root

    candidates = mounted_usb_candidates()
    if not candidates:
        raise RuntimeError(
            "Mounted USB memory was not found under /media, /run/media, or /mnt. "
            "Specify it with --usb-root /media/select/DRIVE_NAME"
        )
    if len(candidates) == 1:
        return candidates[0]

    print("Multiple removable-media mount points were found:")
    for index, path in enumerate(candidates, start=1):
        print(f"  {index}: {path}")

    selected = input("Select USB memory number: ").strip()
    try:
        return candidates[int(selected) - 1]
    except (ValueError, IndexError) as exc:
        raise RuntimeError("Invalid USB memory selection") from exc


def unique_log_path(log_directory: Path, suffix: str) -> Path:
    """Create a timestamped path without overwriting an existing log."""

    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    stem = f"log_{timestamp}"
    if suffix:
        stem += f"_{suffix}"

    path = log_directory / f"{stem}.csv"
    counter = 2
    while path.exists():
        path = log_directory / f"{stem}_{counter}.csv"
        counter += 1
    return path


def telemetry_row(
    timestamp: str,
    elapsed_s: float,
    values: Any,
    imu: Any,
    motor_pole_pairs: float,
    read_error: str = "",
    tachometer_start: int | None = None,
    tachometer_abs_start: int | None = None,
) -> list[Any]:
    """Build one CSV telemetry row."""

    duty_ratio = get_value(values, "duty_now")
    duty_percent = duty_ratio * 100.0 if duty_ratio is not None else None

    erpm = get_value(values, "erpm")
    mechanical_rpm = (
        erpm / motor_pole_pairs
        if erpm is not None and motor_pole_pairs > 0
        else None
    )

    tachometer = get_value(values, "tachometer")
    tachometer_abs = get_value(values, "tachometer_abs")
    motor_revolutions_signed = tachometer_revolutions(
        tachometer,
        tachometer_start,
        motor_pole_pairs,
    )
    motor_revolutions_abs = tachometer_revolutions(
        tachometer_abs,
        tachometer_abs_start,
        motor_pole_pairs,
    )

    roll_rad = get_value(imu, "roll_rad")
    pitch_rad = get_value(imu, "pitch_rad")
    yaw_rad = get_value(imu, "yaw_rad")
    gyro_x = get_value(imu, "gyro_x_rad_s")
    gyro_y = get_value(imu, "gyro_y_rad_s")
    gyro_z = get_value(imu, "gyro_z_rad_s")

    return [
        timestamp,
        f"{elapsed_s:.6f}",
        get_value(values, "voltage_in_v"),
        get_value(values, "current_in_a"),
        get_value(values, "current_motor_a"),
        duty_ratio,
        duty_percent,
        erpm,
        mechanical_rpm,
        motor_revolutions_signed,
        motor_revolutions_abs,
        get_value(values, "temp_fet_c"),
        get_value(values, "temp_motor_c"),
        get_value(values, "fault_code"),
        get_value(values, "fault_name"),
        tachometer,
        tachometer_abs,
        roll_rad,
        pitch_rad,
        yaw_rad,
        rad_to_deg(roll_rad),
        rad_to_deg(pitch_rad),
        rad_to_deg(yaw_rad),
        gyro_x,
        gyro_y,
        gyro_z,
        rad_to_deg(gyro_x),
        rad_to_deg(gyro_y),
        rad_to_deg(gyro_z),
        read_error,
    ]


def fmt(value: float | None, digits: int = 2) -> str:
    """Format an optional telemetry value for terminal status output."""

    if value is None:
        return "N/A"
    return f"{value:.{digits}f}"


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Record VESC USB telemetry to a CSV file on USB memory"
    )
    parser.add_argument(
        "--usb-root",
        default=None,
        help="mounted USB memory path; automatically detected when omitted",
    )
    parser.add_argument(
        "--suffix",
        default=None,
        help="optional filename note; prompted for when omitted",
    )
    parser.add_argument(
        "--port",
        default="auto",
        help="VESC port, for example auto, /dev/ttyACM0, or /dev/serial/by-id/...",
    )
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--hz", type=float, default=DEFAULT_LOG_RATE_HZ)
    parser.add_argument("--timeout", type=float, default=0.3)
    parser.add_argument(
        "--motor-pole-pairs",
        type=float,
        default=DEFAULT_MOTOR_POLE_PAIRS,
    )
    parser.add_argument(
        "--no-imu",
        action="store_true",
        help="record motor telemetry without requesting VESC IMU data",
    )
    parser.add_argument(
        "--list-ports",
        action="store_true",
        help="list serial ports and exit",
    )
    return parser


def main() -> int:
    args = build_parser().parse_args()

    if args.list_ports:
        ports = list_serial_ports()
        if ports:
            for line in ports:
                print(line)
        else:
            print("No serial ports found")
        return 0

    if args.hz <= 0:
        raise ValueError("--hz must be positive")
    if args.motor_pole_pairs <= 0:
        raise ValueError("--motor-pole-pairs must be positive")

    usb_root = select_usb_root(args.usb_root)
    log_directory = usb_root / "log"
    log_directory.mkdir(parents=True, exist_ok=True)

    if args.suffix is None:
        entered_suffix = input(
            "Filename note (optional, press Enter for none): "
        )
    else:
        entered_suffix = args.suffix
    suffix = sanitize_suffix(entered_suffix)
    log_path = unique_log_path(log_directory, suffix)

    sample_period = 1.0 / args.hz
    start_time = time.monotonic()
    next_sample = start_time
    next_status = start_time
    last_sync = start_time
    imu_warning_shown = False
    tachometer_start = None
    tachometer_abs_start = None

    with log_path.open("x", newline="", encoding="utf-8-sig") as csv_file:
        writer = csv.writer(csv_file)
        writer.writerow(CSV_HEADER)
        csv_file.flush()
        os.fsync(csv_file.fileno())

        with VescUsb(
            port=args.port,
            baudrate=args.baud,
            timeout=args.timeout,
        ) as vesc:
            print("VESC telemetry logging started")
            print(f"VESC port : {vesc.port}")
            print(f"Log rate  : {args.hz:g} Hz")
            print(f"CSV file  : {log_path}")
            print("Press Ctrl+C to stop safely before removing the USB memory")

            try:
                while True:
                    now_monotonic = time.monotonic()
                    elapsed_s = now_monotonic - start_time
                    timestamp = datetime.now().astimezone().isoformat(
                        timespec="milliseconds"
                    )

                    values = None
                    imu = None
                    read_error = ""

                    try:
                        values = vesc.get_values()
                        if tachometer_start is None:
                            tachometer_start = values.tachometer
                        if tachometer_abs_start is None:
                            tachometer_abs_start = values.tachometer_abs
                        if not args.no_imu:
                            try:
                                imu = vesc.get_imu_data(IMU_MASK)
                            except (TimeoutError, ValueError, OSError) as exc:
                                if not imu_warning_shown:
                                    print(
                                        "IMU read failed; motor telemetry will "
                                        f"continue: {exc}"
                                    )
                                    imu_warning_shown = True
                    except (TimeoutError, ValueError, OSError) as exc:
                        read_error = str(exc)
                        print(f"VESC read error: {exc}")

                    writer.writerow(
                        telemetry_row(
                            timestamp,
                            elapsed_s,
                            values,
                            imu,
                            args.motor_pole_pairs,
                            read_error,
                            tachometer_start=tachometer_start,
                            tachometer_abs_start=tachometer_abs_start,
                        )
                    )
                    csv_file.flush()

                    if now_monotonic - last_sync >= SYNC_INTERVAL_SECONDS:
                        os.fsync(csv_file.fileno())
                        last_sync = now_monotonic

                    if values is not None and now_monotonic >= next_status:
                        duty_ratio = get_value(values, "duty_now")
                        duty_percent = (
                            duty_ratio * 100.0
                            if duty_ratio is not None
                            else None
                        )
                        erpm = get_value(values, "erpm")
                        mechanical_rpm = (
                            erpm / args.motor_pole_pairs
                            if erpm is not None
                            else None
                        )
                        motor_revolutions = tachometer_revolutions(
                            get_value(values, "tachometer"),
                            tachometer_start,
                            args.motor_pole_pairs,
                        )
                        print(
                            f"{elapsed_s:8.1f} s | "
                            f"Vin={fmt(get_value(values, 'voltage_in_v'))} V | "
                            f"Iin={fmt(get_value(values, 'current_in_a'))} A | "
                            f"Duty={fmt(duty_percent, 1)} % | "
                            f"RPM={fmt(mechanical_rpm, 0)} | "
                            f"RunRev={fmt(motor_revolutions, 2)} | "
                            f"Fault={get_value(values, 'fault_name')}"
                        )
                        next_status = now_monotonic + 1.0

                    next_sample += sample_period
                    sleep_time = next_sample - time.monotonic()
                    if sleep_time > 0:
                        time.sleep(sleep_time)
                    else:
                        next_sample = time.monotonic()

            except KeyboardInterrupt:
                print("\nStopping telemetry logging")
            finally:
                csv_file.flush()
                os.fsync(csv_file.fileno())

    print(f"CSV saved: {log_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
