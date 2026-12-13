#!/usr/bin/env python3
"""SELECT4 integrated safety monitoring and telemetry logging program.

Normal motor operation remains controlled by the VESC PPM input. This program
monitors the emergency stop and both bumpers, drives the mechanical brake
servo, drives the VESC ADC2 kill input, reads the Counter Click encoder, and
records VESC telemetry to CSV on USB memory.

Any safety input latches the stopped state. Restart this program only after
checking the machine and clearing the cause; the latch does not reset
automatically when a bumper is released.
"""

from __future__ import annotations

import argparse
import csv
import os
import time
from contextlib import ExitStack
from datetime import datetime

from gpiozero import AngularServo, Button, DigitalInputDevice, DigitalOutputDevice

from config import (
    BACK_BUMPER_GPIO,
    BRAKE_APPLIED_ANGLE_DEGREES,
    BRAKE_RELEASED_ANGLE_DEGREES,
    BRAKE_SERVO_MOVE_SECONDS,
    BUMPER_BOUNCE_SECONDS,
    BUMPER_CONFIRM_SECONDS,
    BUMPER_PULL_UP,
    BUMPER_STARTUP_DELAY_SECONDS,
    EMERGENCY_ACTIVE_STATE,
    EMERGENCY_BOUNCE_SECONDS,
    EMERGENCY_GPIO,
    EMERGENCY_READY_SETTLE_SECONDS,
    ENCODER_PPR,
    ENCODER_QUADRATURE,
    FRONT_BUMPER_GPIO,
    MOTOR_POLE_PAIRS,
    SERVO_GPIO,
    SERVO_MAX_ANGLE_DEGREES,
    SERVO_MAX_PULSE_WIDTH_SECONDS,
    SERVO_MIN_ANGLE_DEGREES,
    SERVO_MIN_PULSE_WIDTH_SECONDS,
    VESC_KILL_ACTIVE_HIGH,
    VESC_KILL_GPIO,
)
from src.encoder.encoder import Encoder
from src.gpio_factory import configure_gpiozero_for_pigpio
from src.motor_controller.vesc_usb.log_vesc_usb import (
    CSV_HEADER,
    IMU_MASK,
    fmt,
    get_value,
    sanitize_suffix,
    select_usb_root,
    tachometer_revolutions,
    telemetry_row,
    unique_log_path,
)
from src.motor_controller.vesc_usb.vesc_usb import VescUsb, list_serial_ports


# ---------------------------------------------------------------------------
# Main運転・記録パラメーター（機体固有値はconfig.py）
# ---------------------------------------------------------------------------

# GPIO、モーター、エンコーダー、ブレーキなどの機体固有値はconfig.py。

# Main loop / CSV rate and forced USB-memory sync interval.
MAIN_LOOP_RATE_HZ = 20.0
USB_SYNC_INTERVAL_SECONDS = 5.0

# VESCはUSBシリアル、ログは別のUSBメモリとして個別に自動検出する。
DEFAULT_VESC_SERIAL_PORT = "auto"
DEFAULT_USB_MEMORY_ROOT = None

# ---------------------------------------------------------------------------


MAIN_CSV_HEADER = CSV_HEADER[:-1] + [
    "encoder_count",
    "encoder_run_revolutions",
    "encoder_rpm",
    "front_bumper_active",
    "back_bumper_active",
    "emergency_active",
    "safety_latched",
    "safety_reason",
    "brake_angle_degrees",
    "vesc_kill_active",
    "event",
    CSV_HEADER[-1],
]


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="SELECT4 safety monitor and VESC/encoder CSV logger"
    )
    parser.add_argument(
        "--usb-root",
        default=DEFAULT_USB_MEMORY_ROOT,
        help="mounted USB memory path; automatically detected when omitted",
    )
    parser.add_argument(
        "--suffix",
        default=None,
        help="optional log filename note; prompted for when omitted",
    )
    parser.add_argument(
        "--port",
        default=DEFAULT_VESC_SERIAL_PORT,
        help="VESC USB serial port",
    )
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--timeout", type=float, default=0.3)
    parser.add_argument("--hz", type=float, default=MAIN_LOOP_RATE_HZ)
    parser.add_argument(
        "--no-imu",
        action="store_true",
        help="do not request VESC IMU telemetry",
    )
    parser.add_argument(
        "--no-encoder",
        action="store_true",
        help="run without the Counter Click encoder for bench testing",
    )
    parser.add_argument(
        "--list-ports",
        action="store_true",
        help="list serial ports and exit",
    )
    return parser


class BumperHoldFilter:
    """HIGHが指定時間連続したバンパーだけを有効にする。"""

    def __init__(self, confirm_seconds: float) -> None:
        self.confirm_seconds = confirm_seconds
        self._front_started_at: float | None = None
        self._back_started_at: float | None = None

    def confirmed_reasons(
        self,
        front_pressed: bool,
        back_pressed: bool,
        now: float | None = None,
    ) -> list[str]:
        """継続時間を更新し、確認済みのバンパー名を返す。"""

        current_time = time.monotonic() if now is None else now
        reasons: list[str] = []

        if front_pressed:
            if self._front_started_at is None:
                self._front_started_at = current_time
            if current_time - self._front_started_at >= self.confirm_seconds:
                reasons.append("FRONT_BUMPER")
        else:
            self._front_started_at = None

        if back_pressed:
            if self._back_started_at is None:
                self._back_started_at = current_time
            if current_time - self._back_started_at >= self.confirm_seconds:
                reasons.append("BACK_BUMPER")
        else:
            self._back_started_at = None

        return reasons


def safety_inputs(
    front: Button,
    back: Button,
    emergency: DigitalInputDevice,
    kill_output: DigitalOutputDevice,
    bumper_filter: BumperHoldFilter,
) -> list[str]:
    """EMと、連続確認済みのバンパー入力名を返す。"""

    reasons: list[str] = []
    # GPIO20 LOW中はPC817もOFFになってGPIO12がLOWになるため、
    # Ready要求中（GPIO20 HIGH）だけGPIO12 LOWをEMとして扱う。
    if not bool(kill_output.value) and emergency.is_active:
        reasons.append("EMERGENCY")
    reasons.extend(
        bumper_filter.confirmed_reasons(
            front.is_pressed,
            back.is_pressed,
        )
    )
    return reasons


def wait_before_bumper_monitoring(
    emergency: DigitalInputDevice,
    kill_output: DigitalOutputDevice,
) -> list[str]:
    """Killとブレーキを維持し、バンパー監視開始まで待つ。"""

    print(
        f"Bumper monitoring starts after "
        f"{BUMPER_STARTUP_DELAY_SECONDS:.1f} seconds"
    )
    deadline = time.monotonic() + BUMPER_STARTUP_DELAY_SECONDS
    while time.monotonic() < deadline:
        if not bool(kill_output.value) and emergency.is_active:
            return ["EMERGENCY"]
        time.sleep(0.05)
    return []


def confirm_initial_bumper_state(
    front: Button,
    back: Button,
    emergency: DigitalInputDevice,
    kill_output: DigitalOutputDevice,
    bumper_filter: BumperHoldFilter,
) -> list[str]:
    """起動時にHIGHなら、Kill中のまま0.5秒の連続確認を行う。"""

    while True:
        reasons = safety_inputs(
            front,
            back,
            emergency,
            kill_output,
            bumper_filter,
        )
        if reasons:
            return reasons
        if not front.is_pressed and not back.is_pressed:
            return []
        time.sleep(0.02)


def apply_stop(kill_output: DigitalOutputDevice, servo: AngularServo) -> None:
    """Stop VESC commands first, then apply the mechanical brake."""

    kill_output.on()
    servo.angle = BRAKE_APPLIED_ANGLE_DEGREES


def request_ready(
    kill_output: DigitalOutputDevice,
    emergency: DigitalInputDevice,
) -> bool:
    """GPIO20をHIGHにし、PC817経由のReady成立を確認する。"""

    # active_high=Falseなのでoff()が物理GPIO20 HIGH（Ready要求）。
    kill_output.off()
    time.sleep(EMERGENCY_READY_SETTLE_SECONDS)
    if emergency.is_active:
        kill_output.on()
        return False
    return True


def release_for_operation(
    kill_output: DigitalOutputDevice,
    servo: AngularServo,
    emergency: DigitalInputDevice,
) -> bool:
    """PC817のReady成立を確認してから機械ブレーキを解除する。"""

    if not request_ready(kill_output, emergency):
        return False
    servo.angle = BRAKE_RELEASED_ANGLE_DEGREES
    time.sleep(BRAKE_SERVO_MOVE_SECONDS)
    return True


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
    if BUMPER_CONFIRM_SECONDS < 0:
        raise ValueError("BUMPER_CONFIRM_SECONDS must be zero or positive")

    sample_period = 1.0 / args.hz

    with ExitStack() as stack:
        # ソフトウェアPWMによるサーボのぴくつきを避けるためpigpioを使う。
        gpio_factory = configure_gpiozero_for_pigpio()
        stack.callback(gpio_factory.close)

        # Assert stop before opening USB, prompting for a filename, or starting
        # the encoder. This prevents PPM operation during initialization.
        kill_output = stack.enter_context(
            DigitalOutputDevice(
                VESC_KILL_GPIO,
                active_high=VESC_KILL_ACTIVE_HIGH,
                initial_value=True,
            )
        )
        servo = stack.enter_context(
            AngularServo(
                SERVO_GPIO,
                min_angle=SERVO_MIN_ANGLE_DEGREES,
                max_angle=SERVO_MAX_ANGLE_DEGREES,
                min_pulse_width=SERVO_MIN_PULSE_WIDTH_SECONDS,
                max_pulse_width=SERVO_MAX_PULSE_WIDTH_SECONDS,
                initial_angle=BRAKE_APPLIED_ANGLE_DEGREES,
            )
        )
        front = stack.enter_context(
            Button(
                FRONT_BUMPER_GPIO,
                pull_up=BUMPER_PULL_UP,
                bounce_time=BUMPER_BOUNCE_SECONDS,
            )
        )
        back = stack.enter_context(
            Button(
                BACK_BUMPER_GPIO,
                pull_up=BUMPER_PULL_UP,
                bounce_time=BUMPER_BOUNCE_SECONDS,
            )
        )
        emergency = stack.enter_context(
            DigitalInputDevice(
                EMERGENCY_GPIO,
                pull_up=None,
                active_state=EMERGENCY_ACTIVE_STATE,
                bounce_time=EMERGENCY_BOUNCE_SECONDS,
            )
        )

        usb_root = select_usb_root(args.usb_root)
        log_directory = usb_root / "log"
        log_directory.mkdir(parents=True, exist_ok=True)
        if args.suffix is None:
            entered_suffix = input(
                "Filename note (optional, press Enter for none): "
            )
        else:
            entered_suffix = args.suffix
        log_path = unique_log_path(
            log_directory,
            sanitize_suffix(entered_suffix),
        )

        encoder = None
        if not args.no_encoder:
            encoder = stack.enter_context(
                Encoder(quadrature=ENCODER_QUADRATURE)
            )

        vesc = stack.enter_context(
            VescUsb(
                port=args.port,
                baudrate=args.baud,
                timeout=args.timeout,
            )
        )

        csv_file = stack.enter_context(
            log_path.open("x", newline="", encoding="utf-8-sig")
        )
        writer = csv.writer(csv_file)
        writer.writerow(MAIN_CSV_HEADER)
        csv_file.flush()
        os.fsync(csv_file.fileno())

        encoder_count = encoder.read_count() if encoder is not None else None
        previous_encoder_count = encoder_count
        encoder_run_count = 0
        previous_encoder_time = time.monotonic()
        counts_per_revolution = ENCODER_PPR * ENCODER_QUADRATURE
        bumper_filter = BumperHoldFilter(BUMPER_CONFIRM_SECONDS)

        # GPIO20 LOW中はGPIO12もLOWになるため、ブレーキ作動中に一度だけ
        # GPIO20 HIGHを要求してEM解除を確認し、その後LOWへ戻して待機する。
        if request_ready(kill_output, emergency):
            kill_output.on()
            initial_reasons = []
        else:
            initial_reasons = ["EMERGENCY"]

        # 起動ノイズを停止履歴として残さない。待機中はGPIO20 LOW・ブレーキ0°。
        if not initial_reasons:
            initial_reasons = wait_before_bumper_monitoring(
                emergency,
                kill_output,
            )
        if not initial_reasons:
            initial_reasons = confirm_initial_bumper_state(
                front,
                back,
                emergency,
                kill_output,
                bumper_filter,
            )
        safety_latched = bool(initial_reasons)
        safety_reason = "+".join(initial_reasons)
        if safety_latched:
            apply_stop(kill_output, servo)
            event = f"START_STOPPED:{safety_reason}"
        else:
            if release_for_operation(kill_output, servo, emergency):
                event = "START_OPERATION_ENABLED"
            else:
                safety_latched = True
                safety_reason = "EMERGENCY"
                apply_stop(kill_output, servo)
                event = f"START_STOPPED:{safety_reason}"

        print("SELECT4 main started")
        print(f"VESC port : {vesc.port}")
        print(f"USB memory: {log_path.parent.parent}")
        print(f"CSV file  : {log_path}")
        print(f"Log rate  : {args.hz:g} Hz")
        print(
            f"Bumpers    : HIGH for {BUMPER_CONFIRM_SECONDS:.1f} s to stop"
        )
        print("Safety stop is latched; restart after checking the cause")
        print("Press Ctrl+C to stop, apply the brake, and close the log")

        start_time = time.monotonic()
        next_sample = start_time
        next_status = start_time
        last_sync = start_time
        tachometer_start = None
        tachometer_abs_start = None
        imu_warning_shown = False
        last_reported_error = ""

        try:
            while True:
                now_monotonic = time.monotonic()
                elapsed_s = now_monotonic - start_time
                timestamp = datetime.now().astimezone().isoformat(
                    timespec="milliseconds"
                )

                active_reasons = safety_inputs(
                    front,
                    back,
                    emergency,
                    kill_output,
                    bumper_filter,
                )
                if active_reasons and not safety_latched:
                    safety_latched = True
                    safety_reason = "+".join(active_reasons)
                    apply_stop(kill_output, servo)
                    event = f"SAFETY_LATCHED:{safety_reason}"
                    print(f"SAFETY STOP: {safety_reason}")

                read_errors: list[str] = []
                values = None
                imu = None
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
                                print(f"IMU read disabled after error: {exc}")
                                imu_warning_shown = True
                            args.no_imu = True
                except (TimeoutError, ValueError, OSError) as exc:
                    read_errors.append(f"VESC: {exc}")

                encoder_rpm = None
                if encoder is not None:
                    try:
                        current_encoder_count = encoder.read_count()
                        encoder_dt = now_monotonic - previous_encoder_time
                        encoder_delta = Encoder.count_difference(
                            current_encoder_count,
                            previous_encoder_count,
                        )
                        encoder_run_count += encoder_delta
                        if encoder_dt > 0:
                            encoder_rpm = (
                                encoder_delta
                                / counts_per_revolution
                                / encoder_dt
                                * 60.0
                            )
                        encoder_count = current_encoder_count
                        previous_encoder_count = current_encoder_count
                        previous_encoder_time = now_monotonic
                    except (OSError, RuntimeError, ValueError) as exc:
                        read_errors.append(f"ENCODER: {exc}")

                read_error = "; ".join(read_errors)
                if read_error and not safety_latched:
                    safety_latched = True
                    safety_reason = "SENSOR_READ_ERROR"
                    apply_stop(kill_output, servo)
                    event = f"SAFETY_LATCHED:{safety_reason}"
                if read_error and read_error != last_reported_error:
                    print(read_error)
                last_reported_error = read_error

                base_row = telemetry_row(
                    timestamp,
                    elapsed_s,
                    values,
                    imu,
                    MOTOR_POLE_PAIRS,
                    read_error,
                    tachometer_start=tachometer_start,
                    tachometer_abs_start=tachometer_abs_start,
                )
                encoder_revolutions = (
                    encoder_run_count / counts_per_revolution
                    if encoder is not None
                    else None
                )
                row = base_row[:-1] + [
                    encoder_count,
                    encoder_revolutions,
                    encoder_rpm,
                    int(front.is_pressed),
                    int(back.is_pressed),
                    int(not bool(kill_output.value) and emergency.is_active),
                    int(safety_latched),
                    safety_reason,
                    servo.angle,
                    int(bool(kill_output.value)),
                    event,
                    base_row[-1],
                ]
                writer.writerow(row)
                event = ""
                csv_file.flush()

                if now_monotonic - last_sync >= USB_SYNC_INTERVAL_SECONDS:
                    os.fsync(csv_file.fileno())
                    last_sync = now_monotonic

                if now_monotonic >= next_status:
                    erpm = get_value(values, "erpm")
                    motor_rpm = (
                        erpm / MOTOR_POLE_PAIRS if erpm is not None else None
                    )
                    motor_run_revolutions = tachometer_revolutions(
                        get_value(values, "tachometer"),
                        tachometer_start,
                        MOTOR_POLE_PAIRS,
                    )
                    motor_total_revolutions = tachometer_revolutions(
                        get_value(values, "tachometer_abs"),
                        tachometer_abs_start,
                        MOTOR_POLE_PAIRS,
                    )
                    safety_text = (
                        f"STOP:{safety_reason}" if safety_latched else "RUN"
                    )
                    print(
                        f"{elapsed_s:8.1f}s | "
                        f"MotorRPM={fmt(motor_rpm, 0)} | "
                        f"MotorRev={fmt(motor_run_revolutions, 2)} | "
                        f"MotorTotalRev={fmt(motor_total_revolutions, 2)} | "
                        f"EncoderRPM={fmt(encoder_rpm, 1)} | "
                        f"EncoderRev={fmt(encoder_revolutions, 3)} | "
                        f"{safety_text}"
                    )
                    next_status = now_monotonic + 1.0

                next_sample += sample_period
                sleep_time = next_sample - time.monotonic()
                if sleep_time > 0:
                    time.sleep(sleep_time)
                else:
                    next_sample = time.monotonic()

        except KeyboardInterrupt:
            print("\nStopping SELECT4 main")
        finally:
            apply_stop(kill_output, servo)
            csv_file.flush()
            os.fsync(csv_file.fileno())
            print(f"Brake applied; CSV saved: {log_path}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
