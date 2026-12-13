#!/usr/bin/env python3
"""一定Dutyで回し、EM・front・backによる停止を確認する。

テザーとエンコーダーは使用しない。VESC USBへ一定Dutyを周期送信し、
安全入力を検出した場合はGPIO20 LOW、Duty 0、機械ブレーキの順で停止する。
"""

from __future__ import annotations

import argparse
import sys
import time
from contextlib import ExitStack
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[2]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from gpiozero import AngularServo, Button, DigitalInputDevice, DigitalOutputDevice

from config import (  # noqa: E402
    BACK_BUMPER_GPIO,
    BRAKE_APPLIED_ANGLE_DEGREES,
    BRAKE_RELEASED_ANGLE_DEGREES,
    BRAKE_SERVO_MOVE_SECONDS,
    BUMPER_BOUNCE_SECONDS,
    BUMPER_CONFIRM_SECONDS,
    BUMPER_PULL_UP,
    EMERGENCY_ACTIVE_STATE,
    EMERGENCY_BOUNCE_SECONDS,
    EMERGENCY_GPIO,
    EMERGENCY_READY_SETTLE_SECONDS,
    FRONT_BUMPER_GPIO,
    SERVO_GPIO,
    SERVO_MAX_ANGLE_DEGREES,
    SERVO_MAX_PULSE_WIDTH_SECONDS,
    SERVO_MIN_ANGLE_DEGREES,
    SERVO_MIN_PULSE_WIDTH_SECONDS,
    VESC_KILL_ACTIVE_HIGH,
    VESC_KILL_GPIO,
)
from src.gpio_factory import configure_gpiozero_for_pigpio  # noqa: E402
from src.motor_controller.vesc_usb.vesc_usb import (  # noqa: E402
    VescUsb,
    list_serial_ports,
)


# =============================================================================
# 試験時に変更する値
# =============================================================================

# VESCへ送る一定Duty[%]。回転方向を逆にする場合は符号を反転する。
TEST_DUTY_PERCENT = 10.0

# 安全入力が入らなかった場合に自動停止するまでの時間[s]。
TEST_DURATION_SECONDS = 10.0

# 地上試験で誤って大Dutyを指定しないためのソフト上限[%]。
MAX_ALLOWED_TEST_DUTY_PERCENT = 20.0

# Duty再送と安全入力確認の周期[Hz]。
CONTROL_RATE_HZ = 20.0

# Kill後、機械ブレーキを掛けるまでDuty 0を送り続ける時間[s]。
STOP_SETTLE_SECONDS = 0.50

# Duty 0を確実に送る回数。
ZERO_DUTY_REPETITIONS = 5

# VESC USB設定。
DEFAULT_VESC_PORT = "auto"
DEFAULT_VESC_BAUDRATE = 115200
DEFAULT_VESC_TIMEOUT_SECONDS = 0.30


class ContinuousHighDetector:
    """入力HIGHが指定時間連続した場合だけ確定する。"""

    def __init__(self, confirm_seconds: float) -> None:
        self.confirm_seconds = confirm_seconds
        self.started_at: float | None = None

    def update(self, high: bool, now: float) -> bool:
        if not high:
            self.started_at = None
            return False
        if self.started_at is None:
            self.started_at = now
        return now - self.started_at >= self.confirm_seconds


def validate_arguments(duty_percent: float, duration_seconds: float) -> None:
    """危険な試験値を開始前に拒否する。"""

    if duty_percent == 0.0:
        raise ValueError("Dutyは0以外を指定してください")
    if abs(duty_percent) > MAX_ALLOWED_TEST_DUTY_PERCENT:
        raise ValueError(
            f"Dutyは±{MAX_ALLOWED_TEST_DUTY_PERCENT:.1f}%以内にしてください"
        )
    if duration_seconds <= 0.0:
        raise ValueError("試験時間は0秒より大きくしてください")
    if CONTROL_RATE_HZ <= 0.0:
        raise ValueError("CONTROL_RATE_HZは0より大きくしてください")


def request_ready(
    kill_output: DigitalOutputDevice,
    emergency: DigitalInputDevice,
) -> None:
    """GPIO20 HIGH後にGPIO12 HIGHを確認する。"""

    # active_high=Falseなのでoff()が物理GPIO20 HIGH（Ready要求）。
    kill_output.off()
    time.sleep(EMERGENCY_READY_SETTLE_SECONDS)
    if emergency.is_active:
        kill_output.on()
        raise RuntimeError(
            "EMが解除されていない、配線が切れている、"
            "またはPC817 Ready確認がLOWです"
        )


def send_zero_duty(vesc: VescUsb) -> None:
    """VESCへDuty 0を複数回送る。"""

    for _ in range(ZERO_DUTY_REPETITIONS):
        vesc.stop_motor()
        time.sleep(0.05)


def force_safe_stop(
    vesc: VescUsb | None,
    kill_output: DigitalOutputDevice,
    servo: AngularServo,
) -> list[str]:
    """通信異常時もGPIO Killを優先し、最後に機械ブレーキを掛ける。"""

    errors: list[str] = []
    kill_output.on()  # 物理GPIO20 LOW（Kill）
    if vesc is not None:
        deadline = time.monotonic() + STOP_SETTLE_SECONDS
        while time.monotonic() < deadline:
            try:
                vesc.stop_motor()
            except Exception as exc:  # 停止処理は継続する。
                errors.append(f"Duty 0送信失敗: {type(exc).__name__}: {exc}")
                break
            time.sleep(0.05)
    servo.angle = BRAKE_APPLIED_ANGLE_DEGREES
    time.sleep(BRAKE_SERVO_MOVE_SECONDS)
    return errors


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="一定DutyでEM・front・back停止を確認する"
    )
    parser.add_argument("--duty", type=float, default=TEST_DUTY_PERCENT)
    parser.add_argument("--seconds", type=float, default=TEST_DURATION_SECONDS)
    parser.add_argument("--port", default=DEFAULT_VESC_PORT)
    parser.add_argument("--baud", type=int, default=DEFAULT_VESC_BAUDRATE)
    parser.add_argument("--timeout", type=float, default=DEFAULT_VESC_TIMEOUT_SECONDS)
    parser.add_argument("--yes", action="store_true", help="開始確認を省略する")
    parser.add_argument("--list-ports", action="store_true")
    return parser


def main() -> int:
    args = build_parser().parse_args()
    if args.list_ports:
        ports = list_serial_ports()
        print("\n".join(ports) if ports else "VESCポートが見つかりません")
        return 0

    validate_arguments(args.duty, args.seconds)

    print("安全入力付き・一定Dutyモーターテスト")
    print(f"Duty       : {args.duty:+.2f}%")
    print(f"試験時間   : {args.seconds:.1f} s")
    print(f"EM         : GPIO{EMERGENCY_GPIO} LOWで即時停止")
    print(
        f"バンパー   : front GPIO{FRONT_BUMPER_GPIO} / "
        f"back GPIO{BACK_BUMPER_GPIO}、"
        f"HIGHが{BUMPER_CONFIRM_SECONDS:.2f}s連続で停止"
    )
    print("エンコーダーと距離制御は使用しません")
    print("重要: 機体を浮かせ、プロポを中立にし、VESC Toolを閉じてください")

    vesc: VescUsb | None = None
    stop_reason = ""

    with ExitStack() as stack:
        gpio_factory = configure_gpiozero_for_pigpio()
        stack.callback(gpio_factory.close)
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

        try:
            # 入力待ち中もGPIO20 LOW・ブレーキ0°を保持する。
            if not args.yes:
                answer = input(
                    "この内容でモーターを回しますか？ [y/N]: "
                ).strip().lower()
                if answer not in ("y", "yes"):
                    print("開始をキャンセルしました")
                    return 0

            if front.is_pressed or back.is_pressed:
                pressed = []
                if front.is_pressed:
                    pressed.append("FRONT_BUMPER")
                if back.is_pressed:
                    pressed.append("BACK_BUMPER")
                raise RuntimeError(
                    "開始前からバンパーがHIGHです: " + "+".join(pressed)
                )

            vesc = stack.enter_context(
                VescUsb(port=args.port, baudrate=args.baud, timeout=args.timeout)
            )
            send_zero_duty(vesc)
            print(f"VESCポート : {vesc.port}")

            # ブレーキを掛けたままEM Readyを確認し、その後で解除する。
            request_ready(kill_output, emergency)
            if front.is_pressed or back.is_pressed:
                raise RuntimeError("Ready確認中にバンパーが押されました")
            servo.angle = BRAKE_RELEASED_ANGLE_DEGREES
            time.sleep(BRAKE_SERVO_MOVE_SECONDS)

            front_detector = ContinuousHighDetector(BUMPER_CONFIRM_SECONDS)
            back_detector = ContinuousHighDetector(BUMPER_CONFIRM_SECONDS)
            start_time = time.monotonic()
            next_status = start_time
            period = 1.0 / CONTROL_RATE_HZ

            print("モーターを開始します。安全入力またはCtrl+Cで停止します")
            while True:
                loop_started = time.monotonic()
                elapsed = loop_started - start_time
                if elapsed >= args.seconds:
                    stop_reason = "TIMEOUT_COMPLETE"
                    break
                if emergency.is_active:
                    stop_reason = "EMERGENCY"
                    break
                if front_detector.update(front.is_pressed, loop_started):
                    stop_reason = "FRONT_BUMPER"
                    break
                if back_detector.update(back.is_pressed, loop_started):
                    stop_reason = "BACK_BUMPER"
                    break

                vesc.set_duty_percent(args.duty)
                if loop_started >= next_status:
                    print(
                        f"{elapsed:6.1f}s | Duty={args.duty:+.2f}% | "
                        f"front={int(front.is_pressed)} | "
                        f"back={int(back.is_pressed)} | EM=0",
                        flush=True,
                    )
                    next_status = loop_started + 1.0

                sleep_time = period - (time.monotonic() - loop_started)
                if sleep_time > 0.0:
                    time.sleep(sleep_time)

        except KeyboardInterrupt:
            stop_reason = "KEYBOARD_INTERRUPT"
        except Exception as exc:
            stop_reason = f"ERROR:{type(exc).__name__}:{exc}"
        finally:
            errors = force_safe_stop(vesc, kill_output, servo)
            print(f"停止理由: {stop_reason or 'PROGRAM_END'}")
            print("GPIO20 LOW（Kill）・Duty 0・ブレーキ0°で停止しました")
            for error in errors:
                print(f"[STOP WARN] {error}")

    return 1 if stop_reason.startswith("ERROR:") else 0


if __name__ == "__main__":
    raise SystemExit(main())
