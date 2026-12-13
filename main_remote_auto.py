#!/usr/bin/env python3
"""MONOSTICKから設定・UP・DOWNを受け、連続昇降するSELECT4 Auto。"""

from __future__ import annotations

import argparse
import math
import os
import time
from collections import OrderedDict
from contextlib import ExitStack
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable

from gpiozero import AngularServo, Button, DigitalInputDevice, DigitalOutputDevice

import main_auto as auto
from config import (
    BACK_BUMPER_GPIO,
    BRAKE_APPLIED_ANGLE_DEGREES,
    BUMPER_PULL_UP,
    DRIVE_WHEEL_DIAMETER_M,
    EMERGENCY_ACTIVE_STATE,
    EMERGENCY_GPIO,
    ENCODER_PPR,
    ENCODER_QUADRATURE,
    ENCODER_TO_DRIVE_RATIO,
    ENCODER_UP_POSITION_SIGN,
    FRONT_BUMPER_GPIO,
    INPUT_BOUNCE_SECONDS,
    RETURN_DUTY_SIGN,
    SERVO_GPIO,
    SERVO_MAX_ANGLE_DEGREES,
    SERVO_MAX_PULSE_WIDTH_SECONDS,
    SERVO_MIN_ANGLE_DEGREES,
    SERVO_MIN_PULSE_WIDTH_SECONDS,
    TWELITE_BAUDRATE,
    TWELITE_SERIAL_PORT,
    UP_DUTY_SIGN,
    VESC_KILL_ACTIVE_HIGH,
    VESC_KILL_GPIO,
)
from src.control.motion import counts_per_meter, slew_limited_duty_magnitude
from src.encoder.encoder import Encoder
from src.gpio_factory import configure_gpiozero_for_pigpio
from src.motor_controller.vesc_usb.log_vesc_usb import (
    sanitize_suffix,
    select_usb_root,
    unique_log_path,
)
from src.motor_controller.vesc_usb.vesc_usb import VescUsb, list_serial_ports
from src.twelite.auto_telemetry import AutoTelemetryWorker
from src.twelite.remote_protocol import (
    RemoteCommand,
    build_reply,
    parse_remote_command,
    sanitize_note,
)


# =============================================================================
# 遠隔Autoで変更頻度が高い設定
# =============================================================================

# 写真で確認したMONOSTICKのSID。交換した場合は本体印字のSIDへ変更する。
ALLOWED_MONOSTICK_ADDRESS = 0x810640CD

# PCから指定できる移動距離とMaxDutyの範囲。Pi側でも必ず再検査する。
REMOTE_MIN_DISTANCE_M = 0.02
REMOTE_MAX_DISTANCE_M = 150.0
REMOTE_MIN_DUTY_PERCENT = auto.STARTUP_INITIAL_DUTY_PERCENT
REMOTE_MAX_DUTY_PERCENT = 50.0

# 同方向を連続指定したときの確認トークン有効時間。
REMOTE_CONFIRM_TIMEOUT_SECONDS = 30.0
# 停止保持中も状態・センサ・安全入力を記録する周期。
REMOTE_HOLD_LOG_RATE_HZ = 2.0
# 命令連番の重複判定として保持する件数。
REMOTE_COMMAND_CACHE_SIZE = 128

# =============================================================================


@dataclass(frozen=True)
class RemoteConfiguration:
    target_distance_m: float
    up_duty_percent: float
    down_duty_percent: float
    note: str


@dataclass(frozen=True)
class MovePlan:
    command_sequence: int
    direction: str
    distance_m: float
    duty_percent: float
    target_position_m: float
    exact_target: bool
    home_request: bool


@dataclass
class PendingConfirmation:
    token: str
    plan: MovePlan
    expires_at: float


class RemoteCommandManager:
    """命令の検査・重複排除・確認要求を制御ループ内で扱う。"""

    def __init__(self, telemetry: AutoTelemetryWorker) -> None:
        self.telemetry = telemetry
        self.configuration: RemoteConfiguration | None = None
        self.last_completed_direction: str | None = None
        self.cycle_home_position_m: float | None = None
        self.pending: PendingConfirmation | None = None
        self.cached_replies: OrderedDict[int, str] = OrderedDict()

    def reply(
        self,
        command_sequence: int,
        status: str,
        *arguments: object,
        cache: bool = True,
    ) -> str:
        message = build_reply(command_sequence, status, *arguments)
        self.telemetry.publish_priority(message)
        if cache:
            self.cached_replies[command_sequence] = message
            self.cached_replies.move_to_end(command_sequence)
            while len(self.cached_replies) > REMOTE_COMMAND_CACHE_SIZE:
                self.cached_replies.popitem(last=False)
        return message

    def receive(self) -> RemoteCommand | None:
        frame = self.telemetry.get_received()
        if frame is None:
            return None
        try:
            command = parse_remote_command(frame.payload)
        except ValueError as exc:
            self.telemetry.publish_priority(build_reply(0, "NG", "BAD_COMMAND"))
            print(f"[REMOTE WARN] 命令解析失敗: {exc}: {frame.payload}", flush=True)
            return None
        cached = self.cached_replies.get(command.sequence)
        if cached is not None:
            # 同じ連番の無線再送では動作を繰り返さず、同じ応答だけ返す。
            self.telemetry.publish_priority(cached)
            return None
        return command

    @staticmethod
    def _parse_float(text: str, label: str) -> float:
        try:
            value = float(text)
        except ValueError as exc:
            raise ValueError(f"{label}が数値ではありません") from exc
        if not math.isfinite(value):
            raise ValueError(f"{label}が有限値ではありません")
        return value

    @staticmethod
    def validate_distance(value: float) -> None:
        if not REMOTE_MIN_DISTANCE_M <= value <= REMOTE_MAX_DISTANCE_M:
            raise ValueError(
                f"距離は{REMOTE_MIN_DISTANCE_M:.2f}～"
                f"{REMOTE_MAX_DISTANCE_M:.1f}mで指定してください"
            )

    @staticmethod
    def validate_duty(value: float) -> None:
        if not REMOTE_MIN_DUTY_PERCENT <= value <= REMOTE_MAX_DUTY_PERCENT:
            raise ValueError(
                f"Dutyは{REMOTE_MIN_DUTY_PERCENT:.1f}～"
                f"{REMOTE_MAX_DUTY_PERCENT:.1f}%で指定してください"
            )

    def apply_config(self, command: RemoteCommand) -> RemoteConfiguration | None:
        if len(command.arguments) != 4:
            self.reply(command.sequence, "NG", "CONFIG_FIELDS")
            return None
        try:
            target = self._parse_float(command.arguments[0], "目標距離")
            up_duty = self._parse_float(command.arguments[1], "上昇Duty")
            down_duty = self._parse_float(command.arguments[2], "下降Duty")
            self.validate_distance(target)
            self.validate_duty(up_duty)
            self.validate_duty(down_duty)
            note = sanitize_note(command.arguments[3])
        except ValueError as exc:
            self.reply(command.sequence, "NG", "CONFIG_RANGE")
            print(f"[REMOTE WARN] CONFIG拒否: {exc}", flush=True)
            return None
        self.configuration = RemoteConfiguration(target, up_duty, down_duty, note)
        self.pending = None
        self.reply(
            command.sequence,
            "OK",
            "CONFIG",
            f"D{target:.3f}",
            f"U{up_duty:.2f}",
            f"N{down_duty:.2f}",
        )
        return self.configuration

    def build_move_plan(
        self,
        command: RemoteCommand,
        current_position_m: float,
    ) -> MovePlan | None:
        direction = command.name
        if direction not in ("UP", "DOWN") or len(command.arguments) != 2:
            self.reply(command.sequence, "NG", "MOVE_FIELDS")
            return None
        if self.configuration is None:
            self.reply(command.sequence, "NG", "CONFIG_REQUIRED")
            return None

        distance_text, duty_text = command.arguments
        try:
            duty = self._parse_float(duty_text, "MaxDuty")
            self.validate_duty(duty)
            home_request = direction == "DOWN" and distance_text.upper() == "HOME"
            if home_request:
                if self.cycle_home_position_m is None:
                    raise ValueError("戻り先となるUP開始位置がありません")
                target_position = self.cycle_home_position_m
                distance = ENCODER_UP_POSITION_SIGN * (
                    current_position_m - target_position
                )
                if distance < REMOTE_MIN_DISTANCE_M:
                    raise ValueError("すでにUP開始位置付近です。補正距離を指定してください")
            else:
                distance = self._parse_float(distance_text, "移動距離")
                self.validate_distance(distance)
                position_sign = (
                    ENCODER_UP_POSITION_SIGN
                    if direction == "UP"
                    else -ENCODER_UP_POSITION_SIGN
                )
                target_position = current_position_m + position_sign * distance
        except ValueError as exc:
            self.reply(command.sequence, "NG", "MOVE_RANGE")
            print(f"[REMOTE WARN] {direction}拒否: {exc}", flush=True)
            return None

        return MovePlan(
            command_sequence=command.sequence,
            direction=direction,
            distance_m=distance,
            duty_percent=duty,
            target_position_m=target_position,
            exact_target=home_request,
            home_request=home_request,
        )

    def confirmation_required(self, plan: MovePlan) -> bool:
        if plan.direction == "UP":
            return self.last_completed_direction not in (None, "DOWN")
        return self.last_completed_direction != "UP"

    def request_confirmation(self, plan: MovePlan) -> None:
        token = f"{plan.command_sequence:06d}"
        self.pending = PendingConfirmation(
            token=token,
            plan=plan,
            expires_at=time.monotonic() + REMOTE_CONFIRM_TIMEOUT_SECONDS,
        )
        self.reply(
            plan.command_sequence,
            "CONFIRM",
            token,
            plan.direction,
            f"{plan.distance_m:.3f}",
            f"{plan.duty_percent:.2f}",
        )

    def confirm(self, command: RemoteCommand) -> MovePlan | None:
        if len(command.arguments) != 1 or self.pending is None:
            self.reply(command.sequence, "NG", "NO_PENDING_CONFIRM")
            return None
        pending = self.pending
        if time.monotonic() > pending.expires_at:
            self.pending = None
            self.reply(command.sequence, "NG", "CONFIRM_EXPIRED")
            return None
        if command.arguments[0] != pending.token:
            self.reply(command.sequence, "NG", "CONFIRM_TOKEN")
            return None
        self.pending = None
        self.reply(command.sequence, "OK", "CONFIRMED", pending.token)
        self.reply(
            pending.plan.command_sequence,
            "OK",
            pending.plan.direction,
            "CONFIRMED",
            cache=True,
        )
        return pending.plan

    def cancel(self, command: RemoteCommand) -> None:
        token = command.arguments[0] if command.arguments else ""
        if self.pending is not None and token == self.pending.token:
            self.pending = None
            self.reply(command.sequence, "OK", "CANCELLED", token)
        else:
            self.reply(command.sequence, "NG", "NO_PENDING_CONFIRM")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="SELECT4 MONOSTICK遠隔・連続昇降Auto"
    )
    parser.add_argument("--port", default="auto", help="VESC USBポート")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--timeout", type=float, default=0.3)
    parser.add_argument("--usb-root", default=None, help="ログ保存USBのマウント先")
    parser.add_argument("--twelite-port", default=TWELITE_SERIAL_PORT)
    parser.add_argument("--twelite-baud", type=int, default=TWELITE_BAUDRATE)
    parser.add_argument(
        "--controller-address",
        type=lambda value: int(value, 0),
        default=ALLOWED_MONOSTICK_ADDRESS,
        help="受信を許可するMONOSTICK SID（例: 0x810640CD）",
    )
    parser.add_argument("--list-ports", action="store_true")
    return parser


def create_remote_log(
    stack: ExitStack,
    usb_root_argument: str | None,
    note: str,
) -> tuple[Any, Path]:
    usb_root = select_usb_root(usb_root_argument)
    log_directory = usb_root / "log"
    log_directory.mkdir(parents=True, exist_ok=True)
    suffix = sanitize_suffix(f"remote_{sanitize_note(note)}")
    path = unique_log_path(log_directory, suffix)
    csv_file = stack.enter_context(
        path.open("x", newline="", encoding="utf-8-sig")
    )
    return csv_file, path


def ensure_vesc_ready(vesc: VescUsb, safety: auto.SafetyMonitor) -> Any:
    """Kill・ブレーキ保持中にVESC通信を確認し、必要なら再接続する。"""

    safety.kill_output.on()
    safety.servo.angle = BRAKE_APPLIED_ANGLE_DEGREES
    last_error: Exception | None = None
    for attempt in range(1, auto.VESC_RECONNECT_ATTEMPTS + 1):
        safety.raise_if_tripped()
        try:
            if attempt > 1:
                vesc.reconnect()
            values = vesc.get_values()
            auto.check_vesc_values(values)
            auto.send_zero_duty(vesc, repetitions=2)
            return values
        except (OSError, TimeoutError, ValueError) as exc:
            last_error = exc
            try:
                vesc.close()
            except OSError:
                pass
            if attempt < auto.VESC_RECONNECT_ATTEMPTS:
                time.sleep(auto.VESC_RECONNECT_DELAY_SECONDS)
    raise auto.AutoControlError(
        "VESC USBを再接続できないため遠隔移動を開始しません: "
        f"{type(last_error).__name__}: {last_error}"
    )


def run_remote_motion(
    plan: MovePlan,
    vesc: VescUsb,
    tracker: auto.EncoderTracker,
    safety: auto.SafetyMonitor,
    logger: auto.AutoCsvLogger,
    initial_values: Any,
    poll_interrupt: Callable[[], str | None],
) -> tuple[Any, str]:
    """現在位置から任意方向へ移動し、理論距離でDutyを減速する。"""

    position_sign = (
        ENCODER_UP_POSITION_SIGN
        if plan.direction == "UP"
        else -ENCODER_UP_POSITION_SIGN
    )
    duty_sign = UP_DUTY_SIGN if plan.direction == "UP" else RETURN_DUTY_SIGN
    start_position = tracker.position_m
    start_time = time.monotonic()
    paused_seconds = 0.0
    timeout_seconds = max(
        auto.MINIMUM_SEGMENT_TIMEOUT_SECONDS,
        plan.distance_m / auto.ESTIMATED_SPEED_M_S * auto.TIME_SAFETY_FACTOR,
    )
    current_duty = auto.STARTUP_INITIAL_DUTY_PERCENT
    last_duty_time = start_time
    best_progress = 0.0
    last_progress_time = start_time
    next_status = start_time
    values = initial_values
    deceleration_latched = False
    startup_limit_complete = False
    speed_limit = auto.normal_encoder_speed_limit_m_s(plan.duty_percent)

    while True:
        loop_start = time.monotonic()
        safety.raise_if_tripped()
        interrupt = poll_interrupt()
        if interrupt is not None:
            values = auto.stop_and_apply_brake(vesc, safety.servo)
            safety.kill_output.on()
            logger.write(
                values,
                tracker,
                f"REMOTE_{plan.direction}_STOP",
                0.0,
                max(0.0, plan.distance_m - best_progress),
                safety,
                event=f"REMOTE_{interrupt}",
                telemetry_state="REMOTE_HOLD",
            )
            return values, interrupt

        if plan.direction == "UP" and safety.front_collision_event.is_set():
            remaining = max(
                0.0,
                position_sign * (plan.target_position_m - tracker.position_m),
            )
            values = auto.release_front_collision(
                vesc,
                tracker,
                safety,
                logger,
                values,
                remaining,
            )
            safety.kill_output.on()
            return values, "FRONT_COLLISION"

        progress_before = position_sign * (tracker.position_m - start_position)
        if progress_before >= auto.STARTUP_ENCODER_LIMIT_EXIT_DISTANCE_M:
            startup_limit_complete = True
        tracker.update(
            speed_limit
            if startup_limit_complete
            else auto.STARTUP_ENCODER_SPEED_LIMIT_M_S
        )
        current_position = tracker.position_m
        progress = position_sign * (current_position - start_position)
        remaining = max(
            0.0,
            position_sign * (plan.target_position_m - current_position),
        )
        if progress < -auto.WRONG_DIRECTION_ALLOWANCE_M:
            raise auto.AutoControlError(
                f"{plan.direction}方向が逆です: "
                f"開始={start_position:.3f}m, 現在={current_position:.3f}m"
            )

        if plan.exact_target and remaining <= auto.RETURN_ORIGIN_TOLERANCE_M:
            values = auto.stop_and_apply_brake(vesc, safety.servo)
            safety.kill_output.on()
            logger.write(
                values,
                tracker,
                f"REMOTE_{plan.direction}",
                0.0,
                remaining,
                safety,
                event=f"REMOTE_{plan.direction}_TARGET",
                telemetry_state="BOTTOM_HOLD",
            )
            return values, "TARGET_REACHED"

        if plan.exact_target or not deceleration_latched:
            if progress >= best_progress + auto.STALL_PROGRESS_M:
                best_progress = progress
                last_progress_time = loop_start
            elif loop_start - last_progress_time > auto.STALL_TIMEOUT_SECONDS:
                raise auto.AutoControlError(
                    f"エンコーダー位置が{auto.STALL_TIMEOUT_SECONDS:.1f}秒以上進んでいません"
                )

        active_seconds = max(0.0, loop_start - start_time - paused_seconds)
        if active_seconds > timeout_seconds:
            raise auto.AutoControlError(
                f"遠隔{plan.direction}制限時間超過: {active_seconds:.1f}s"
            )

        values, cooled_seconds = auto.cool_motor_if_needed(
            vesc,
            tracker,
            safety,
            logger,
            values,
            remaining,
        )
        paused_seconds += cooled_seconds
        if cooled_seconds > 0:
            current_duty = auto.STARTUP_INITIAL_DUTY_PERCENT
            last_duty_time = time.monotonic()
            startup_limit_complete = False
            last_progress_time = time.monotonic()
            continue

        decel_started = False
        if not plan.exact_target:
            required_decel = auto.theoretical_ramp_distance_m(
                current_duty,
                0.0,
                auto.DUTY_RAMP_DOWN_PERCENT_PER_SECOND,
                auto.ramp_calculation_voltage_v(values),
            )
            if not deceleration_latched and remaining <= required_decel:
                deceleration_latched = True
                decel_started = True

        duty_time = time.monotonic()
        duty_dt = min(
            max(0.0, duty_time - last_duty_time),
            auto.DUTY_RAMP_MAX_DT_SECONDS,
        )
        current_duty = slew_limited_duty_magnitude(
            current_duty,
            0.0 if deceleration_latched else plan.duty_percent,
            duty_dt,
            auto.DUTY_RAMP_UP_PERCENT_PER_SECOND,
            auto.DUTY_RAMP_DOWN_PERCENT_PER_SECOND,
        )
        last_duty_time = duty_time
        commanded_duty = duty_sign * current_duty
        vesc.set_duty_percent(commanded_duty)
        values = vesc.get_values()
        auto.check_vesc_values(values)
        profile = (
            f"{plan.direction}_DECEL"
            if deceleration_latched
            else (
                f"{plan.direction}_ACCEL"
                if current_duty < plan.duty_percent - 1e-9
                else f"{plan.direction}_CRUISE"
            )
        )
        logger.write(
            values,
            tracker,
            f"REMOTE_{plan.direction}",
            commanded_duty,
            remaining,
            safety,
            event=f"REMOTE_{plan.direction}_DECEL_START" if decel_started else "",
            telemetry_state=profile,
        )

        if deceleration_latched and current_duty <= 1e-9:
            values = auto.stop_and_apply_brake(vesc, safety.servo)
            safety.kill_output.on()
            hold_state = "TOP_HOLD" if plan.direction == "UP" else "BOTTOM_HOLD"
            logger.write(
                values,
                tracker,
                f"REMOTE_{plan.direction}",
                0.0,
                remaining,
                safety,
                event=f"REMOTE_{plan.direction}_RAMP_ZERO",
                telemetry_state=hold_state,
            )
            return values, "DUTY_RAMP_ZERO"

        if loop_start >= next_status:
            print(
                f"[REMOTE {plan.direction}] 位置={tracker.position_m:+.3f}m | "
                f"残り={remaining:.3f}m | Duty={commanded_duty:+.2f}%",
                flush=True,
            )
            next_status = loop_start + 1.0

        sleep_seconds = 1.0 / auto.CONTROL_RATE_HZ - (
            time.monotonic() - loop_start
        )
        if sleep_seconds > 0:
            time.sleep(sleep_seconds)


def main() -> int:
    args = build_parser().parse_args()
    if args.list_ports:
        ports = list_serial_ports()
        print("\n".join(ports) if ports else "No serial ports found")
        return 0
    auto.validate_settings()

    vesc: VescUsb | None = None
    logger: auto.AutoCsvLogger | None = None
    tracker: auto.EncoderTracker | None = None
    telemetry: AutoTelemetryWorker | None = None
    last_values: Any = None
    end_requested = False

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
            Button(FRONT_BUMPER_GPIO, pull_up=BUMPER_PULL_UP, bounce_time=INPUT_BOUNCE_SECONDS)
        )
        back = stack.enter_context(
            Button(BACK_BUMPER_GPIO, pull_up=BUMPER_PULL_UP, bounce_time=INPUT_BOUNCE_SECONDS)
        )
        emergency = stack.enter_context(
            DigitalInputDevice(
                EMERGENCY_GPIO,
                pull_up=None,
                active_state=EMERGENCY_ACTIVE_STATE,
                bounce_time=INPUT_BOUNCE_SECONDS,
            )
        )
        safety = auto.SafetyMonitor(front, back, emergency, kill_output, servo)
        emergency.when_activated = safety.handle_emergency_input

        try:
            # GPIO20 LOW中はGPIO12もLOW。ブレーキ作動中にReady回路を検査する。
            safety.request_ready()
            kill_output.on()
            auto.wait_before_bumper_monitoring(safety)
            safety.enable_bumper_monitoring()
            auto.confirm_initial_bumper_state(safety)

            telemetry = AutoTelemetryWorker(
                port=args.twelite_port,
                baudrate=args.twelite_baud,
                state_rate_hz=auto.AUTO_TELEMETRY_STATE_RATE_HZ,
                sensor_rate_hz=auto.AUTO_TELEMETRY_SENSOR_RATE_HZ,
                minimum_packet_gap_seconds=auto.AUTO_TELEMETRY_PACKET_GAP_SECONDS,
                reconnect_seconds=auto.AUTO_TELEMETRY_RECONNECT_SECONDS,
                sea_level_pressure_hpa=auto.AUTO_TELEMETRY_SEA_LEVEL_PRESSURE_HPA,
                allowed_remote_addresses={args.controller_address},
            )
            telemetry.start()
            stack.callback(telemetry.stop)
            commands = RemoteCommandManager(telemetry)

            counts_m = counts_per_meter(
                DRIVE_WHEEL_DIAMETER_M,
                ENCODER_PPR,
                ENCODER_QUADRATURE,
                ENCODER_TO_DRIVE_RATIO,
            )
            encoder = stack.enter_context(Encoder(quadrature=ENCODER_QUADRATURE))
            baseline = auto.stable_encoder_baseline(encoder)
            tracker = auto.EncoderTracker(encoder, baseline, counts_m)
            vesc = stack.enter_context(
                VescUsb(port=args.port, baudrate=args.baud, timeout=args.timeout)
            )
            last_values = vesc.get_values()
            auto.check_vesc_values(last_values)

            print("REMOTE Auto ready")
            print(f"許可MONOSTICK SID: 0x{args.controller_address:08X}")
            print("設定待機中もKill作動（GPIO20 LOW）・ブレーキ0°を保持します")

            # 最初のCONFIGを受け取るまで、モーターを動かさず待つ。
            while commands.configuration is None:
                safety.raise_if_tripped()
                telemetry.update_motion(
                    "WAIT_CONFIG",
                    tracker.position_m,
                    0.0,
                    0.0,
                    last_values,
                )
                command = commands.receive()
                if command is not None:
                    if command.name == "CONFIG":
                        commands.apply_config(command)
                    elif command.name == "END":
                        commands.reply(command.sequence, "OK", "END")
                        return 0
                    else:
                        commands.reply(command.sequence, "NG", "CONFIG_REQUIRED")
                time.sleep(0.05)

            configuration = commands.configuration
            assert configuration is not None
            csv_file, log_path = create_remote_log(stack, args.usb_root, configuration.note)
            logger = auto.AutoCsvLogger(
                csv_file,
                configuration.target_distance_m,
                auto.RETURN_ORIGIN_TOLERANCE_M,
                telemetry=telemetry,
                session_mode="REMOTE_AUTO",
            )
            logger.set_vesc_baseline(last_values)
            logger.set_remote_context(
                up_max_duty_percent=configuration.up_duty_percent,
                down_max_duty_percent=configuration.down_duty_percent,
                state_transition="WAIT_CONFIG>WAIT_COMMAND",
            )
            logger.write(
                last_values,
                tracker,
                "REMOTE_WAIT",
                0.0,
                0.0,
                safety,
                event="REMOTE_CONFIGURED",
                telemetry_state="WAIT_COMMAND",
            )
            print(f"CSV保存先: {log_path}")

            cycle_number = 0
            move_id = 0
            next_hold_log = 0.0
            pending_plan: MovePlan | None = None
            current_hold_state = "WAIT_COMMAND"
            safe_hold_state = "WAIT_COMMAND"

            while not end_requested:
                # 全待機状態でKill作動（GPIO20 LOW）・ブレーキ作動を維持する。
                kill_output.on()
                servo.angle = BRAKE_APPLIED_ANGLE_DEGREES
                safety.set_mode("NORMAL")
                safety.raise_if_tripped()

                now = time.monotonic()
                if (
                    commands.pending is not None
                    and now > commands.pending.expires_at
                ):
                    expired_token = commands.pending.token
                    commands.pending = None
                    current_hold_state = safe_hold_state
                    telemetry.publish_event(
                        f"CONFIRM_EXPIRED,{expired_token}"
                    )
                    logger.set_remote_context(
                        state_transition="WAIT_CONFIRM>CONFIRM_EXPIRED",
                        confirmation_required=0,
                    )
                    logger.write(
                        None,
                        tracker,
                        "REMOTE_WAIT",
                        0.0,
                        0.0,
                        safety,
                        event="REMOTE_CONFIRM_EXPIRED",
                        telemetry_state=current_hold_state,
                    )
                if now >= next_hold_log:
                    tracker.update()
                    logger.write(
                        None,
                        tracker,
                        "REMOTE_WAIT",
                        0.0,
                        0.0,
                        safety,
                        telemetry_state=current_hold_state,
                        read_error="VESC polling paused during brake hold",
                    )
                    next_hold_log = now + 1.0 / REMOTE_HOLD_LOG_RATE_HZ

                command = commands.receive()
                if command is None:
                    time.sleep(0.02)
                    continue

                if command.name == "CONFIG":
                    updated = commands.apply_config(command)
                    if updated is not None:
                        configuration = updated
                        current_hold_state = safe_hold_state
                        logger.target_distance_m = updated.target_distance_m
                        logger.set_remote_context(
                            up_max_duty_percent=updated.up_duty_percent,
                            down_max_duty_percent=updated.down_duty_percent,
                            remote_command_sequence=command.sequence,
                            state_transition="CONFIG_UPDATED",
                        )
                        logger.write(
                            None,
                            tracker,
                            "REMOTE_WAIT",
                            0.0,
                            0.0,
                            safety,
                            event="REMOTE_CONFIG_UPDATED",
                            telemetry_state=current_hold_state,
                        )
                    continue
                if command.name == "CANCEL":
                    commands.cancel(command)
                    current_hold_state = safe_hold_state
                    continue
                if command.name == "CONFIRM":
                    pending_plan = commands.confirm(command)
                    if pending_plan is None:
                        if commands.pending is None:
                            current_hold_state = safe_hold_state
                        continue
                elif command.name in ("UP", "DOWN"):
                    if commands.pending is not None:
                        commands.reply(
                            command.sequence,
                            "NG",
                            "CONFIRM_PENDING",
                        )
                        continue
                    pending_plan = commands.build_move_plan(
                        command,
                        tracker.position_m,
                    )
                    if pending_plan is None:
                        continue
                    if commands.confirmation_required(pending_plan):
                        commands.request_confirmation(pending_plan)
                        logger.set_remote_context(
                            remote_command_sequence=command.sequence,
                            requested_direction=pending_plan.direction,
                            requested_distance_m=pending_plan.distance_m,
                            confirmation_required=1,
                            state_transition="CONFIRM_REQUIRED",
                        )
                        logger.write(
                            None,
                            tracker,
                            "REMOTE_WAIT",
                            0.0,
                            pending_plan.distance_m,
                            safety,
                            event=f"CONFIRM_REQUIRED_{pending_plan.direction}",
                            telemetry_state="WAIT_CONFIRM",
                        )
                        current_hold_state = "WAIT_CONFIRM"
                        pending_plan = None
                        continue
                    commands.reply(command.sequence, "OK", command.name)
                elif command.name == "STOP":
                    commands.reply(command.sequence, "OK", "ALREADY_HOLDING")
                    continue
                elif command.name == "END":
                    commands.reply(command.sequence, "OK", "END")
                    end_requested = True
                    break
                else:
                    commands.reply(command.sequence, "NG", "INVALID_STATE")
                    continue

                assert pending_plan is not None
                plan = pending_plan
                pending_plan = None
                previous_direction = commands.last_completed_direction
                if plan.direction == "UP" and previous_direction in (None, "DOWN"):
                    cycle_number += 1
                    commands.cycle_home_position_m = tracker.position_m
                move_id += 1
                logger.target_distance_m = plan.distance_m
                logger.set_remote_context(
                    cycle_number=cycle_number,
                    move_id=move_id,
                    remote_command_sequence=plan.command_sequence,
                    requested_direction=plan.direction,
                    requested_distance_m=plan.distance_m,
                    up_max_duty_percent=(
                        plan.duty_percent
                        if plan.direction == "UP"
                        else configuration.up_duty_percent
                    ),
                    down_max_duty_percent=(
                        plan.duty_percent
                        if plan.direction == "DOWN"
                        else configuration.down_duty_percent
                    ),
                    state_transition=f"{current_hold_state}>{plan.direction}_START",
                    confirmation_required=int(
                        previous_direction
                        == plan.direction
                        or (plan.direction == "DOWN" and previous_direction != "UP")
                    ),
                )
                logger.write(
                    last_values,
                    tracker,
                    f"REMOTE_{plan.direction}_READY",
                    0.0,
                    plan.distance_m,
                    safety,
                    event=f"REMOTE_{plan.direction}_ACCEPTED",
                    telemetry_state=f"{plan.direction}_READY",
                )

                last_values = ensure_vesc_ready(vesc, safety)
                safety.set_mode("UP" if plan.direction == "UP" else "RETURN")
                # Ready成立を確認してから機械ブレーキを解除する。
                safety.request_ready()
                auto.release_brake(servo)
                safety.raise_if_tripped()

                def poll_motion_command() -> str | None:
                    incoming = commands.receive()
                    if incoming is None:
                        return None
                    if incoming.name == "STOP":
                        commands.reply(incoming.sequence, "OK", "STOPPING")
                        return "STOP"
                    if incoming.name == "END":
                        commands.reply(incoming.sequence, "OK", "ENDING")
                        return "END"
                    commands.reply(incoming.sequence, "NG", "BUSY")
                    return None

                last_values, stop_reason = run_remote_motion(
                    plan,
                    vesc,
                    tracker,
                    safety,
                    logger,
                    last_values,
                    poll_motion_command,
                )
                kill_output.on()
                servo.angle = BRAKE_APPLIED_ANGLE_DEGREES
                commands.last_completed_direction = plan.direction
                configuration = commands.configuration or configuration
                hold_state = "TOP_HOLD" if plan.direction == "UP" else "BOTTOM_HOLD"
                safe_hold_state = hold_state
                current_hold_state = hold_state
                logger.set_remote_context(
                    state_transition=f"{plan.direction}>{hold_state}",
                    confirmation_required=0,
                )
                logger.write(
                    last_values,
                    tracker,
                    "REMOTE_HOLD",
                    0.0,
                    0.0,
                    safety,
                    event=f"{hold_state}_{stop_reason}",
                    telemetry_state=hold_state,
                )
                commands.telemetry.publish_event(
                    f"MOVE_DONE,{plan.direction},{stop_reason}"
                )
                if stop_reason == "END":
                    end_requested = True

            logger.set_remote_context(
                state_transition=f"{current_hold_state}>SESSION_END"
            )
            logger.write(
                last_values,
                tracker,
                "REMOTE_END",
                0.0,
                0.0,
                safety,
                event="REMOTE_SESSION_END",
                telemetry_state="SESSION_END",
            )
            csv_file.flush()
            os.fsync(csv_file.fileno())
            print(f"遠隔運転終了。CSVを保存しました: {log_path}")
            return 0

        except KeyboardInterrupt:
            safety.trip("KeyboardInterrupt")
            return 130
        except Exception as exc:
            message = f"{type(exc).__name__}: {exc}"
            print(f"\n[ERROR] {message}", flush=True)
            safety.trip(message)
            if logger is not None and tracker is not None:
                try:
                    logger.write(
                        last_values,
                        tracker,
                        "ERROR",
                        0.0,
                        0.0,
                        safety,
                        event="REMOTE_AUTO_ERROR",
                        read_error=message,
                        telemetry_state="ERROR",
                    )
                except Exception as log_exc:
                    print(f"[ERROR] エラー行記録失敗: {log_exc}")
            try:
                auto.hold_error_stop(safety)
            except KeyboardInterrupt:
                print("\n安全停止保持を終了します")
            return 1
        finally:
            if vesc is not None:
                try:
                    auto.send_zero_duty(vesc)
                except Exception as stop_exc:
                    print(f"[ERROR] Duty 0送信失敗: {stop_exc}")
            kill_output.on()
            servo.angle = BRAKE_APPLIED_ANGLE_DEGREES
            if logger is not None:
                try:
                    logger.csv_file.flush()
                    os.fsync(logger.csv_file.fileno())
                except Exception as sync_exc:
                    print(f"[ERROR] CSV同期失敗: {sync_exc}")


if __name__ == "__main__":
    raise SystemExit(main())
