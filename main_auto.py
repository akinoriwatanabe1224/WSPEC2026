#!/usr/bin/env python3
"""エンコーダー距離で上昇し、停止地点から初期位置へ自動復帰する。"""

from __future__ import annotations

import argparse
import csv
import os
import threading
import time
from contextlib import ExitStack
from datetime import datetime
from pathlib import Path
from typing import Any

from gpiozero import AngularServo, Button, DigitalInputDevice, DigitalOutputDevice

from src.control.motion import (
    counts_per_meter,
    distance_from_counts,
    encoder_delta_limit_counts,
    encoder_speed_m_s,
    effective_tolerance_m,
    startup_trapezoid_duty_magnitude,
)
from src.encoder.encoder import Encoder
from src.motor_controller.vesc_usb.log_vesc_usb import (
    CSV_HEADER,
    get_value,
    sanitize_suffix,
    select_usb_root,
    telemetry_row,
    unique_log_path,
)
from src.motor_controller.vesc_usb.vesc_usb import VescUsb, list_serial_ports


# =============================================================================
# 機体・実験パラメーター（調整するときは原則としてここだけを変更する）
# =============================================================================

# GPIO番号はBCM番号。GPIO21は物理ピン40。
EMERGENCY_GPIO = 12
SERVO_GPIO = 13
VESC_KILL_GPIO = 21
FRONT_BUMPER_GPIO = 23
BACK_BUMPER_GPIO = 24

# 駆動輪とエンコーダー。エンコーダー軸と駆動輪は1対1。
DRIVE_WHEEL_DIAMETER_M = 0.030
ENCODER_PPR = Encoder.DEFAULT_PPR
ENCODER_QUADRATURE = 4

# Duty設定。上昇と復帰の最大値は別々に調整できる。
UP_MAX_DUTY_PERCENT = 10.0
RETURN_MAX_DUTY_PERCENT = 10.0
UP_DUTY_SIGN = -1.0
RETURN_DUTY_SIGN = 1.0

# 静止中は距離が増えないため、時間基準で2%から7%へ上げる。
# 過去ログでは約6.6～6.9%で動き始めたため、走行中の最低値を7%とする。
STARTUP_INITIAL_DUTY_PERCENT = 2.0
MOVING_MIN_DUTY_PERCENT = 7.0
STARTUP_RAMP_SECONDS = 1.0
STARTUP_EXIT_DISTANCE_M = 0.005

# 加速距離と減速距離は全体距離とは別。十分長いときだけ中間が最大Dutyになる。
ACCELERATION_DISTANCE_M = 0.50
DECELERATION_DISTANCE_M = 0.50

# 到着許容差は最大50 cm。ただし短距離では目標距離の5%まで小さくする。
MAX_POSITION_TOLERANCE_M = 0.50
POSITION_TOLERANCE_RATIO = 0.05

# 上昇後にブレーキを掛けて待つ時間。
GOAL_WAIT_SECONDS = 5.0

# モーター温度のヒステリシス。70℃で停止し、60℃以下で再開する。
MOTOR_TEMPERATURE_PAUSE_C = 70.0
MOTOR_TEMPERATURE_RESUME_C = 60.0

# 制限時間の計算に使う想定速度と安全率。超過はゴールではなく異常停止。
ESTIMATED_SPEED_M_S = 0.10
TIME_SAFETY_FACTOR = 1.5
MINIMUM_SEGMENT_TIMEOUT_SECONDS = 10.0

# 異常値・停止監視。10%運転の実測約1.11 m/sを許容する物理速度上限。
# 安全余裕込みの判定上限は1.50 × 1.5 = 2.25 m/s。
MAX_VALID_ENCODER_SPEED_M_S = 1.50
ENCODER_DELTA_SAFETY_MARGIN = 1.5
BASELINE_SAMPLE_COUNT = 10
BASELINE_MAX_DELTA_COUNTS = 200
STALL_TIMEOUT_SECONDS = 3.0
STALL_PROGRESS_M = 0.005
WRONG_DIRECTION_ALLOWANCE_M = 0.10

# ブレーキサーボMG92B。
BRAKE_RELEASED_ANGLE_DEGREES = 110.0
BRAKE_APPLIED_ANGLE_DEGREES = 0.0
SERVO_MIN_ANGLE_DEGREES = 0.0
SERVO_MAX_ANGLE_DEGREES = 150.0
SERVO_MIN_PULSE_WIDTH_SECONDS = 0.0007
SERVO_MAX_PULSE_WIDTH_SECONDS = 0.0023
BRAKE_SERVO_MOVE_SECONDS = 1.0
MOTOR_SETTLE_BEFORE_BRAKE_SECONDS = 0.5
DUTY_ZERO_TOLERANCE_PERCENT = 0.5
DUTY_ZERO_CONFIRM_TIMEOUT_SECONDS = 2.0

# 入力と記録周期。
INPUT_BOUNCE_SECONDS = 0.05
BUMPER_STARTUP_DELAY_SECONDS = 3.0
BUMPER_CONFIRM_SECONDS = 0.5
UPPER_LIMIT_CONFIRM_SECONDS = 5.0
UPPER_LIMIT_RELEASE_TIMEOUT_SECONDS = 10.0
UPPER_LIMIT_RELEASE_MAX_DISTANCE_M = 0.30
CONTROL_RATE_HZ = 20.0
USB_SYNC_INTERVAL_SECONDS = 5.0
MOTOR_POLE_PAIRS = 7.0

# VESCはUSBシリアル、ログは別のUSBメモリとして個別に自動検出する。
DEFAULT_VESC_SERIAL_PORT = "auto"
DEFAULT_USB_MEMORY_ROOT = None

# =============================================================================


AUTO_CSV_HEADER = CSV_HEADER[:-1] + [
    "phase",
    "commanded_duty_percent",
    "encoder_raw_count",
    "encoder_relative_count",
    "encoder_position_m",
    "encoder_rpm",
    "target_distance_m",
    "remaining_distance_m",
    "position_tolerance_m",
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


class AutoControlError(RuntimeError):
    """安全に運転を継続できないときに送出する例外。"""


class SafetyMonitor:
    """EM・下端・重大異常と、上端の折り返し処理を管理する。"""

    def __init__(
        self,
        front: Button,
        back: Button,
        emergency: DigitalInputDevice,
        kill_output: DigitalOutputDevice,
        servo: AngularServo,
    ) -> None:
        self.front = front
        self.back = back
        self.emergency = emergency
        self.kill_output = kill_output
        self.servo = servo
        self.event = threading.Event()
        self.reason = ""
        self._lock = threading.Lock()
        self.mode = "NORMAL"
        self.upper_limit_event = threading.Event()
        self.upper_limit_interrupted = threading.Event()
        self.upper_limit_detected_at: float | None = None
        self.upper_limit_return_started_at: float | None = None
        self._bumper_monitoring_enabled = False
        self._front_pressed_at: float | None = None
        self._back_pressed_at: float | None = None
        self._front_confirmed = False
        self._back_confirmed = False

    def enable_bumper_monitoring(self) -> None:
        """起動待機後にfront/backの連続時間計測を開始する。"""

        with self._lock:
            self._bumper_monitoring_enabled = True
            self._front_pressed_at = None
            self._back_pressed_at = None
            self._front_confirmed = False
            self._back_confirmed = False

    def poll_bumpers(self) -> None:
        """0.5秒連続HIGHになったバンパーだけを有効にする。"""

        now = time.monotonic()
        front_pressed_action = False
        front_released_action = False
        back_pressed_action = False
        front_started_at: float | None = None

        with self._lock:
            if not self._bumper_monitoring_enabled:
                return

            if self.front.is_pressed:
                if self._front_pressed_at is None:
                    self._front_pressed_at = now
                if (
                    not self._front_confirmed
                    and now - self._front_pressed_at >= BUMPER_CONFIRM_SECONDS
                ):
                    self._front_confirmed = True
                    front_started_at = self._front_pressed_at
                    front_pressed_action = True
            else:
                front_released_action = self._front_confirmed
                self._front_pressed_at = None
                self._front_confirmed = False

            if self.back.is_pressed:
                if self._back_pressed_at is None:
                    self._back_pressed_at = now
                if (
                    not self._back_confirmed
                    and now - self._back_pressed_at >= BUMPER_CONFIRM_SECONDS
                ):
                    self._back_confirmed = True
                    back_pressed_action = True
            else:
                self._back_pressed_at = None
                self._back_confirmed = False

        # 各処理は内部で同じロックを使うため、ロックを解放してから呼ぶ。
        if front_pressed_action:
            self.handle_front_pressed(front_started_at)
        if front_released_action:
            self.handle_front_released()
        if back_pressed_action:
            self.trip("LOWER_LIMIT_BACK")

    def current_input_reasons(self) -> list[str]:
        """現在作動している安全入力名を返す。"""

        self.poll_bumpers()
        reasons: list[str] = []
        if self.emergency.is_active:
            reasons.append("EMERGENCY")
        with self._lock:
            if self._front_confirmed:
                reasons.append("UPPER_LIMIT_FRONT")
            if self._back_confirmed:
                reasons.append("LOWER_LIMIT_BACK")
        return reasons

    def set_mode(self, mode: str) -> None:
        """front入力の扱いを現在の運転段階に合わせて切り替える。"""

        with self._lock:
            self.mode = mode
            if mode == "UP":
                self.upper_limit_event.clear()
                self.upper_limit_interrupted.clear()
                self.upper_limit_detected_at = None

    def handle_front_pressed(self, detected_at: float | None = None) -> None:
        """上昇中のfrontは折り返し要求、それ以外は安全停止にする。"""

        should_trip = False
        with self._lock:
            if self.mode == "UP":
                if not self.upper_limit_event.is_set():
                    # 5秒確認は0.5秒ノイズ確認を含む、最初のHIGHから数える。
                    self.upper_limit_detected_at = (
                        time.monotonic() if detected_at is None else detected_at
                    )
                    print(
                        "\n[UPPER LIMIT] frontが0.5秒継続。Duty 0へ移行します",
                        flush=True,
                    )
                self.upper_limit_event.set()
            elif self.mode == "RETURN_CLEARING_UPPER":
                # 復帰開始時はスイッチから離れるまで押下状態を許容する。
                return
            else:
                should_trip = True
        if should_trip:
            self.trip("UPPER_LIMIT_FRONT")

    def handle_front_released(self) -> None:
        """復帰開始後に上端スイッチから離れたことを記録する。"""

        with self._lock:
            if self.mode == "UP" and self.upper_limit_event.is_set():
                # 一瞬でも解除された場合は「連続5秒」ではない。
                self.upper_limit_interrupted.set()
            elif self.mode == "RETURN_CLEARING_UPPER":
                self.mode = "RETURN"
                print(
                    "[RETURN] 上端スイッチが解除されました",
                    flush=True,
                )

    def prepare_return_from_upper(self) -> None:
        """front押下状態から安全に離れるための復帰モードへ切り替える。"""

        with self._lock:
            self.mode = "RETURN_CLEARING_UPPER"
            self.upper_limit_event.clear()
            self.upper_limit_interrupted.clear()
            self.upper_limit_return_started_at = time.monotonic()

    def upper_release_pending(self) -> bool:
        """上端スイッチからまだ離れていない復帰状態かを返す。"""

        with self._lock:
            return self.mode == "RETURN_CLEARING_UPPER"

    def check_upper_release_during_return(self, progress_m: float) -> None:
        """復帰しても上端スイッチが解除されない場合は故障として停止する。"""

        with self._lock:
            if self.mode != "RETURN_CLEARING_UPPER":
                return
            started_at = self.upper_limit_return_started_at

        if not self.front.is_pressed:
            self.handle_front_released()
            return

        elapsed = time.monotonic() - (started_at or time.monotonic())
        if (
            elapsed > UPPER_LIMIT_RELEASE_TIMEOUT_SECONDS
            or progress_m > UPPER_LIMIT_RELEASE_MAX_DISTANCE_M
        ):
            raise AutoControlError(
                "復帰開始後も上端スイッチが解除されません: "
                f"経過={elapsed:.1f}s, 復帰移動={progress_m:.3f}m"
            )

    def trip(self, reason: str) -> None:
        """停止理由をラッチし、VESC Killと機械ブレーキを作動させる。"""

        with self._lock:
            if not self.event.is_set():
                self.reason = reason
                print(f"\n[SAFETY STOP] {reason}", flush=True)
            self.kill_output.on()
            self.servo.angle = BRAKE_APPLIED_ANGLE_DEGREES
            self.mode = "STOPPED"
            self.event.set()

    def raise_if_tripped(self) -> None:
        """停止がラッチされていれば運転ループを終了させる。"""

        self.poll_bumpers()
        if self.event.is_set():
            raise AutoControlError(f"安全停止: {self.reason}")


class EncoderTracker:
    """生カウントを直接目標にせず、起動後の差分だけを積算する。"""

    def __init__(
        self,
        encoder: Encoder,
        initial_raw_count: int,
        counts_per_m: float,
    ) -> None:
        self.encoder = encoder
        self.raw_count = initial_raw_count
        self.relative_count = 0
        self.counts_per_m = counts_per_m
        self.last_time = time.monotonic()
        self.rpm = 0.0

    @property
    def position_m(self) -> float:
        """起動時を0 mとした符号付き位置を返す。"""

        return distance_from_counts(self.relative_count, self.counts_per_m)

    def update(self) -> None:
        """1回読み取り、瞬間的に不可能な変化を異常として拒否する。"""

        now = time.monotonic()
        current = self.encoder.read_count()
        dt = max(now - self.last_time, 1.0 / CONTROL_RATE_HZ)
        delta = Encoder.count_difference(current, self.raw_count)
        allowed = encoder_delta_limit_counts(
            MAX_VALID_ENCODER_SPEED_M_S,
            self.counts_per_m,
            dt,
            ENCODER_DELTA_SAFETY_MARGIN,
        )
        if abs(delta) > allowed:
            measured_speed_m_s = abs(
                encoder_speed_m_s(delta, self.counts_per_m, dt)
            )
            allowed_speed_m_s = (
                MAX_VALID_ENCODER_SPEED_M_S * ENCODER_DELTA_SAFETY_MARGIN
            )
            raise AutoControlError(
                "エンコーダー異常値: "
                f"前回={self.raw_count}, 今回={current}, 差分={delta}, "
                f"許容差分={allowed:.0f}, "
                f"推定速度={measured_speed_m_s:.3f}m/s, "
                f"許容速度={allowed_speed_m_s:.3f}m/s"
            )

        self.relative_count += delta
        self.raw_count = current
        self.last_time = now
        self.rpm = (
            delta / (ENCODER_PPR * ENCODER_QUADRATURE) / dt * 60.0
        )


class AutoCsvLogger:
    """VESC・エンコーダー・安全状態を同じCSVへ記録する。"""

    def __init__(
        self,
        csv_file: Any,
        target_distance_m: float,
        tolerance_m: float,
    ) -> None:
        self.csv_file = csv_file
        self.writer = csv.writer(csv_file)
        self.writer.writerow(AUTO_CSV_HEADER)
        self.target_distance_m = target_distance_m
        self.tolerance_m = tolerance_m
        self.start_time = time.monotonic()
        self.last_sync = self.start_time
        self.tachometer_start: int | None = None
        self.tachometer_abs_start: int | None = None

    def set_vesc_baseline(self, values: Any) -> None:
        """VESC積算回転数もプログラム開始時を0にする。"""

        self.tachometer_start = get_value(values, "tachometer")
        self.tachometer_abs_start = get_value(values, "tachometer_abs")

    def write(
        self,
        values: Any,
        tracker: EncoderTracker,
        phase: str,
        commanded_duty_percent: float,
        remaining_distance_m: float,
        safety: SafetyMonitor,
        event: str = "",
        read_error: str = "",
    ) -> None:
        """1サンプルを書き、一定時間ごとにUSBメモリへ同期する。"""

        now = time.monotonic()
        timestamp = datetime.now().astimezone().isoformat(timespec="milliseconds")
        base = telemetry_row(
            timestamp,
            now - self.start_time,
            values,
            None,
            MOTOR_POLE_PAIRS,
            read_error,
            tachometer_start=self.tachometer_start,
            tachometer_abs_start=self.tachometer_abs_start,
        )
        row = base[:-1] + [
            phase,
            commanded_duty_percent,
            tracker.raw_count,
            tracker.relative_count,
            tracker.position_m,
            tracker.rpm,
            self.target_distance_m,
            remaining_distance_m,
            self.tolerance_m,
            int(safety.front.is_pressed),
            int(safety.back.is_pressed),
            int(safety.emergency.is_active),
            int(safety.event.is_set()),
            safety.reason,
            safety.servo.angle,
            int(bool(safety.kill_output.value)),
            event,
            base[-1],
        ]
        self.writer.writerow(row)
        self.csv_file.flush()
        if now - self.last_sync >= USB_SYNC_INTERVAL_SECONDS:
            os.fsync(self.csv_file.fileno())
            self.last_sync = now


def build_parser() -> argparse.ArgumentParser:
    """USBメモリとVESC接続に関する起動引数を作る。"""

    parser = argparse.ArgumentParser(description="SELECT4 自動昇降・自動復帰")
    parser.add_argument(
        "--usb-root",
        default=DEFAULT_USB_MEMORY_ROOT,
        help="USBメモリのマウント先",
    )
    parser.add_argument("--suffix", default=None, help="CSVファイル名の追記文字")
    parser.add_argument(
        "--port",
        default=DEFAULT_VESC_SERIAL_PORT,
        help="VESC USBシリアルポート",
    )
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--timeout", type=float, default=0.3)
    parser.add_argument("--list-ports", action="store_true")
    return parser


def validate_settings() -> None:
    """上部の機体パラメーターに危険な矛盾がないか起動前に確認する。"""

    if not (
        0
        < STARTUP_INITIAL_DUTY_PERCENT
        <= MOVING_MIN_DUTY_PERCENT
        <= UP_MAX_DUTY_PERCENT
        <= 100
    ):
        raise ValueError("上昇側の始動/走行/MAX Duty設定が不正です")
    if not (
        0
        < STARTUP_INITIAL_DUTY_PERCENT
        <= MOVING_MIN_DUTY_PERCENT
        <= RETURN_MAX_DUTY_PERCENT
        <= 100
    ):
        raise ValueError("復帰側の始動/走行/MAX Duty設定が不正です")
    if STARTUP_RAMP_SECONDS < 0 or STARTUP_EXIT_DISTANCE_M < 0:
        raise ValueError("始動ランプ時間と始動完了距離は0以上にしてください")
    if UP_DUTY_SIGN not in (-1.0, 1.0) or RETURN_DUTY_SIGN != -UP_DUTY_SIGN:
        raise ValueError("上昇Dutyと復帰Dutyは逆符号にしてください")
    if ACCELERATION_DISTANCE_M < 0 or DECELERATION_DISTANCE_M < 0:
        raise ValueError("加速・減速距離を0以上にしてください")
    if not 0 < POSITION_TOLERANCE_RATIO <= 1:
        raise ValueError("POSITION_TOLERANCE_RATIOは0より大きく1以下です")
    if MOTOR_TEMPERATURE_RESUME_C >= MOTOR_TEMPERATURE_PAUSE_C:
        raise ValueError("温度再開値は一時停止値より低くしてください")
    if ESTIMATED_SPEED_M_S <= 0 or TIME_SAFETY_FACTOR < 1:
        raise ValueError("想定速度は正、時間安全率は1以上にしてください")
    if CONTROL_RATE_HZ <= 0 or MAX_VALID_ENCODER_SPEED_M_S <= 0:
        raise ValueError("制御周期とエンコーダー最大速度は正にしてください")
    if BUMPER_STARTUP_DELAY_SECONDS < 0:
        raise ValueError("バンパー監視開始待ち時間は0以上にしてください")
    if BUMPER_CONFIRM_SECONDS < 0:
        raise ValueError("バンパー連続確認時間は0以上にしてください")


def wait_before_bumper_monitoring(safety: SafetyMonitor) -> None:
    """Kill・ブレーキを維持し、EMだけ監視して起動ノイズを待つ。"""

    print(
        f"バンパー監視は{BUMPER_STARTUP_DELAY_SECONDS:.1f}秒後に開始します。"
        "待機中はKill HIGH・ブレーキ0°です"
    )
    deadline = time.monotonic() + BUMPER_STARTUP_DELAY_SECONDS
    while time.monotonic() < deadline:
        safety.raise_if_tripped()
        time.sleep(0.05)


def confirm_initial_bumper_state(safety: SafetyMonitor) -> None:
    """起動時にHIGHなら、Kill中のまま連続0.5秒か確認する。"""

    while safety.front.is_pressed or safety.back.is_pressed:
        safety.raise_if_tripped()
        time.sleep(0.02)
    safety.raise_if_tripped()


def release_brake(servo: AngularServo) -> None:
    """機械ブレーキを解除し、サーボが移動するまで待つ。"""

    servo.angle = BRAKE_RELEASED_ANGLE_DEGREES
    time.sleep(BRAKE_SERVO_MOVE_SECONDS)


def send_zero_duty(vesc: VescUsb, repetitions: int = 5) -> None:
    """Duty 0%を複数回送り、通常停止を確実にする。"""

    for _ in range(repetitions):
        vesc.stop_motor()
        time.sleep(0.05)


def hold_error_stop(safety: SafetyMonitor) -> None:
    """重大異常後、オペレーターが確認するまでKillとブレーキを保持する。"""

    print(
        "[SAFETY STOP] Kill HIGH・ブレーキ0°を保持しています。\n"
        "機体とVESCを安全にしてからCtrl+Cで終了してください。",
        flush=True,
    )
    while True:
        safety.kill_output.on()
        safety.servo.angle = BRAKE_APPLIED_ANGLE_DEGREES
        time.sleep(1.0)


def stop_and_apply_brake(vesc: VescUsb, servo: AngularServo) -> Any:
    """VESCテレメトリでDuty 0を確認してから機械ブレーキを掛ける。"""

    print("[STOP] Duty 0%を送信します", flush=True)
    send_zero_duty(vesc)
    deadline = time.monotonic() + DUTY_ZERO_CONFIRM_TIMEOUT_SECONDS
    values: Any = None

    while time.monotonic() < deadline:
        values = vesc.get_values()
        duty_ratio = get_value(values, "duty_now")
        duty_percent = duty_ratio * 100.0 if duty_ratio is not None else None
        if (
            duty_percent is not None
            and abs(duty_percent) <= DUTY_ZERO_TOLERANCE_PERCENT
        ):
            print(
                f"[STOP] Duty 0確認: {duty_percent:+.3f}%",
                flush=True,
            )
            break
        vesc.stop_motor()
        time.sleep(0.05)
    else:
        raise AutoControlError(
            "Duty 0を確認できないため、機械ブレーキの通常動作を中止: "
            f"確認時間={DUTY_ZERO_CONFIRM_TIMEOUT_SECONDS:.1f}s"
        )

    # Duty 0確認後に短時間待ち、機械ブレーキを0°へ動かす。
    time.sleep(MOTOR_SETTLE_BEFORE_BRAKE_SECONDS)
    print("[STOP] Duty 0確認後、機械ブレーキを掛けます", flush=True)
    servo.angle = BRAKE_APPLIED_ANGLE_DEGREES
    time.sleep(BRAKE_SERVO_MOVE_SECONDS)
    return values


def stable_encoder_baseline(encoder: Encoder) -> int:
    """静止中の複数サンプルを確認し、最後の値を論理0として採用する。"""

    previous = encoder.read_count()
    for _ in range(BASELINE_SAMPLE_COUNT - 1):
        time.sleep(1.0 / CONTROL_RATE_HZ)
        current = encoder.read_count()
        delta = Encoder.count_difference(current, previous)
        if abs(delta) > BASELINE_MAX_DELTA_COUNTS:
            raise AutoControlError(
                "基準値取得中にエンコーダーが動いた、または異常値を検出: "
                f"差分={delta}"
            )
        previous = current
    return previous


def check_vesc_values(values: Any) -> None:
    """VESC faultとモーター温度データ欠落を検査する。"""

    fault_code = get_value(values, "fault_code")
    if fault_code not in (None, 0):
        raise AutoControlError(
            f"VESC fault: {get_value(values, 'fault_name')} ({fault_code})"
        )
    if get_value(values, "temp_motor_c") is None:
        raise AutoControlError("VESCからモーター温度を取得できません")


def cool_motor_if_needed(
    vesc: VescUsb,
    tracker: EncoderTracker,
    safety: SafetyMonitor,
    logger: AutoCsvLogger,
    values: Any,
    remaining_distance_m: float,
) -> tuple[Any, float]:
    """70℃以上ならブレーキを掛け、60℃以下になるまで停止する。"""

    temperature = get_value(values, "temp_motor_c")
    if temperature is None or temperature < MOTOR_TEMPERATURE_PAUSE_C:
        return values, 0.0

    print(
        f"[COOLING] モーター温度 {temperature:.1f}℃。"
        f"{MOTOR_TEMPERATURE_RESUME_C:.1f}℃以下まで待機します"
    )
    cooling_start = time.monotonic()
    values = stop_and_apply_brake(vesc, safety.servo)

    while True:
        safety.raise_if_tripped()
        vesc.stop_motor()
        values = vesc.get_values()
        check_vesc_values(values)
        tracker.update()
        temperature = get_value(values, "temp_motor_c")
        logger.write(
            values,
            tracker,
            "COOLING",
            0.0,
            remaining_distance_m,
            safety,
            event="MOTOR_TEMPERATURE_PAUSE",
        )
        print(f"[COOLING] Motor={temperature:.1f}℃", flush=True)
        if temperature <= MOTOR_TEMPERATURE_RESUME_C:
            break
        time.sleep(1.0)

    if safety.upper_limit_event.is_set():
        # 冷却中に上端を検知した場合、ブレーキを解除せず折り返し処理へ渡す。
        print("[COOLING] 上端検知中のためブレーキを保持します")
        return values, time.monotonic() - cooling_start

    release_brake(safety.servo)
    print("[COOLING] 冷却完了。運転を再開します")
    return values, time.monotonic() - cooling_start


def confirm_upper_limit_and_stop(
    vesc: VescUsb,
    tracker: EncoderTracker,
    safety: SafetyMonitor,
    logger: AutoCsvLogger,
    values: Any,
    remaining_distance_m: float,
) -> Any:
    """上端検知で停止し、frontが連続5秒作動したことを確認する。"""

    # 通常の折り返しなので、Duty 0確認後に機械ブレーキを掛ける。
    values = stop_and_apply_brake(vesc, safety.servo)
    safety.kill_output.on()
    detected_at = safety.upper_limit_detected_at or time.monotonic()
    next_status = 0.0

    while True:
        safety.raise_if_tripped()
        if safety.upper_limit_interrupted.is_set() or not safety.front.is_pressed:
            raise AutoControlError(
                "上端スイッチが5秒確認前に解除されました。"
                "誤検知または接触不良の可能性があります"
            )

        elapsed = time.monotonic() - detected_at
        if elapsed >= UPPER_LIMIT_CONFIRM_SECONDS:
            logger.write(
                values,
                tracker,
                "UPPER_LIMIT_CONFIRMED",
                0.0,
                remaining_distance_m,
                safety,
                event="UPPER_LIMIT_CONFIRMED",
            )
            print(
                f"[UPPER LIMIT] {elapsed:.1f}秒連続検知。自動復帰へ移行します",
                flush=True,
            )
            return values

        vesc.stop_motor()
        values = vesc.get_values()
        check_vesc_values(values)
        tracker.update()
        logger.write(
            values,
            tracker,
            "UPPER_LIMIT_CONFIRM",
            0.0,
            remaining_distance_m,
            safety,
            event="UPPER_LIMIT_WAIT",
        )
        if time.monotonic() >= next_status:
            print(
                f"[UPPER LIMIT] 連続検知 {elapsed:.1f} / "
                f"{UPPER_LIMIT_CONFIRM_SECONDS:.1f}秒",
                flush=True,
            )
            next_status = time.monotonic() + 1.0
        time.sleep(1.0 / CONTROL_RATE_HZ)


def run_motion_segment(
    phase: str,
    vesc: VescUsb,
    tracker: EncoderTracker,
    safety: SafetyMonitor,
    logger: AutoCsvLogger,
    direction_sign: float,
    maximum_duty_percent: float,
    segment_distance_m: float,
    tolerance_m: float,
    return_to_zero: bool,
    initial_values: Any,
) -> tuple[Any, str]:
    """1区間を台形Dutyで動かし、距離・時間・温度・安全入力を監視する。"""

    start_time = time.monotonic()
    paused_seconds = 0.0
    timeout_seconds = max(
        MINIMUM_SEGMENT_TIMEOUT_SECONDS,
        segment_distance_m / ESTIMATED_SPEED_M_S * TIME_SAFETY_FACTOR,
    )
    start_distance_from_zero = abs(tracker.position_m)
    best_progress_m = 0.0
    last_progress_time = start_time
    next_status = start_time
    values = initial_values

    while True:
        loop_start = time.monotonic()
        safety.raise_if_tripped()

        if phase == "UP" and safety.upper_limit_event.is_set():
            distance_from_zero = abs(tracker.position_m)
            remaining_m = max(0.0, segment_distance_m - distance_from_zero)
            values = confirm_upper_limit_and_stop(
                vesc,
                tracker,
                safety,
                logger,
                values,
                remaining_m,
            )
            return values, "UPPER_LIMIT"

        tracker.update()

        distance_from_zero = abs(tracker.position_m)
        if return_to_zero:
            remaining_m = distance_from_zero
            progress_m = max(0.0, start_distance_from_zero - remaining_m)
            safety.check_upper_release_during_return(progress_m)
            if remaining_m > start_distance_from_zero + WRONG_DIRECTION_ALLOWANCE_M:
                raise AutoControlError(
                    "復帰方向が逆です。初期位置から離れています: "
                    f"開始={start_distance_from_zero:.3f}m, 現在={remaining_m:.3f}m"
                )
        else:
            progress_m = distance_from_zero
            remaining_m = max(0.0, segment_distance_m - progress_m)

        if remaining_m <= tolerance_m:
            if return_to_zero and safety.upper_release_pending():
                raise AutoControlError(
                    "初期位置付近まで復帰しても上端スイッチが解除されません"
                )
            values = stop_and_apply_brake(vesc, safety.servo)
            logger.write(
                values,
                tracker,
                phase,
                0.0,
                remaining_m,
                safety,
                event=f"{phase}_GOAL",
            )
            print(
                f"[{phase}] 到着: 位置={tracker.position_m:.3f}m, "
                f"残り={remaining_m:.3f}m"
            )
            return values, "DISTANCE_GOAL"

        if progress_m >= best_progress_m + STALL_PROGRESS_M:
            best_progress_m = progress_m
            last_progress_time = loop_start
        elif loop_start - last_progress_time > STALL_TIMEOUT_SECONDS:
            raise AutoControlError(
                f"エンコーダー位置が{STALL_TIMEOUT_SECONDS:.1f}秒以上進んでいません"
            )

        active_seconds = loop_start - start_time - paused_seconds
        if active_seconds > timeout_seconds:
            raise AutoControlError(
                f"制限時間超過: {active_seconds:.1f}s > {timeout_seconds:.1f}s "
                f"(安全率={TIME_SAFETY_FACTOR})"
            )

        values, cooling_seconds = cool_motor_if_needed(
            vesc,
            tracker,
            safety,
            logger,
            values,
            remaining_m,
        )
        paused_seconds += cooling_seconds
        if cooling_seconds > 0:
            # 冷却待機時間を停止判定へ含めず、再開直後の誤検知も防ぐ。
            last_progress_time = time.monotonic()

        duty_magnitude = startup_trapezoid_duty_magnitude(
            progress_m,
            remaining_m,
            active_seconds,
            STARTUP_INITIAL_DUTY_PERCENT,
            MOVING_MIN_DUTY_PERCENT,
            maximum_duty_percent,
            STARTUP_RAMP_SECONDS,
            STARTUP_EXIT_DISTANCE_M,
            ACCELERATION_DISTANCE_M,
            DECELERATION_DISTANCE_M,
        )
        commanded_duty = direction_sign * duty_magnitude
        vesc.set_duty_percent(commanded_duty)
        values = vesc.get_values()
        check_vesc_values(values)
        logger.write(
            values,
            tracker,
            phase,
            commanded_duty,
            remaining_m,
            safety,
        )

        if loop_start >= next_status:
            print(
                f"[{phase}] 位置={tracker.position_m:+.3f}m | "
                f"残り={remaining_m:.3f}m | Duty={commanded_duty:+.2f}% | "
                f"RPM={tracker.rpm:+.1f} | "
                f"Motor={get_value(values, 'temp_motor_c'):.1f}℃",
                flush=True,
            )
            next_status = loop_start + 1.0

        sleep_time = 1.0 / CONTROL_RATE_HZ - (time.monotonic() - loop_start)
        if sleep_time > 0:
            time.sleep(sleep_time)


def wait_at_goal(
    vesc: VescUsb,
    tracker: EncoderTracker,
    safety: SafetyMonitor,
    logger: AutoCsvLogger,
    values: Any,
) -> Any:
    """上昇停止地点でブレーキを保持しながら指定秒数待つ。"""

    deadline = time.monotonic() + GOAL_WAIT_SECONDS
    while time.monotonic() < deadline:
        safety.raise_if_tripped()
        vesc.stop_motor()
        values = vesc.get_values()
        check_vesc_values(values)
        tracker.update()
        logger.write(
            values,
            tracker,
            "GOAL_WAIT",
            0.0,
            0.0,
            safety,
        )
        time.sleep(1.0 / CONTROL_RATE_HZ)
    return values


def prompt_target_distance() -> float | None:
    """目標距離を入力し、内容を表示してy/nで最終確認する。"""

    while True:
        text = input("目標上昇距離をm単位で入力してください: ").strip()
        try:
            target_distance_m = float(text)
        except ValueError:
            print("数値を入力してください。例: 5 または 5.5")
            continue
        if target_distance_m <= 0:
            print("0より大きい距離を入力してください")
            continue
        break

    counts_m = counts_per_meter(
        DRIVE_WHEEL_DIAMETER_M,
        ENCODER_PPR,
        ENCODER_QUADRATURE,
    )
    tolerance_m = effective_tolerance_m(
        target_distance_m,
        MAX_POSITION_TOLERANCE_M,
        POSITION_TOLERANCE_RATIO,
    )
    print("-" * 64)
    print(f"目標距離          : {target_distance_m:.3f} m")
    print(f"目標差分          : 約{target_distance_m * counts_m:.0f} count")
    print(f"到着許容差        : {tolerance_m:.3f} m")
    print(
        f"上昇Duty          : 最大"
        f"{UP_DUTY_SIGN * UP_MAX_DUTY_PERCENT:+.2f}%"
    )
    print(
        f"復帰Duty          : 最大"
        f"{RETURN_DUTY_SIGN * RETURN_MAX_DUTY_PERCENT:+.2f}%"
    )
    print(
        "始動Duty          : "
        f"{STARTUP_INITIAL_DUTY_PERCENT:.2f}% → "
        f"{MOVING_MIN_DUTY_PERCENT:.2f}% / {STARTUP_RAMP_SECONDS:.1f} s"
    )
    print(
        "始動完了判定      : "
        f"{STARTUP_EXIT_DISTANCE_M * 1000:.1f} mm移動後に距離台形制御へ移行"
    )
    print(
        "エンコーダ異常判定: "
        f"{MAX_VALID_ENCODER_SPEED_M_S * ENCODER_DELTA_SAFETY_MARGIN:.2f} m/s超で停止"
    )
    print(f"加速/減速距離     : {ACCELERATION_DISTANCE_M:.2f} / {DECELERATION_DISTANCE_M:.2f} m")
    print(f"到着後待機        : {GOAL_WAIT_SECONDS:.1f} s")
    print(
        f"上端front         : {BUMPER_CONFIRM_SECONDS:.1f}秒で停止、"
        f"{UPPER_LIMIT_CONFIRM_SECONDS:.1f}秒連続検知で自動復帰"
    )
    print(
        f"下端back          : {BUMPER_CONFIRM_SECONDS:.1f}秒連続検知で安全停止"
        "（自動復帰なし）"
    )
    print("停止地点から起動時の相対0 mまで自動的に戻ります")
    print("重要: auto時はVESC ToolをUART、またはPPM Control TypeをOffにしてください")
    print("-" * 64)
    answer = input("この内容で開始しますか？ [y/N]: ").strip().lower()
    return target_distance_m if answer in ("y", "yes") else None


def create_log_file(
    stack: ExitStack,
    usb_root_argument: str | None,
    suffix_argument: str | None,
) -> tuple[Any, Path]:
    """USBメモリのlogフォルダへ重複しないCSVを作る。"""

    usb_root = select_usb_root(usb_root_argument)
    log_directory = usb_root / "log"
    log_directory.mkdir(parents=True, exist_ok=True)
    suffix_text = (
        suffix_argument
        if suffix_argument is not None
        else input("ログファイル名への追記（不要ならEnter）: ")
    )
    log_path = unique_log_path(log_directory, sanitize_suffix(suffix_text))
    csv_file = stack.enter_context(
        log_path.open("x", newline="", encoding="utf-8-sig")
    )
    return csv_file, log_path


def main() -> int:
    """自動上昇、5秒停止、自動復帰、CSV保存を順に実行する。"""

    args = build_parser().parse_args()
    if args.list_ports:
        ports = list_serial_ports()
        print("\n".join(ports) if ports else "No serial ports found")
        return 0

    validate_settings()

    vesc: VescUsb | None = None
    logger: AutoCsvLogger | None = None
    tracker: EncoderTracker | None = None
    last_values: Any = None

    with ExitStack() as stack:
        # すべての初期化が終わるまではKill HIGH・ブレーキ作動から始める。
        kill_output = stack.enter_context(
            DigitalOutputDevice(
                VESC_KILL_GPIO,
                active_high=True,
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
                pull_up=False,
                bounce_time=INPUT_BOUNCE_SECONDS,
            )
        )
        back = stack.enter_context(
            Button(
                BACK_BUMPER_GPIO,
                pull_up=False,
                bounce_time=INPUT_BOUNCE_SECONDS,
            )
        )
        emergency = stack.enter_context(
            DigitalInputDevice(
                EMERGENCY_GPIO,
                pull_up=None,
                active_state=False,
                bounce_time=INPUT_BOUNCE_SECONDS,
            )
        )
        safety = SafetyMonitor(front, back, emergency, kill_output, servo)
        # EMは起動直後から監視し、front/backだけ監視開始を遅らせる。
        emergency.when_activated = lambda: safety.trip("EMERGENCY")

        try:
            if emergency.is_active:
                safety.trip("EMERGENCY")
                safety.raise_if_tripped()

            wait_before_bumper_monitoring(safety)
            safety.enable_bumper_monitoring()
            confirm_initial_bumper_state(safety)

            initial_reasons = safety.current_input_reasons()
            if initial_reasons:
                safety.trip("+".join(initial_reasons))
                safety.raise_if_tripped()

            # 指定どおり、実行時にブレーキを解除してから距離を入力する。
            release_brake(servo)
            print("ブレーキを110°へ解除しました。VESC Killは確認完了までHIGHです")
            target_distance_m = prompt_target_distance()
            safety.raise_if_tripped()
            if target_distance_m is None:
                print("開始をキャンセルしました")
                return 0

            counts_m = counts_per_meter(
                DRIVE_WHEEL_DIAMETER_M,
                ENCODER_PPR,
                ENCODER_QUADRATURE,
            )
            tolerance_m = effective_tolerance_m(
                target_distance_m,
                MAX_POSITION_TOLERANCE_M,
                POSITION_TOLERANCE_RATIO,
            )
            csv_file, log_path = create_log_file(
                stack,
                args.usb_root,
                args.suffix,
            )
            logger = AutoCsvLogger(csv_file, target_distance_m, tolerance_m)

            encoder = stack.enter_context(Encoder(quadrature=ENCODER_QUADRATURE))
            baseline = stable_encoder_baseline(encoder)
            tracker = EncoderTracker(encoder, baseline, counts_m)

            vesc = stack.enter_context(
                VescUsb(
                    port=args.port,
                    baudrate=args.baud,
                    timeout=args.timeout,
                )
            )
            last_values = vesc.get_values()
            check_vesc_values(last_values)
            logger.set_vesc_baseline(last_values)
            logger.write(
                last_values,
                tracker,
                "READY",
                0.0,
                target_distance_m,
                safety,
                event="AUTO_CONFIRMED",
            )

            print(f"CSV保存先: {log_path}")
            print(f"USBメモリ: {log_path.parent.parent}")
            print(f"VESCシリアル: {vesc.port}")
            print(f"エンコーダー生値: {baseline}（この値を相対0として使用）")
            print("自動上昇を開始します")
            safety.raise_if_tripped()
            safety.set_mode("UP")
            kill_output.off()

            last_values, up_stop_reason = run_motion_segment(
                "UP",
                vesc,
                tracker,
                safety,
                logger,
                UP_DUTY_SIGN,
                UP_MAX_DUTY_PERCENT,
                target_distance_m,
                tolerance_m,
                False,
                last_values,
            )
            stopped_position_m = abs(tracker.position_m)
            if up_stop_reason == "UPPER_LIMIT":
                print(
                    f"上端停止地点 {stopped_position_m:.3f}m から復帰します"
                )
            else:
                safety.set_mode("NORMAL")
                unexpected_inputs = safety.current_input_reasons()
                if unexpected_inputs:
                    safety.trip("+".join(unexpected_inputs))
                    safety.raise_if_tripped()
                print(
                    f"停止地点 {stopped_position_m:.3f}m で"
                    f"{GOAL_WAIT_SECONDS:.1f}秒待機します"
                )
                last_values = wait_at_goal(
                    vesc,
                    tracker,
                    safety,
                    logger,
                    last_values,
                )

            # 復路は要求距離ではなく、実際の停止地点から相対0まで戻す。
            return_distance_m = abs(tracker.position_m)
            return_tolerance_m = effective_tolerance_m(
                max(return_distance_m, 1e-6),
                MAX_POSITION_TOLERANCE_M,
                POSITION_TOLERANCE_RATIO,
            )
            logger.tolerance_m = return_tolerance_m
            if up_stop_reason == "UPPER_LIMIT":
                safety.prepare_return_from_upper()
            else:
                safety.set_mode("RETURN")
            release_brake(servo)
            safety.raise_if_tripped()
            kill_output.off()
            print(f"初期位置へ復帰します。復帰距離={return_distance_m:.3f}m")
            last_values, _ = run_motion_segment(
                "RETURN",
                vesc,
                tracker,
                safety,
                logger,
                RETURN_DUTY_SIGN,
                RETURN_MAX_DUTY_PERCENT,
                return_distance_m,
                return_tolerance_m,
                True,
                last_values,
            )

            kill_output.on()
            logger.write(
                last_values,
                tracker,
                "COMPLETE",
                0.0,
                abs(tracker.position_m),
                safety,
                event="AUTO_COMPLETE",
            )
            csv_file.flush()
            os.fsync(csv_file.fileno())
            print(f"自動運転完了。CSVを保存しました: {log_path}")
            return 0

        except KeyboardInterrupt:
            message = "KeyboardInterrupt: ユーザーがCtrl+Cで停止しました"
            print(f"\n[ERROR] {message}")
            safety.trip(message)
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
                        event="AUTO_ERROR",
                        read_error=message,
                    )
                except Exception as log_exc:
                    print(f"[ERROR] エラー行をCSVへ保存できません: {log_exc}")
            if logger is not None:
                try:
                    logger.csv_file.flush()
                    os.fsync(logger.csv_file.fileno())
                except Exception as sync_exc:
                    print(f"[ERROR] 異常時CSV同期失敗: {sync_exc}")
            try:
                hold_error_stop(safety)
            except KeyboardInterrupt:
                print("\n安全停止保持を終了します")
            return 1
        finally:
            # 正常・異常にかかわらず、終了時はDuty 0、Kill HIGH、ブレーキ0°。
            if vesc is not None:
                try:
                    send_zero_duty(vesc)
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
