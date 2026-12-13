#!/usr/bin/env python3
"""エンコーダー距離で上昇し、停止地点から初期位置へ自動復帰する。"""

from __future__ import annotations

import argparse
import csv
import math
import os
import threading
import time
from contextlib import ExitStack
from datetime import datetime
from pathlib import Path
from typing import Any

from gpiozero import AngularServo, Button, DigitalInputDevice, DigitalOutputDevice

from config import (
    BACK_BUMPER_GPIO,
    BATTERY_MAX_VOLTAGE_V,
    BATTERY_NOMINAL_VOLTAGE_V,
    BRAKE_APPLIED_ANGLE_DEGREES,
    BRAKE_RELEASED_ANGLE_DEGREES,
    BRAKE_SERVO_MOVE_SECONDS,
    BUMPER_CONFIRM_SECONDS,
    BUMPER_PULL_UP,
    BUMPER_STARTUP_DELAY_SECONDS,
    DRIVE_PULLEY_TEETH,
    DRIVE_WHEEL_DIAMETER_M,
    EMERGENCY_ACTIVE_STATE,
    EMERGENCY_GPIO,
    EMERGENCY_READY_SETTLE_SECONDS,
    ENCODER_PPR,
    ENCODER_QUADRATURE,
    ENCODER_TO_DRIVE_RATIO,
    FRONT_BUMPER_GPIO,
    INPUT_BOUNCE_SECONDS,
    MOTOR_KV_RPM_PER_V,
    MOTOR_PULLEY_TEETH,
    MOTOR_POLE_PAIRS,
    MOTOR_TO_DRIVE_RATIO,
    RETURN_DUTY_SIGN,
    SERVO_GPIO,
    SERVO_MAX_ANGLE_DEGREES,
    SERVO_MAX_PULSE_WIDTH_SECONDS,
    SERVO_MIN_ANGLE_DEGREES,
    SERVO_MIN_PULSE_WIDTH_SECONDS,
    UP_DUTY_SIGN,
    VESC_KILL_ACTIVE_HIGH,
    VESC_KILL_GPIO,
    TWELITE_BAUDRATE,
    TWELITE_SERIAL_PORT,
)
from src.control.motion import (
    counts_per_meter,
    distance_from_counts,
    duty_ramp_distance_m,
    dynamic_encoder_speed_limit_m_s,
    encoder_delta_limit_counts,
    encoder_speed_m_s,
    return_origin_reached,
    slew_limited_duty_magnitude,
    theoretical_peak_duty_percent,
    time_ramp_duty_magnitude,
)
from src.encoder.encoder import Encoder
from src.gpio_factory import configure_gpiozero_for_pigpio
from src.motor_controller.vesc_usb.log_vesc_usb import (
    CSV_HEADER,
    get_value,
    sanitize_suffix,
    select_usb_root,
    telemetry_row,
    unique_log_path,
)
from src.motor_controller.vesc_usb.vesc_usb import VescUsb, list_serial_ports
from src.twelite.auto_telemetry import (
    AUTO_SENSOR_CSV_HEADER,
    AutoTelemetryWorker,
)


# =============================================================================
# Auto運転パラメーター（機体固有値はconfig.py）
# =============================================================================

# 上昇時の最大Duty。通常運転では時間基準でこの値まで上げる。
UP_MAX_DUTY_PERCENT = 10.0
# 初期位置へ復帰するときの最大Duty。
RETURN_MAX_DUTY_PERCENT = 10.0

# 通常運転は2%から開始し、20%/s（20Hzなら約1%/0.05s）で変化させる。
STARTUP_INITIAL_DUTY_PERCENT = 2.0
DUTY_RAMP_UP_PERCENT_PER_SECOND = 20.0
DUTY_RAMP_DOWN_PERCENT_PER_SECOND = 20.0
# 通信待ちが長引いても1周期でDutyが大きく跳ねないよう、計算時間を制限する。
DUTY_RAMP_MAX_DT_SECONDS = 0.10

# KV・電圧・減速比・駆動輪径から求める理論ランプ距離の補正係数。
# 1.0は無負荷理論値。実機ログのランプ中走行距離÷理論距離に合わせて調整する。
DUTY_RAMP_DISTANCE_CORRECTION_FACTOR = 1.0

# 5 mm移動するまでは、エンコーダー異常判定に始動用の固定上限を使う。
STARTUP_ENCODER_LIMIT_EXIT_DISTANCE_M = 0.005

# 復帰は原点手前で止めず、相対0 mへ到達または通過してから停止する。
RETURN_ORIGIN_TOLERANCE_M = 0.0

# 上昇後にブレーキを掛けて待つ時間。
GOAL_WAIT_SECONDS = 5.0

# モーター温度のヒステリシス。70℃で停止し、60℃以下で再開する。
MOTOR_TEMPERATURE_PAUSE_C = 70.0
MOTOR_TEMPERATURE_RESUME_C = 60.0

# 制限時間の計算に使う想定速度と安全率。超過はゴールではなく異常停止。
ESTIMATED_SPEED_M_S = 0.10
TIME_SAFETY_FACTOR = 1.5
MINIMUM_SEGMENT_TIMEOUT_SECONDS = 10.0

# エンコーダー異常値監視。始動中は固定上限、通常走行中はMaxDuty、
# モーターKV、満充電電圧、減速比、駆動輪径から動的に求める。
STARTUP_ENCODER_SPEED_LIMIT_M_S = 1.50
ENCODER_SPEED_SAFETY_MARGIN = 1.5
# 速度上限を超える値はすぐ停止せず、短間隔で3回まで再読する。
# 元の正常範囲へ戻った読取りが2回続けば、最初の値だけをノイズとして破棄する。
ENCODER_ANOMALY_RETRY_COUNT = 3
ENCODER_ANOMALY_REQUIRED_VALID_READS = 2
ENCODER_ANOMALY_RETRY_DELAY_SECONDS = 0.001
BASELINE_SAMPLE_COUNT = 10
BASELINE_MAX_DELTA_COUNTS = 200
STALL_TIMEOUT_SECONDS = 3.0
STALL_PROGRESS_M = 0.005
WRONG_DIRECTION_ALLOWANCE_M = 0.10

# Duty 0確認後に機械ブレーキを掛けるまでのAuto固有設定。
MOTOR_SETTLE_BEFORE_BRAKE_SECONDS = 0.5
DUTY_ZERO_TOLERANCE_PERCENT = 0.5
DUTY_ZERO_CONFIRM_TIMEOUT_SECONDS = 2.0

# front衝突後は低速後退を最大3回試し、スイッチを解除してから通常復帰する。
FRONT_RELEASE_MAX_ATTEMPTS = 3
# 1回の解除試行で後退する最大距離。3回なら合計最大0.15 m。
FRONT_RELEASE_STEP_DISTANCE_M = 0.05
# 解除試行も前進・通常復帰と同じ最大10%にする。
FRONT_RELEASE_MAX_DUTY_PERCENT = 10.0
# 解除試行では2%から最大Dutyまで、この時間をかけてゆっくり上げる。
FRONT_RELEASE_RAMP_SECONDS = 2.0
# 1回の解除試行を打ち切る最大運転時間。冷却待機時間は含めない。
FRONT_RELEASE_TIMEOUT_SECONDS = 3.0
# frontがこの時間連続LOWになれば解除成功とする。
FRONT_RELEASE_CONFIRM_SECONDS = 0.20
# 解除できなかった試行の間に、ブレーキを掛けて待つ時間。
FRONT_RELEASE_PAUSE_SECONDS = 0.50
# 解除試行中に初期位置から逆に離れた場合の許容誤差。
FRONT_RELEASE_WRONG_DIRECTION_ALLOWANCE_M = 0.01

# 制御・記録周期。
CONTROL_RATE_HZ = 20.0
USB_SYNC_INTERVAL_SECONDS = 5.0

# TWELITEテレメトリ。状態・距離は2 Hz、I2Cセンサは1 Hzで送信する。
# UARTや無線、I2Cセンサに異常が起きてもAuto制御は停止しない。
AUTO_TELEMETRY_ENABLED = True
AUTO_TELEMETRY_STATE_RATE_HZ = 2.0
AUTO_TELEMETRY_SENSOR_RATE_HZ = 1.0
# 短時間に無線パケットを集中させないための最小送信間隔。
AUTO_TELEMETRY_PACKET_GAP_SECONDS = 0.10
# TWELITEまたはI2Cセンサを再初期化するまでの待ち時間。
AUTO_TELEMETRY_RECONNECT_SECONDS = 5.0
AUTO_TELEMETRY_SEA_LEVEL_PRESSURE_HPA = 1013.25

# VESCはUSBシリアル、ログは別のUSBメモリとして個別に自動検出する。
DEFAULT_VESC_SERIAL_PORT = "auto"
DEFAULT_USB_MEMORY_ROOT = None
# USB再列挙でttyACM番号が変わった場合、Kill・ブレーキ保持中に再接続する。
VESC_RECONNECT_ATTEMPTS = 10
VESC_RECONNECT_DELAY_SECONDS = 0.5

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
    "session_mode",
    "cycle_number",
    "move_id",
    "remote_command_sequence",
    "requested_direction",
    "requested_distance_m",
    "up_max_duty_percent",
    "down_max_duty_percent",
    "state_transition",
    "confirmation_required",
    *AUTO_SENSOR_CSV_HEADER,
    CSV_HEADER[-1],
]


class AutoControlError(RuntimeError):
    """安全に運転を継続できないときに送出する例外。"""


def normal_encoder_speed_limit_m_s(maximum_duty_percent: float) -> float:
    """通常走行中のエンコーダー許容速度上限をMaxDutyから求める。"""

    return dynamic_encoder_speed_limit_m_s(
        MOTOR_KV_RPM_PER_V,
        BATTERY_MAX_VOLTAGE_V,
        maximum_duty_percent,
        MOTOR_TO_DRIVE_RATIO,
        DRIVE_WHEEL_DIAMETER_M,
        STARTUP_ENCODER_SPEED_LIMIT_M_S,
        ENCODER_SPEED_SAFETY_MARGIN,
    )


def ramp_calculation_voltage_v(values: Any) -> float:
    """ランプ距離計算に使う電圧をVESC値から安全側に選ぶ。"""

    live_voltage = get_value(values, "voltage_in_v")
    if isinstance(live_voltage, (int, float)) and math.isfinite(live_voltage):
        if live_voltage > 0:
            # 電圧降下時に減速距離を過小評価しないよう、公称22.2 V未満にはしない。
            return max(BATTERY_NOMINAL_VOLTAGE_V, float(live_voltage))
    return BATTERY_NOMINAL_VOLTAGE_V


def theoretical_ramp_distance_m(
    start_duty_percent: float,
    end_duty_percent: float,
    ramp_rate_percent_per_second: float,
    voltage_v: float,
) -> float:
    """この機体の設定でDutyランプ中に進む理論距離を求める。"""

    return duty_ramp_distance_m(
        start_duty_percent,
        end_duty_percent,
        ramp_rate_percent_per_second,
        MOTOR_KV_RPM_PER_V,
        voltage_v,
        MOTOR_TO_DRIVE_RATIO,
        DRIVE_WHEEL_DIAMETER_M,
        DUTY_RAMP_DISTANCE_CORRECTION_FACTOR,
    )


class SafetyMonitor:
    """EM・下端・重大異常と、front衝突からの復帰を管理する。"""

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
        self.front_collision_event = threading.Event()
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
            self.handle_front_pressed()
        if front_released_action:
            self.handle_front_released()
        if back_pressed_action:
            self.trip("LOWER_LIMIT_BACK")

    def current_input_reasons(self) -> list[str]:
        """現在作動している安全入力名を返す。"""

        self.poll_bumpers()
        reasons: list[str] = []
        if self.emergency_active:
            reasons.append("EMERGENCY")
        with self._lock:
            if self._front_confirmed:
                reasons.append("FRONT_BUMPER")
            if self._back_confirmed:
                reasons.append("LOWER_LIMIT_BACK")
        return reasons

    @property
    def ready_requested(self) -> bool:
        """GPIO20 HIGHでReadyを要求している間だけTrueを返す。"""

        return not bool(self.kill_output.value)

    @property
    def emergency_active(self) -> bool:
        """Ready要求中にPC817の確認入力がLOWならEM作動と判定する。"""

        return self.ready_requested and self.emergency.is_active

    def handle_emergency_input(self) -> None:
        """GPIO20 LOWによる自己KillをEM押下と誤認しないように監視する。"""

        if self.emergency_active:
            self.trip("EMERGENCY")

    def request_ready(self) -> None:
        """GPIO20をHIGHにし、PC817経由のReady確認後だけ運転を許可する。"""

        if self.event.is_set():
            raise AutoControlError(f"安全停止: {self.reason}")
        # active_high=Falseなのでoff()が物理GPIO20 HIGH（Ready要求）。
        self.kill_output.off()
        time.sleep(EMERGENCY_READY_SETTLE_SECONDS)
        if self.emergency.is_active:
            # EM押下・断線時はPC817がReadyを成立させない。ソフト側もLOWへ戻す。
            self.kill_output.on()
            self.trip("EMERGENCY_NOT_READY")
            raise AutoControlError(f"安全停止: {self.reason}")

    def set_mode(self, mode: str) -> None:
        """front入力の扱いを現在の運転段階に合わせて切り替える。"""

        with self._lock:
            self.mode = mode
            if mode == "UP":
                self.front_collision_event.clear()

    def handle_front_pressed(self) -> None:
        """上昇中のfrontは衝突復帰要求、それ以外は安全停止にする。"""

        should_trip = False
        with self._lock:
            if self.mode == "UP":
                if not self.front_collision_event.is_set():
                    print(
                        "\n[FRONT COLLISION] frontが0.5秒継続。"
                        "Duty 0へ移行します",
                        flush=True,
                    )
                self.front_collision_event.set()
            elif self.mode == "FRONT_RELEASE":
                # 復帰開始時はスイッチから離れるまで押下状態を許容する。
                return
            else:
                should_trip = True
        if should_trip:
            self.trip("FRONT_BUMPER")

    def handle_front_released(self) -> None:
        """衝突解除動作中にfrontスイッチから離れたことを記録する。"""

        with self._lock:
            if self.mode == "FRONT_RELEASE":
                print(
                    "[FRONT RELEASE] frontスイッチのLOWを確認中です",
                    flush=True,
                )

    def prepare_front_release(self) -> None:
        """front押下状態から後退して解除するモードへ切り替える。"""

        with self._lock:
            self.mode = "FRONT_RELEASE"
            self.front_collision_event.clear()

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

    def update(
        self,
        maximum_speed_m_s: float = STARTUP_ENCODER_SPEED_LIMIT_M_S,
    ) -> None:
        """カウントを読み、単発ノイズは再読で除外して継続異常だけ拒否する。"""

        current = self.encoder.read_count()
        now = time.monotonic()
        dt = max(now - self.last_time, 1.0 / CONTROL_RATE_HZ)
        delta = Encoder.count_difference(current, self.raw_count)
        allowed = encoder_delta_limit_counts(
            maximum_speed_m_s,
            self.counts_per_m,
            dt,
            1.0,
        )
        if abs(delta) > allowed:
            first_bad_count = current
            first_bad_delta = delta
            first_bad_allowed = allowed
            retry_details: list[tuple[int, int, float]] = []
            previous_valid_count: int | None = None
            previous_valid_time: float | None = None
            consecutive_valid_reads = 0
            accepted = False

            for _ in range(ENCODER_ANOMALY_RETRY_COUNT):
                if ENCODER_ANOMALY_RETRY_DELAY_SECONDS > 0:
                    time.sleep(ENCODER_ANOMALY_RETRY_DELAY_SECONDS)

                retry_count = self.encoder.read_count()
                retry_time = time.monotonic()
                retry_dt = max(
                    retry_time - self.last_time,
                    1.0 / CONTROL_RATE_HZ,
                )
                retry_delta = Encoder.count_difference(
                    retry_count,
                    self.raw_count,
                )
                retry_allowed = encoder_delta_limit_counts(
                    maximum_speed_m_s,
                    self.counts_per_m,
                    retry_dt,
                    1.0,
                )
                retry_details.append(
                    (retry_count, retry_delta, retry_allowed)
                )

                if abs(retry_delta) > retry_allowed:
                    previous_valid_count = None
                    previous_valid_time = None
                    consecutive_valid_reads = 0
                    continue

                if previous_valid_count is not None and previous_valid_time is not None:
                    pair_dt = max(retry_time - previous_valid_time, 1e-6)
                    pair_delta = Encoder.count_difference(
                        retry_count,
                        previous_valid_count,
                    )
                    pair_allowed = encoder_delta_limit_counts(
                        maximum_speed_m_s,
                        self.counts_per_m,
                        pair_dt,
                        1.0,
                    )
                    if abs(pair_delta) <= pair_allowed:
                        consecutive_valid_reads += 1
                    else:
                        consecutive_valid_reads = 1
                else:
                    consecutive_valid_reads = 1

                previous_valid_count = retry_count
                previous_valid_time = retry_time
                if (
                    consecutive_valid_reads
                    >= ENCODER_ANOMALY_REQUIRED_VALID_READS
                ):
                    current = retry_count
                    now = retry_time
                    dt = retry_dt
                    delta = retry_delta
                    allowed = retry_allowed
                    accepted = True
                    break

            if accepted:
                retry_values = ", ".join(
                    str(value) for value, _, _ in retry_details
                )
                print(
                    "[ENCODER WARNING] 単発の異常読取りを破棄: "
                    f"異常値={first_bad_count}, 再読=[{retry_values}], "
                    f"採用値={current}",
                    flush=True,
                )
            else:
                measured_speed_m_s = abs(
                    encoder_speed_m_s(
                        first_bad_delta,
                        self.counts_per_m,
                        dt,
                    )
                )
                retry_text = ", ".join(
                    f"{value}(差分={retry_delta},許容={retry_allowed:.0f})"
                    for value, retry_delta, retry_allowed in retry_details
                )
                raise AutoControlError(
                    "エンコーダー異常値（再読でも復帰せず）: "
                    f"前回={self.raw_count}, 最初={first_bad_count}, "
                    f"差分={first_bad_delta}, 許容差分={first_bad_allowed:.0f}, "
                    f"推定速度={measured_speed_m_s:.3f}m/s, "
                    f"許容速度={maximum_speed_m_s:.3f}m/s, "
                    f"再読=[{retry_text}]"
                )

        self.relative_count += delta
        self.raw_count = current
        self.last_time = now
        self.rpm = (
            delta
            / (ENCODER_PPR * ENCODER_QUADRATURE * ENCODER_TO_DRIVE_RATIO)
            / dt
            * 60.0
        )


class AutoCsvLogger:
    """VESC・エンコーダー・安全状態を同じCSVへ記録する。"""

    def __init__(
        self,
        csv_file: Any,
        target_distance_m: float,
        tolerance_m: float,
        telemetry: AutoTelemetryWorker | None = None,
        session_mode: str = "LOCAL_AUTO",
    ) -> None:
        self.csv_file = csv_file
        self.writer = csv.writer(csv_file)
        self.writer.writerow(AUTO_CSV_HEADER)
        self.target_distance_m = target_distance_m
        self.tolerance_m = tolerance_m
        self.telemetry = telemetry
        self.telemetry_internal_error_reported = False
        self.remote_context: dict[str, Any] = {
            "session_mode": session_mode,
            "cycle_number": "",
            "move_id": "",
            "remote_command_sequence": "",
            "requested_direction": "",
            "requested_distance_m": "",
            "up_max_duty_percent": "",
            "down_max_duty_percent": "",
            "state_transition": "",
            "confirmation_required": 0,
        }
        self.start_time = time.monotonic()
        self.last_sync = self.start_time
        self.tachometer_start: int | None = None
        self.tachometer_abs_start: int | None = None

    def set_vesc_baseline(self, values: Any) -> None:
        """VESC積算回転数もプログラム開始時を0にする。"""

        self.tachometer_start = get_value(values, "tachometer")
        self.tachometer_abs_start = get_value(values, "tachometer_abs")

    def set_remote_context(self, **values: Any) -> None:
        """遠隔運転固有の列を、次回以降のCSV行へ反映する。"""

        unknown = set(values) - set(self.remote_context)
        if unknown:
            raise KeyError(f"未定義の遠隔ログ項目です: {sorted(unknown)}")
        self.remote_context.update(values)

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
        telemetry_state: str | None = None,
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
        auto_state = telemetry_state or phase
        sensor_values: list[Any] = [None] * len(AUTO_SENSOR_CSV_HEADER)
        if self.telemetry is not None:
            try:
                self.telemetry.update_motion(
                    auto_state,
                    tracker.position_m,
                    remaining_distance_m,
                    commanded_duty_percent,
                    values,
                    event,
                )
                sensor_values = self.telemetry.csv_sensor_values(now)
            except Exception as exc:
                # テレメトリ内部の不具合も安全制御・CSV本体へ波及させない。
                if not self.telemetry_internal_error_reported:
                    print(
                        f"[TELEMETRY WARN] 状態更新失敗: {type(exc).__name__}: "
                        f"{exc}（Auto制御は継続）",
                        flush=True,
                    )
                    self.telemetry_internal_error_reported = True
                self.telemetry = None
        emergency_active = getattr(
            safety,
            "emergency_active",
            not bool(safety.kill_output.value) and safety.emergency.is_active,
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
            int(emergency_active),
            int(safety.event.is_set()),
            safety.reason,
            safety.servo.angle,
            int(bool(safety.kill_output.value)),
            event,
            *self.remote_context.values(),
            *sensor_values,
            base[-1],
        ]
        self.writer.writerow(row)
        # 遷移名は発生した行だけへ記録し、通常サンプルへ残し続けない。
        self.remote_context["state_transition"] = ""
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
    parser.add_argument(
        "--no-telemetry",
        action="store_true",
        help="TWELITE・I2CセンサのAutoテレメトリだけを無効化する",
    )
    parser.add_argument(
        "--twelite-port",
        default=TWELITE_SERIAL_PORT,
        help="TWELITE UARTポート",
    )
    parser.add_argument(
        "--twelite-baud",
        type=int,
        default=TWELITE_BAUDRATE,
        help="TWELITE UARTボーレート",
    )
    parser.add_argument("--list-ports", action="store_true")
    return parser


def validate_settings() -> None:
    """上部のAuto運転パラメーターに危険な矛盾がないか確認する。"""

    if not (
        0
        < STARTUP_INITIAL_DUTY_PERCENT
        <= UP_MAX_DUTY_PERCENT
        <= 100
    ):
        raise ValueError("上昇側の始動/走行/MAX Duty設定が不正です")
    if not (
        0
        < STARTUP_INITIAL_DUTY_PERCENT
        <= RETURN_MAX_DUTY_PERCENT
        <= 100
    ):
        raise ValueError("復帰側の始動/走行/MAX Duty設定が不正です")
    if (
        DUTY_RAMP_UP_PERCENT_PER_SECOND <= 0
        or DUTY_RAMP_DOWN_PERCENT_PER_SECOND <= 0
        or DUTY_RAMP_MAX_DT_SECONDS <= 0
    ):
        raise ValueError("Duty変化速度と計算時間上限は0より大きくしてください")
    if DUTY_RAMP_DISTANCE_CORRECTION_FACTOR <= 0:
        raise ValueError("ランプ距離補正係数は0より大きくしてください")
    if STARTUP_ENCODER_LIMIT_EXIT_DISTANCE_M < 0:
        raise ValueError("始動判定距離は0以上にしてください")
    if UP_DUTY_SIGN not in (-1.0, 1.0) or RETURN_DUTY_SIGN != -UP_DUTY_SIGN:
        raise ValueError("上昇Dutyと復帰Dutyは逆符号にしてください")
    if RETURN_ORIGIN_TOLERANCE_M < 0:
        raise ValueError("復帰原点判定幅は0以上にしてください")
    if MOTOR_TEMPERATURE_RESUME_C >= MOTOR_TEMPERATURE_PAUSE_C:
        raise ValueError("温度再開値は一時停止値より低くしてください")
    if ESTIMATED_SPEED_M_S <= 0 or TIME_SAFETY_FACTOR < 1:
        raise ValueError("想定速度は正、時間安全率は1以上にしてください")
    if CONTROL_RATE_HZ <= 0 or STARTUP_ENCODER_SPEED_LIMIT_M_S <= 0:
        raise ValueError("制御周期とエンコーダー最大速度は正にしてください")
    if (
        AUTO_TELEMETRY_STATE_RATE_HZ <= 0
        or AUTO_TELEMETRY_SENSOR_RATE_HZ <= 0
        or AUTO_TELEMETRY_PACKET_GAP_SECONDS < 0
        or AUTO_TELEMETRY_RECONNECT_SECONDS <= 0
    ):
        raise ValueError("Autoテレメトリ周期・再接続設定が不正です")
    if ENCODER_SPEED_SAFETY_MARGIN < 1:
        raise ValueError("エンコーダー速度安全率は1以上にしてください")
    if ENCODER_ANOMALY_RETRY_COUNT < ENCODER_ANOMALY_REQUIRED_VALID_READS:
        raise ValueError("エンコーダー再読回数は正常確認回数以上にしてください")
    if ENCODER_ANOMALY_REQUIRED_VALID_READS < 2:
        raise ValueError("エンコーダー正常確認回数は2回以上にしてください")
    if ENCODER_ANOMALY_RETRY_DELAY_SECONDS < 0:
        raise ValueError("エンコーダー再読待ち時間は0以上にしてください")
    if VESC_RECONNECT_ATTEMPTS < 1:
        raise ValueError("VESC通信確認回数は1回以上にしてください")
    if VESC_RECONNECT_DELAY_SECONDS < 0:
        raise ValueError("VESC再接続待ち時間は0以上にしてください")
    if BUMPER_STARTUP_DELAY_SECONDS < 0:
        raise ValueError("バンパー監視開始待ち時間は0以上にしてください")
    if BUMPER_CONFIRM_SECONDS < 0:
        raise ValueError("バンパー連続確認時間は0以上にしてください")
    if FRONT_RELEASE_MAX_ATTEMPTS < 1:
        raise ValueError("front解除試行回数は1回以上にしてください")
    if FRONT_RELEASE_STEP_DISTANCE_M <= 0:
        raise ValueError("front解除試行距離は0より大きくしてください")
    if not (
        STARTUP_INITIAL_DUTY_PERCENT
        <= FRONT_RELEASE_MAX_DUTY_PERCENT
        <= 100
    ):
        raise ValueError("front解除Duty設定が不正です")
    if FRONT_RELEASE_RAMP_SECONDS < 0 or FRONT_RELEASE_TIMEOUT_SECONDS <= 0:
        raise ValueError("front解除時間設定が不正です")
    if FRONT_RELEASE_CONFIRM_SECONDS < 0 or FRONT_RELEASE_PAUSE_SECONDS < 0:
        raise ValueError("front解除確認・待機時間は0以上にしてください")
    if FRONT_RELEASE_WRONG_DIRECTION_ALLOWANCE_M < 0:
        raise ValueError("front解除の逆方向許容誤差は0以上にしてください")


def wait_before_bumper_monitoring(safety: SafetyMonitor) -> None:
    """Kill・ブレーキを維持し、EMだけ監視して起動ノイズを待つ。"""

    print(
        f"バンパー監視は{BUMPER_STARTUP_DELAY_SECONDS:.1f}秒後に開始します。"
        "待機中はKill作動（GPIO20 LOW）・ブレーキ0°です"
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
        "[SAFETY STOP] Kill作動（GPIO20 LOW）・ブレーキ0°を保持しています。\n"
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

    if safety.front_collision_event.is_set():
        # 冷却中にfront衝突を検知した場合、解除せず衝突処理へ渡す。
        print("[COOLING] front衝突検知中のためブレーキを保持します")
        return values, time.monotonic() - cooling_start

    release_brake(safety.servo)
    print("[COOLING] 冷却完了。運転を再開します")
    return values, time.monotonic() - cooling_start


def release_front_collision(
    vesc: VescUsb,
    tracker: EncoderTracker,
    safety: SafetyMonitor,
    logger: AutoCsvLogger,
    values: Any,
    remaining_distance_m: float,
) -> Any:
    """front衝突後に少しずつ後退し、解除後は通常復帰へ引き渡す。"""

    collision_position_m = abs(tracker.position_m)
    values = stop_and_apply_brake(vesc, safety.servo)
    safety.kill_output.on()
    safety.prepare_front_release()
    logger.write(
        values,
        tracker,
        "FRONT_COLLISION_STOP",
        0.0,
        remaining_distance_m,
        safety,
        event="FRONT_COLLISION_STOP",
    )
    print(
        f"[FRONT COLLISION] 衝突位置={collision_position_m:.3f}m。"
        f"最大{FRONT_RELEASE_MAX_ATTEMPTS}回の解除動作を開始します",
        flush=True,
    )

    normal_speed_limit_m_s = normal_encoder_speed_limit_m_s(
        FRONT_RELEASE_MAX_DUTY_PERCENT
    )
    total_release_distance_m = 0.0

    for attempt in range(1, FRONT_RELEASE_MAX_ATTEMPTS + 1):
        attempt_start_position_m = abs(tracker.position_m)
        attempt_started_at = time.monotonic()
        cooling_seconds = 0.0
        front_low_started_at: float | None = None
        next_status = attempt_started_at

        print(
            f"[FRONT RELEASE] 試行 {attempt}/{FRONT_RELEASE_MAX_ATTEMPTS}: "
            f"最大{FRONT_RELEASE_STEP_DISTANCE_M:.3f}m、"
            f"最大Duty {FRONT_RELEASE_MAX_DUTY_PERCENT:.1f}%",
            flush=True,
        )
        safety.request_ready()
        release_brake(safety.servo)
        safety.raise_if_tripped()

        while True:
            loop_start = time.monotonic()
            safety.raise_if_tripped()
            active_seconds = max(
                0.0,
                loop_start - attempt_started_at - cooling_seconds,
            )
            encoder_speed_limit_m_s = (
                STARTUP_ENCODER_SPEED_LIMIT_M_S
                if active_seconds < FRONT_RELEASE_RAMP_SECONDS
                else normal_speed_limit_m_s
            )
            tracker.update(encoder_speed_limit_m_s)

            current_position_m = abs(tracker.position_m)
            signed_progress_m = attempt_start_position_m - current_position_m
            if signed_progress_m < -FRONT_RELEASE_WRONG_DIRECTION_ALLOWANCE_M:
                raise AutoControlError(
                    "front解除動作の方向が逆です: "
                    f"開始={attempt_start_position_m:.3f}m, "
                    f"現在={current_position_m:.3f}m"
                )
            attempt_progress_m = max(0.0, signed_progress_m)

            # LOWを検出したらDuty 0で停止したまま、連続時間を確認する。
            if not safety.front.is_pressed:
                vesc.stop_motor()
                values = vesc.get_values()
                check_vesc_values(values)
                if front_low_started_at is None:
                    front_low_started_at = loop_start
                logger.write(
                    values,
                    tracker,
                    f"FRONT_RELEASE_{attempt}",
                    0.0,
                    remaining_distance_m,
                    safety,
                    event="FRONT_RELEASE_LOW_CONFIRM",
                )
                if (
                    loop_start - front_low_started_at
                    >= FRONT_RELEASE_CONFIRM_SECONDS
                ):
                    values = stop_and_apply_brake(vesc, safety.servo)
                    safety.kill_output.on()
                    safety.set_mode("RETURN")
                    total_release_distance_m += attempt_progress_m
                    logger.write(
                        values,
                        tracker,
                        "FRONT_RELEASED",
                        0.0,
                        remaining_distance_m,
                        safety,
                        event=f"FRONT_RELEASED_ATTEMPT_{attempt}",
                    )
                    print(
                        f"[FRONT RELEASE] 試行{attempt}で解除成功。"
                        f"解除後位置={abs(tracker.position_m):.3f}m",
                        flush=True,
                    )
                    return values
                time.sleep(1.0 / CONTROL_RATE_HZ)
                continue

            front_low_started_at = None

            # 70℃で停止・冷却し、60℃以下になったら同じ試行を再開する。
            values, cooled = cool_motor_if_needed(
                vesc,
                tracker,
                safety,
                logger,
                values,
                remaining_distance_m,
            )
            if cooled > 0:
                cooling_seconds += cooled
                continue

            distance_reached = (
                attempt_progress_m >= FRONT_RELEASE_STEP_DISTANCE_M
            )
            time_reached = active_seconds >= FRONT_RELEASE_TIMEOUT_SECONDS
            if distance_reached or time_reached:
                values = stop_and_apply_brake(vesc, safety.servo)
                safety.kill_output.on()
                total_release_distance_m += attempt_progress_m
                logger.write(
                    values,
                    tracker,
                    f"FRONT_RELEASE_{attempt}_FAILED",
                    0.0,
                    remaining_distance_m,
                    safety,
                    event=f"FRONT_RELEASE_ATTEMPT_{attempt}_FAILED",
                )
                print(
                    f"[FRONT RELEASE] 試行{attempt}で解除できませんでした。"
                    f"移動={attempt_progress_m:.3f}m, "
                    f"運転={active_seconds:.1f}s",
                    flush=True,
                )
                break

            duty_magnitude = time_ramp_duty_magnitude(
                active_seconds,
                STARTUP_INITIAL_DUTY_PERCENT,
                FRONT_RELEASE_MAX_DUTY_PERCENT,
                FRONT_RELEASE_RAMP_SECONDS,
            )
            commanded_duty = RETURN_DUTY_SIGN * duty_magnitude
            vesc.set_duty_percent(commanded_duty)
            values = vesc.get_values()
            check_vesc_values(values)
            logger.write(
                values,
                tracker,
                f"FRONT_RELEASE_{attempt}",
                commanded_duty,
                remaining_distance_m,
                safety,
            )
            if loop_start >= next_status:
                print(
                    f"[FRONT RELEASE {attempt}] "
                    f"移動={attempt_progress_m:.3f}/"
                    f"{FRONT_RELEASE_STEP_DISTANCE_M:.3f}m | "
                    f"Duty={commanded_duty:+.2f}% | "
                    f"Motor={get_value(values, 'temp_motor_c'):.1f}℃",
                    flush=True,
                )
                next_status = loop_start + 0.5

            sleep_time = (
                1.0 / CONTROL_RATE_HZ - (time.monotonic() - loop_start)
            )
            if sleep_time > 0:
                time.sleep(sleep_time)

        if attempt < FRONT_RELEASE_MAX_ATTEMPTS:
            print(
                f"[FRONT RELEASE] ブレーキを保持して"
                f"{FRONT_RELEASE_PAUSE_SECONDS:.1f}秒待機します",
                flush=True,
            )
            time.sleep(FRONT_RELEASE_PAUSE_SECONDS)

    raise AutoControlError(
        f"FRONT_NOT_RELEASED_AFTER_{FRONT_RELEASE_MAX_ATTEMPTS}_ATTEMPTS: "
        f"解除動作合計={total_release_distance_m:.3f}m"
    )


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
    """1区間を時間基準Dutyで動かし、距離・温度・安全入力を監視する。"""

    start_time = time.monotonic()
    paused_seconds = 0.0
    timeout_seconds = max(
        MINIMUM_SEGMENT_TIMEOUT_SECONDS,
        segment_distance_m / ESTIMATED_SPEED_M_S * TIME_SAFETY_FACTOR,
    )
    start_position_from_zero = tracker.position_m
    start_distance_from_zero = abs(start_position_from_zero)
    best_progress_m = 0.0
    last_progress_time = start_time
    next_status = start_time
    values = initial_values
    current_duty_magnitude = STARTUP_INITIAL_DUTY_PERCENT
    last_duty_update_time = start_time
    startup_encoder_limit_complete = False
    deceleration_latched = False
    normal_speed_limit_m_s = normal_encoder_speed_limit_m_s(
        maximum_duty_percent
    )

    while True:
        loop_start = time.monotonic()
        safety.raise_if_tripped()

        if phase == "UP" and safety.front_collision_event.is_set():
            distance_from_zero = abs(tracker.position_m)
            remaining_m = max(0.0, segment_distance_m - distance_from_zero)
            values = release_front_collision(
                vesc,
                tracker,
                safety,
                logger,
                values,
                remaining_m,
            )
            return values, "FRONT_COLLISION"

        active_seconds = max(0.0, loop_start - start_time - paused_seconds)
        distance_before_update_m = abs(tracker.position_m)
        if return_to_zero:
            progress_before_update_m = max(
                0.0,
                start_distance_from_zero - distance_before_update_m,
            )
        else:
            progress_before_update_m = distance_before_update_m

        # 5 mm進んだ後は、Max Duty未到達の三角プロファイルでも通常上限へ移る。
        if (
            progress_before_update_m >= STARTUP_ENCODER_LIMIT_EXIT_DISTANCE_M
        ):
            startup_encoder_limit_complete = True
        startup_limit_active = not startup_encoder_limit_complete
        encoder_speed_limit_m_s = (
            STARTUP_ENCODER_SPEED_LIMIT_M_S
            if startup_limit_active
            else normal_speed_limit_m_s
        )
        tracker.update(encoder_speed_limit_m_s)

        current_position_m = tracker.position_m
        distance_from_zero = abs(current_position_m)
        origin_reached = False
        if return_to_zero:
            # 高速で原点をまたいでも停止判定を取りこぼさないよう、
            # 開始位置と同じ側の許容範囲へ入るか原点を通過したら到着とする。
            origin_reached = return_origin_reached(
                start_position_from_zero,
                current_position_m,
                tolerance_m,
            )
            remaining_m = distance_from_zero
            progress_m = max(0.0, start_distance_from_zero - remaining_m)
            if (
                not origin_reached
                and remaining_m
                > start_distance_from_zero + WRONG_DIRECTION_ALLOWANCE_M
            ):
                raise AutoControlError(
                    "復帰方向が逆です。初期位置から離れています: "
                    f"開始={start_distance_from_zero:.3f}m, 現在={remaining_m:.3f}m"
                )
        else:
            progress_m = distance_from_zero
            remaining_m = max(0.0, segment_distance_m - progress_m)

        # 復帰は低Dutyで原点手前に止まらないよう、減速せず原点まで進む。
        # 原点へ到達した時点でDuty 0を確認し、機械ブレーキを掛ける。
        if return_to_zero and origin_reached:
            values = stop_and_apply_brake(vesc, safety.servo)
            logger.write(
                values,
                tracker,
                phase,
                0.0,
                remaining_m,
                safety,
                event=f"{phase}_ORIGIN",
                telemetry_state="RETURN_STOP",
            )
            print(
                f"[{phase}] 原点到着: 位置={tracker.position_m:.3f}m"
            )
            return values, "ORIGIN_REACHED"

        # 上昇の減速開始後は、位置を追い込まずDuty 0まで下げ切る。
        # そのため、この短い区間では停止判定を使わない。
        if return_to_zero or not deceleration_latched:
            if progress_m >= best_progress_m + STALL_PROGRESS_M:
                best_progress_m = progress_m
                last_progress_time = loop_start
            elif loop_start - last_progress_time > STALL_TIMEOUT_SECONDS:
                raise AutoControlError(
                    f"エンコーダー位置が{STALL_TIMEOUT_SECONDS:.1f}秒以上進んでいません"
                )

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
            # 冷却中はDuty 0・ブレーキ作動のため、2%から再加速する。
            current_duty_magnitude = STARTUP_INITIAL_DUTY_PERCENT
            last_duty_update_time = time.monotonic()
            startup_encoder_limit_complete = False
            if phase == "UP" and safety.front_collision_event.is_set():
                # 冷却中にfrontを検知した場合はDutyを再指令せず、
                # 次のループで衝突解除処理へ移る。
                continue

        deceleration_started_this_loop = False
        if not return_to_zero:
            # 上昇だけ、現在Dutyから0%までの理論ランプ距離で減速を開始する。
            # 開始後は位置に関係なくDuty 0まで下げ切り、停止地点を採用する。
            ramp_voltage_v = ramp_calculation_voltage_v(values)
            required_deceleration_distance_m = theoretical_ramp_distance_m(
                current_duty_magnitude,
                0.0,
                DUTY_RAMP_DOWN_PERCENT_PER_SECOND,
                ramp_voltage_v,
            )
            if (
                not deceleration_latched
                and remaining_m <= required_deceleration_distance_m
            ):
                deceleration_latched = True
                deceleration_started_this_loop = True
                print(
                    f"[{phase}] 理論減速開始: 残り={remaining_m:.3f}m、"
                    f"必要距離={required_deceleration_distance_m:.3f}m、"
                    f"Duty={current_duty_magnitude:.2f}%、"
                    f"計算電圧={ramp_voltage_v:.1f}V",
                    flush=True,
                )
        duty_update_time = time.monotonic()
        duty_elapsed_seconds = min(
            max(0.0, duty_update_time - last_duty_update_time),
            DUTY_RAMP_MAX_DT_SECONDS,
        )
        target_duty_magnitude = (
            0.0
            if not return_to_zero and deceleration_latched
            else maximum_duty_percent
        )
        current_duty_magnitude = slew_limited_duty_magnitude(
            current_duty_magnitude,
            target_duty_magnitude,
            duty_elapsed_seconds,
            DUTY_RAMP_UP_PERCENT_PER_SECOND,
            DUTY_RAMP_DOWN_PERCENT_PER_SECOND,
        )
        last_duty_update_time = duty_update_time
        commanded_duty = direction_sign * current_duty_magnitude
        vesc.set_duty_percent(commanded_duty)
        values = vesc.get_values()
        check_vesc_values(values)
        if return_to_zero:
            telemetry_state = (
                "RETURN_ACCEL"
                if current_duty_magnitude < maximum_duty_percent - 1e-9
                else "RETURN_CRUISE"
            )
        elif deceleration_latched:
            telemetry_state = "UP_DECEL"
        else:
            telemetry_state = (
                "UP_ACCEL"
                if current_duty_magnitude < maximum_duty_percent - 1e-9
                else "UP_CRUISE"
            )
        logger.write(
            values,
            tracker,
            phase,
            commanded_duty,
            remaining_m,
            safety,
            event=(
                f"{phase}_DECEL_START"
                if deceleration_started_this_loop
                else ""
            ),
            telemetry_state=telemetry_state,
        )

        if (
            not return_to_zero
            and deceleration_latched
            and current_duty_magnitude <= 1e-9
        ):
            values = stop_and_apply_brake(vesc, safety.servo)
            logger.write(
                values,
                tracker,
                phase,
                0.0,
                remaining_m,
                safety,
                event=f"{phase}_RAMP_ZERO",
                telemetry_state="UP_STOP",
            )
            target_error_m = segment_distance_m - abs(tracker.position_m)
            print(
                f"[{phase}] Duty 0到達: 位置={tracker.position_m:.3f}m、"
                f"目標差={target_error_m:+.3f}m",
                flush=True,
            )
            return values, "DUTY_RAMP_ZERO"

        if loop_start >= next_status:
            print(
                f"[{phase}] 位置={tracker.position_m:+.3f}m | "
                f"残り={remaining_m:.3f}m | Duty={commanded_duty:+.2f}% | "
                f"Profile={'DECEL' if deceleration_latched else 'ACCEL/CRUISE'} | "
                f"RPM={tracker.rpm:+.1f} | "
                f"Motor={get_value(values, 'temp_motor_c'):.1f}℃",
                flush=True,
            )
            next_status = loop_start + 1.0

        sleep_time = 1.0 / CONTROL_RATE_HZ - (time.monotonic() - loop_start)
        if sleep_time > 0:
            time.sleep(sleep_time)


def wait_at_goal(
    tracker: EncoderTracker,
    safety: SafetyMonitor,
    logger: AutoCsvLogger,
    values: Any,
) -> Any:
    """Kill・ブレーキを保持し、VESCへアクセスせず指定秒数待つ。"""

    safety.kill_output.on()
    safety.servo.angle = BRAKE_APPLIED_ANGLE_DEGREES
    deadline = time.monotonic() + GOAL_WAIT_SECONDS
    while time.monotonic() < deadline:
        safety.raise_if_tripped()
        tracker.update()
        logger.write(
            None,
            tracker,
            "GOAL_WAIT",
            0.0,
            0.0,
            safety,
            event="GOAL_WAIT_USB_POLL_PAUSED",
            read_error="VESC polling intentionally paused during brake hold",
        )
        time.sleep(1.0 / CONTROL_RATE_HZ)
    return values


def ensure_vesc_ready_for_return(
    vesc: VescUsb,
    tracker: EncoderTracker,
    safety: SafetyMonitor,
    logger: AutoCsvLogger,
) -> Any:
    """Kill・ブレーキ保持中にVESC通信を確認し、必要なら再接続する。"""

    safety.kill_output.on()
    safety.servo.angle = BRAKE_APPLIED_ANGLE_DEGREES
    last_error: Exception | None = None

    for attempt in range(1, VESC_RECONNECT_ATTEMPTS + 1):
        safety.raise_if_tripped()
        try:
            if attempt > 1:
                port = vesc.reconnect()
                print(
                    f"[VESC RECONNECT] 試行{attempt}: {port}を開きました",
                    flush=True,
                )
            values = vesc.get_values()
            check_vesc_values(values)
            event = (
                "VESC_READY_WITHOUT_RECONNECT"
                if attempt == 1
                else f"VESC_RECONNECTED_ATTEMPT_{attempt}"
            )
            logger.write(
                values,
                tracker,
                "RETURN_READY",
                0.0,
                abs(tracker.position_m),
                safety,
                event=event,
            )
            print(
                f"[VESC RECONNECT] 復帰前通信確認完了: {vesc.port}",
                flush=True,
            )
            return values
        except (OSError, TimeoutError, ValueError) as exc:
            last_error = exc
            logger.write(
                None,
                tracker,
                "RETURN_READY",
                0.0,
                abs(tracker.position_m),
                safety,
                event=f"VESC_RECONNECT_RETRY_{attempt}",
                read_error=f"{type(exc).__name__}: {exc}",
            )
            print(
                f"[VESC RECONNECT] 試行{attempt}/"
                f"{VESC_RECONNECT_ATTEMPTS}失敗: "
                f"{type(exc).__name__}: {exc}",
                flush=True,
            )
            try:
                vesc.close()
            except OSError:
                pass
            if attempt < VESC_RECONNECT_ATTEMPTS:
                time.sleep(VESC_RECONNECT_DELAY_SECONDS)

    raise AutoControlError(
        "VESC USBを再接続できないため復帰を開始しません: "
        f"{type(last_error).__name__}: {last_error}"
    )


def prompt_target_distance(telemetry_enabled: bool = True) -> float | None:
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
        ENCODER_TO_DRIVE_RATIO,
    )
    tolerance_m = RETURN_ORIGIN_TOLERANCE_M
    up_encoder_limit_m_s = normal_encoder_speed_limit_m_s(
        UP_MAX_DUTY_PERCENT
    )
    return_encoder_limit_m_s = normal_encoder_speed_limit_m_s(
        RETURN_MAX_DUTY_PERCENT
    )
    available_distance_m = target_distance_m

    def ramp_profile_summary(
        maximum_duty_percent: float,
    ) -> tuple[float, float, float, str]:
        acceleration_distance_m = theoretical_ramp_distance_m(
            STARTUP_INITIAL_DUTY_PERCENT,
            maximum_duty_percent,
            DUTY_RAMP_UP_PERCENT_PER_SECOND,
            BATTERY_NOMINAL_VOLTAGE_V,
        )
        deceleration_distance_m = theoretical_ramp_distance_m(
            maximum_duty_percent,
            0.0,
            DUTY_RAMP_DOWN_PERCENT_PER_SECOND,
            BATTERY_NOMINAL_VOLTAGE_V,
        )
        peak_duty_percent = theoretical_peak_duty_percent(
            available_distance_m,
            STARTUP_INITIAL_DUTY_PERCENT,
            maximum_duty_percent,
            DUTY_RAMP_UP_PERCENT_PER_SECOND,
            DUTY_RAMP_DOWN_PERCENT_PER_SECOND,
            MOTOR_KV_RPM_PER_V,
            BATTERY_NOMINAL_VOLTAGE_V,
            MOTOR_TO_DRIVE_RATIO,
            DRIVE_WHEEL_DIAMETER_M,
            DUTY_RAMP_DISTANCE_CORRECTION_FACTOR,
        )
        if peak_duty_percent < maximum_duty_percent - 1e-9:
            profile = f"三角（理論ピーク{peak_duty_percent:.2f}%）"
        else:
            cruise_distance_m = max(
                0.0,
                available_distance_m
                - acceleration_distance_m
                - deceleration_distance_m,
            )
            profile = f"台形（理論巡航距離{cruise_distance_m:.2f}m）"
        return (
            acceleration_distance_m,
            deceleration_distance_m,
            peak_duty_percent,
            profile,
        )

    up_accel_m, up_decel_m, _, up_profile = ramp_profile_summary(
        UP_MAX_DUTY_PERCENT
    )
    print("-" * 64)
    print(f"目標距離          : {target_distance_m:.3f} m")
    print(f"目標差分          : 約{target_distance_m * counts_m:.0f} count")
    print(f"復帰原点判定幅    : {tolerance_m:.3f} m")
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
        f"最大Duty（上昇率 {DUTY_RAMP_UP_PERCENT_PER_SECOND:.1f}%/s）"
    )
    print(
        "Duty変化目安      : "
        f"約{DUTY_RAMP_UP_PERCENT_PER_SECOND / CONTROL_RATE_HZ:.2f}%/"
        f"{1.0 / CONTROL_RATE_HZ:.2f}s、下降も"
        f"{DUTY_RAMP_DOWN_PERCENT_PER_SECOND:.1f}%/s"
    )
    print(
        "上昇ランプ距離    : "
        f"加速{up_accel_m:.2f}m / 減速{up_decel_m:.2f}m、{up_profile}"
    )
    print(
        "復帰停止条件      : "
        "低Dutyへ減速せず、起動時の相対0m到達でDuty 0"
    )
    print(
        "ランプ距離計算    : "
        f"公称{BATTERY_NOMINAL_VOLTAGE_V:.1f}V、補正係数"
        f"{DUTY_RAMP_DISTANCE_CORRECTION_FACTOR:.2f}"
        "（運転中はVESC実測電圧を使用）"
    )
    print(
        "始動速度上限      : "
        f"固定 {STARTUP_ENCODER_SPEED_LIMIT_M_S:.2f} m/s"
    )
    print(
        "走行速度上限      : "
        f"上昇 {up_encoder_limit_m_s:.2f} / "
        f"復帰 {return_encoder_limit_m_s:.2f} m/s（MaxDuty連動）"
    )
    print(
        "駆動減速比        : "
        f"{MOTOR_TO_DRIVE_RATIO:.4f}"
        f"（{DRIVE_PULLEY_TEETH}/{MOTOR_PULLEY_TEETH}）"
    )
    print(f"到着後待機        : {GOAL_WAIT_SECONDS:.1f} s")
    print(
        f"front衝突         : {BUMPER_CONFIRM_SECONDS:.1f}秒で停止、"
        f"{FRONT_RELEASE_STEP_DISTANCE_M:.2f}mずつ最大"
        f"{FRONT_RELEASE_MAX_ATTEMPTS}回解除を試行"
    )
    print(
        "front解除Duty     : "
        f"最大{FRONT_RELEASE_MAX_DUTY_PERCENT:.2f}%、解除後は初期位置へ復帰"
    )
    print(
        f"下端back          : {BUMPER_CONFIRM_SECONDS:.1f}秒連続検知で安全停止"
        "（自動復帰なし）"
    )
    print(
        f"モーター温度      : {MOTOR_TEMPERATURE_PAUSE_C:.0f}℃で待機、"
        f"{MOTOR_TEMPERATURE_RESUME_C:.0f}℃以下で同じ処理を再開"
    )
    print("停止地点から起動時の相対0 mまで自動的に戻ります")
    if telemetry_enabled:
        print(
            "TWELITE送信       : "
            f"状態・距離 {AUTO_TELEMETRY_STATE_RATE_HZ:.1f} Hz / "
            f"センサ {AUTO_TELEMETRY_SENSOR_RATE_HZ:.1f} Hz"
        )
        print("無線・センサ異常  : Auto制御を止めず、再接続を試行")
    else:
        print("TWELITE送信       : 無効")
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
    telemetry: AutoTelemetryWorker | None = None

    with ExitStack() as stack:
        # ソフトウェアPWMによるサーボのぴくつきを避けるためpigpioを使う。
        gpio_factory = configure_gpiozero_for_pigpio()
        stack.callback(gpio_factory.close)

        # 初期化中はKill作動（GPIO20 LOW）・ブレーキ作動から始める。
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
                bounce_time=INPUT_BOUNCE_SECONDS,
            )
        )
        back = stack.enter_context(
            Button(
                BACK_BUMPER_GPIO,
                pull_up=BUMPER_PULL_UP,
                bounce_time=INPUT_BOUNCE_SECONDS,
            )
        )
        emergency = stack.enter_context(
            DigitalInputDevice(
                EMERGENCY_GPIO,
                pull_up=None,
                active_state=EMERGENCY_ACTIVE_STATE,
                bounce_time=INPUT_BOUNCE_SECONDS,
            )
        )
        safety = SafetyMonitor(front, back, emergency, kill_output, servo)
        # GPIO20 HIGH中だけEM入力を監視し、front/backは開始を遅らせる。
        emergency.when_activated = safety.handle_emergency_input

        try:
            # GPIO20 LOW中はGPIO12もLOWになる回路。ブレーキを保持したまま
            # 一度Readyを要求し、PC817経由でEM解除を確認してからLOWへ戻す。
            safety.request_ready()
            kill_output.on()

            wait_before_bumper_monitoring(safety)
            safety.enable_bumper_monitoring()
            confirm_initial_bumper_state(safety)

            initial_reasons = safety.current_input_reasons()
            if initial_reasons:
                safety.trip("+".join(initial_reasons))
                safety.raise_if_tripped()

            # 距離入力・確認中に自重で下降しないよう、ブレーキを保持する。
            print(
                "目標入力・開始確認中はKill作動（GPIO20 LOW）・"
                "ブレーキ0°を保持します"
            )
            telemetry_requested = AUTO_TELEMETRY_ENABLED and not args.no_telemetry
            target_distance_m = prompt_target_distance(telemetry_requested)
            safety.raise_if_tripped()
            if target_distance_m is None:
                print("開始をキャンセルしました")
                return 0

            counts_m = counts_per_meter(
                DRIVE_WHEEL_DIAMETER_M,
                ENCODER_PPR,
                ENCODER_QUADRATURE,
                ENCODER_TO_DRIVE_RATIO,
            )
            tolerance_m = RETURN_ORIGIN_TOLERANCE_M
            csv_file, log_path = create_log_file(
                stack,
                args.usb_root,
                args.suffix,
            )
            if telemetry_requested:
                try:
                    telemetry = AutoTelemetryWorker(
                        port=args.twelite_port,
                        baudrate=args.twelite_baud,
                        state_rate_hz=AUTO_TELEMETRY_STATE_RATE_HZ,
                        sensor_rate_hz=AUTO_TELEMETRY_SENSOR_RATE_HZ,
                        minimum_packet_gap_seconds=(
                            AUTO_TELEMETRY_PACKET_GAP_SECONDS
                        ),
                        reconnect_seconds=AUTO_TELEMETRY_RECONNECT_SECONDS,
                        sea_level_pressure_hpa=(
                            AUTO_TELEMETRY_SEA_LEVEL_PRESSURE_HPA
                        ),
                    )
                    telemetry.start()
                    stack.callback(telemetry.stop)
                except Exception as telemetry_exc:
                    # テレメトリ起動自体に失敗してもAuto運転は継続する。
                    if telemetry is not None:
                        telemetry.stop()
                    telemetry = None
                    print(
                        "[TELEMETRY WARN] 起動失敗: "
                        f"{type(telemetry_exc).__name__}: {telemetry_exc}"
                        "（Auto制御は継続）",
                        flush=True,
                    )
            logger = AutoCsvLogger(
                csv_file,
                target_distance_m,
                tolerance_m,
                telemetry=telemetry,
            )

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
            if telemetry is not None:
                print(
                    f"TWELITEテレメトリ: {args.twelite_port} / "
                    f"状態{AUTO_TELEMETRY_STATE_RATE_HZ:.1f} Hz / "
                    f"センサ{AUTO_TELEMETRY_SENSOR_RATE_HZ:.1f} Hz"
                )
                print("無線・センサ異常が発生してもAuto制御は継続します")
            else:
                print("TWELITEテレメトリ: 無効")
            print(f"エンコーダー生値: {baseline}（この値を相対0として使用）")
            print("自動上昇を開始します")
            safety.raise_if_tripped()
            safety.set_mode("UP")
            # Ready成立を確認してから機械ブレーキを解除する。
            safety.request_ready()
            release_brake(servo)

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
            if up_stop_reason == "FRONT_COLLISION":
                print(
                    f"front解除後の位置 {stopped_position_m:.3f}m から"
                    "初期位置へ復帰します"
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
                    tracker,
                    safety,
                    logger,
                    last_values,
                )

            # 復路は要求距離ではなく、実際の停止地点から相対0まで戻す。
            return_distance_m = abs(tracker.position_m)
            return_tolerance_m = RETURN_ORIGIN_TOLERANCE_M
            logger.tolerance_m = return_tolerance_m
            last_values = ensure_vesc_ready_for_return(
                vesc,
                tracker,
                safety,
                logger,
            )
            safety.set_mode("RETURN")
            safety.request_ready()
            release_brake(servo)
            safety.raise_if_tripped()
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
            # 終了時はDuty 0、Kill作動（GPIO20 LOW）、ブレーキ0°。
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
