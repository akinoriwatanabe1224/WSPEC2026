"""エンコーダー距離と台形Duty指令の計算。"""

from __future__ import annotations

import math


def counts_per_meter(
    wheel_diameter_m: float,
    encoder_ppr: int,
    quadrature: int,
) -> float:
    """駆動輪が1 m進むときのエンコーダーカウント数を返す。"""

    if wheel_diameter_m <= 0:
        raise ValueError("wheel_diameter_m must be positive")
    if encoder_ppr <= 0 or quadrature <= 0:
        raise ValueError("encoder resolution must be positive")
    return encoder_ppr * quadrature / (math.pi * wheel_diameter_m)


def distance_from_counts(counts: int, counts_per_m: float) -> float:
    """基準位置からの符号付きカウントを距離[m]へ変換する。"""

    if counts_per_m <= 0:
        raise ValueError("counts_per_m must be positive")
    return counts / counts_per_m


def encoder_speed_m_s(
    delta_counts: int,
    counts_per_m: float,
    sample_seconds: float,
) -> float:
    """エンコーダー差分を符号付き速度[m/s]へ変換する。"""

    if counts_per_m <= 0 or sample_seconds <= 0:
        raise ValueError("encoder speed inputs must be positive")
    return delta_counts / counts_per_m / sample_seconds


def encoder_delta_limit_counts(
    maximum_speed_m_s: float,
    counts_per_m: float,
    sample_seconds: float,
    safety_margin: float,
) -> float:
    """物理速度と安全余裕から1周期の許容カウント差分を求める。"""

    if (
        maximum_speed_m_s <= 0
        or counts_per_m <= 0
        or sample_seconds <= 0
        or safety_margin < 1
    ):
        raise ValueError("encoder delta limit inputs are invalid")
    return maximum_speed_m_s * counts_per_m * sample_seconds * safety_margin


def effective_tolerance_m(
    target_distance_m: float,
    maximum_tolerance_m: float,
    target_ratio: float,
) -> float:
    """短距離指令で許容差が大きくなりすぎないよう制限する。"""

    if target_distance_m <= 0:
        raise ValueError("target_distance_m must be positive")
    if maximum_tolerance_m < 0 or not 0 < target_ratio <= 1:
        raise ValueError("invalid tolerance setting")
    return min(maximum_tolerance_m, target_distance_m * target_ratio)


def trapezoid_duty_magnitude(
    progress_m: float,
    remaining_m: float,
    minimum_duty_percent: float,
    maximum_duty_percent: float,
    acceleration_distance_m: float,
    deceleration_distance_m: float,
) -> float:
    """移動済み距離と残距離から台形状のDuty絶対値を求める。

    目標距離が加速距離と減速距離の合計より短い場合は、最大Dutyへ
    到達しない三角形状になる。
    """

    if not 0 <= minimum_duty_percent <= maximum_duty_percent <= 100:
        raise ValueError("invalid duty setting")
    if acceleration_distance_m < 0 or deceleration_distance_m < 0:
        raise ValueError("ramp distance must not be negative")

    progress_m = max(0.0, progress_m)
    remaining_m = max(0.0, remaining_m)
    acceleration_factor = (
        min(1.0, progress_m / acceleration_distance_m)
        if acceleration_distance_m > 0
        else 1.0
    )
    deceleration_factor = (
        min(1.0, remaining_m / deceleration_distance_m)
        if deceleration_distance_m > 0
        else 1.0
    )
    profile = min(acceleration_factor, deceleration_factor)
    return minimum_duty_percent + (
        maximum_duty_percent - minimum_duty_percent
    ) * profile


def startup_trapezoid_duty_magnitude(
    progress_m: float,
    remaining_m: float,
    active_seconds: float,
    startup_initial_duty_percent: float,
    moving_minimum_duty_percent: float,
    maximum_duty_percent: float,
    startup_ramp_seconds: float,
    startup_exit_distance_m: float,
    acceleration_distance_m: float,
    deceleration_distance_m: float,
) -> float:
    """停止状態を抜けるまでは時間、その後は距離でDutyを決める。

    距離だけで加速すると、静止摩擦を超えないDutyでは位置が変化せず、
    Dutyも増えない。そこで始動中は時間基準でDutyを上げ、所定の距離を
    動いた後に通常の台形Dutyへ切り替える。
    """

    if not (
        0
        <= startup_initial_duty_percent
        <= moving_minimum_duty_percent
        <= maximum_duty_percent
        <= 100
    ):
        raise ValueError("invalid startup/moving duty setting")
    if startup_ramp_seconds < 0 or startup_exit_distance_m < 0:
        raise ValueError("startup ramp settings must not be negative")

    progress_m = max(0.0, progress_m)
    if progress_m < startup_exit_distance_m:
        ramp_factor = (
            min(1.0, max(0.0, active_seconds) / startup_ramp_seconds)
            if startup_ramp_seconds > 0
            else 1.0
        )
        return startup_initial_duty_percent + (
            moving_minimum_duty_percent - startup_initial_duty_percent
        ) * ramp_factor

    return trapezoid_duty_magnitude(
        progress_m,
        remaining_m,
        moving_minimum_duty_percent,
        maximum_duty_percent,
        acceleration_distance_m,
        deceleration_distance_m,
    )

