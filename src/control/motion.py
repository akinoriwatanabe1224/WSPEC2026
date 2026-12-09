"""エンコーダー距離とDuty指令の計算。"""

from __future__ import annotations

import math


def counts_per_meter(
    wheel_diameter_m: float,
    encoder_ppr: int,
    quadrature: int,
    encoder_to_drive_ratio: float = 1.0,
) -> float:
    """駆動輪が1 m進むときのエンコーダーカウント数を返す。"""

    if wheel_diameter_m <= 0:
        raise ValueError("wheel_diameter_m must be positive")
    if encoder_ppr <= 0 or quadrature <= 0 or encoder_to_drive_ratio <= 0:
        raise ValueError("encoder resolution must be positive")
    return (
        encoder_ppr
        * quadrature
        * encoder_to_drive_ratio
        / (math.pi * wheel_diameter_m)
    )


def theoretical_drive_speed_m_s(
    motor_kv_rpm_per_v: float,
    battery_voltage_v: float,
    maximum_duty_percent: float,
    motor_to_drive_ratio: float,
    wheel_diameter_m: float,
) -> float:
    """モーター仕様と最大Dutyから駆動輪の無負荷理論速度を求める。"""

    if motor_kv_rpm_per_v <= 0 or battery_voltage_v <= 0:
        raise ValueError("motor and battery settings must be positive")
    if not 0 <= maximum_duty_percent <= 100:
        raise ValueError("maximum_duty_percent must be between 0 and 100")
    if motor_to_drive_ratio <= 0 or wheel_diameter_m <= 0:
        raise ValueError("drive settings must be positive")

    motor_rpm = (
        motor_kv_rpm_per_v
        * battery_voltage_v
        * maximum_duty_percent
        / 100.0
    )
    drive_rpm = motor_rpm / motor_to_drive_ratio
    return drive_rpm * math.pi * wheel_diameter_m / 60.0


def dynamic_encoder_speed_limit_m_s(
    motor_kv_rpm_per_v: float,
    battery_voltage_v: float,
    maximum_duty_percent: float,
    motor_to_drive_ratio: float,
    wheel_diameter_m: float,
    minimum_speed_limit_m_s: float,
    safety_margin: float,
) -> float:
    """MaxDuty連動の速度上限を求め、始動用の最低上限を保証する。"""

    if minimum_speed_limit_m_s <= 0 or safety_margin < 1:
        raise ValueError("encoder speed limit settings are invalid")
    theoretical_speed = theoretical_drive_speed_m_s(
        motor_kv_rpm_per_v,
        battery_voltage_v,
        maximum_duty_percent,
        motor_to_drive_ratio,
        wheel_diameter_m,
    )
    return max(
        minimum_speed_limit_m_s,
        theoretical_speed * safety_margin,
    )


def time_ramp_duty_magnitude(
    active_seconds: float,
    initial_duty_percent: float,
    maximum_duty_percent: float,
    ramp_seconds: float,
) -> float:
    """経過時間に応じてDuty絶対値を初期値から最大値まで増加させる。"""

    if not 0 <= initial_duty_percent <= maximum_duty_percent <= 100:
        raise ValueError("invalid time-ramp duty setting")
    if ramp_seconds < 0:
        raise ValueError("ramp_seconds must not be negative")
    ramp_factor = (
        min(1.0, max(0.0, active_seconds) / ramp_seconds)
        if ramp_seconds > 0
        else 1.0
    )
    return initial_duty_percent + (
        maximum_duty_percent - initial_duty_percent
    ) * ramp_factor


def slew_limited_duty_magnitude(
    current_duty_percent: float,
    target_duty_percent: float,
    elapsed_seconds: float,
    ramp_up_percent_per_second: float,
    ramp_down_percent_per_second: float,
) -> float:
    """実経過時間に応じてDutyを目標値へ一定速度で近づける。"""

    if not (
        0 <= current_duty_percent <= 100
        and 0 <= target_duty_percent <= 100
    ):
        raise ValueError("duty must be between 0 and 100")
    if elapsed_seconds < 0:
        raise ValueError("elapsed_seconds must not be negative")
    if ramp_up_percent_per_second <= 0 or ramp_down_percent_per_second <= 0:
        raise ValueError("duty ramp rates must be positive")

    if target_duty_percent >= current_duty_percent:
        maximum_step = ramp_up_percent_per_second * elapsed_seconds
        return min(target_duty_percent, current_duty_percent + maximum_step)

    maximum_step = ramp_down_percent_per_second * elapsed_seconds
    return max(target_duty_percent, current_duty_percent - maximum_step)


def duty_ramp_distance_m(
    start_duty_percent: float,
    end_duty_percent: float,
    ramp_rate_percent_per_second: float,
    motor_kv_rpm_per_v: float,
    battery_voltage_v: float,
    motor_to_drive_ratio: float,
    wheel_diameter_m: float,
    correction_factor: float = 1.0,
) -> float:
    """Dutyを一定速度で変えたときの無負荷理論走行距離を返す。

    モーター回転数が電圧とDutyに比例すると仮定し、開始速度と終了速度の
    平均にランプ時間を掛ける。correction_factorは実機ログに合わせるための
    補正係数で、1.0ならKVから求めた無負荷理論値をそのまま使う。
    """

    if not (
        0 <= start_duty_percent <= 100
        and 0 <= end_duty_percent <= 100
    ):
        raise ValueError("duty must be between 0 and 100")
    if ramp_rate_percent_per_second <= 0 or correction_factor <= 0:
        raise ValueError("ramp rate and correction factor must be positive")

    start_speed_m_s = theoretical_drive_speed_m_s(
        motor_kv_rpm_per_v,
        battery_voltage_v,
        start_duty_percent,
        motor_to_drive_ratio,
        wheel_diameter_m,
    )
    end_speed_m_s = theoretical_drive_speed_m_s(
        motor_kv_rpm_per_v,
        battery_voltage_v,
        end_duty_percent,
        motor_to_drive_ratio,
        wheel_diameter_m,
    )
    ramp_seconds = (
        abs(end_duty_percent - start_duty_percent)
        / ramp_rate_percent_per_second
    )
    return (
        (start_speed_m_s + end_speed_m_s)
        / 2.0
        * ramp_seconds
        * correction_factor
    )


def theoretical_peak_duty_percent(
    available_distance_m: float,
    initial_duty_percent: float,
    maximum_duty_percent: float,
    ramp_up_percent_per_second: float,
    ramp_down_percent_per_second: float,
    motor_kv_rpm_per_v: float,
    battery_voltage_v: float,
    motor_to_drive_ratio: float,
    wheel_diameter_m: float,
    correction_factor: float = 1.0,
) -> float:
    """加速後すぐ減速する短距離プロファイルの理論ピークDutyを返す。

    加速距離と減速距離の合計がavailable_distance_mになるDutyを解き、
    最大Dutyを超えないようにする。距離が長ければ最大Dutyを返す。
    """

    if available_distance_m < 0:
        raise ValueError("available distance must not be negative")
    if not 0 <= initial_duty_percent <= maximum_duty_percent <= 100:
        raise ValueError("invalid initial/maximum duty setting")
    if (
        ramp_up_percent_per_second <= 0
        or ramp_down_percent_per_second <= 0
        or correction_factor <= 0
    ):
        raise ValueError("ramp rates and correction factor must be positive")

    speed_per_duty_percent = theoretical_drive_speed_m_s(
        motor_kv_rpm_per_v,
        battery_voltage_v,
        100.0,
        motor_to_drive_ratio,
        wheel_diameter_m,
    ) / 100.0
    scaled_speed = speed_per_duty_percent * correction_factor
    peak_squared = (
        2.0 * available_distance_m / scaled_speed
        + initial_duty_percent**2 / ramp_up_percent_per_second
    ) / (
        1.0 / ramp_up_percent_per_second
        + 1.0 / ramp_down_percent_per_second
    )
    peak_duty = max(initial_duty_percent, math.sqrt(max(0.0, peak_squared)))
    return min(maximum_duty_percent, peak_duty)


def distance_from_counts(counts: int, counts_per_m: float) -> float:
    """基準位置からの符号付きカウントを距離[m]へ変換する。"""

    if counts_per_m <= 0:
        raise ValueError("counts_per_m must be positive")
    return counts / counts_per_m


def return_origin_reached(
    start_position_m: float,
    current_position_m: float,
    tolerance_m: float,
) -> bool:
    """復帰開始側の原点許容範囲へ入るか、原点を通過したか判定する。"""

    if tolerance_m < 0:
        raise ValueError("tolerance_m must not be negative")
    if start_position_m >= 0:
        return current_position_m <= tolerance_m
    return current_position_m >= -tolerance_m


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

