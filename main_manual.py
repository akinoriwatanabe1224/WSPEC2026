#!/usr/bin/env python3
"""プロポ操作中の安全監視とテレメトリ記録を開始する。

モーターの速度指令はVESCのPPM入力から与える。ここではDuty指令を
送信せず、EM・前後バンパーの監視、GPIO21のKill、機械ブレーキ、
エンコーダーおよびVESCテレメトリのCSV保存だけを行う。
"""

import main as manual_program


# =============================================================================
# 機体パラメーター（manualで変更するときはここを編集する）
# =============================================================================

EMERGENCY_GPIO = 12
SERVO_GPIO = 13
VESC_KILL_GPIO = 21
FRONT_BUMPER_GPIO = 23
BACK_BUMPER_GPIO = 24

BRAKE_RELEASED_ANGLE_DEGREES = 110.0
BRAKE_APPLIED_ANGLE_DEGREES = 0.0
MOTOR_POLE_PAIRS = 7.0
ENCODER_PPR = 5120
ENCODER_QUADRATURE = 4
LOG_RATE_HZ = 20.0
BUMPERS_START_AFTER_SECONDS = 3.0
BUMPERS_CONFIRM_SECONDS = 0.5
VESC_SERIAL_PORT = "auto"
USB_MEMORY_ROOT = None

# =============================================================================


def main() -> int:
    """上の設定を共通manual処理へ渡して起動する。"""

    manual_program.EMERGENCY_GPIO = EMERGENCY_GPIO
    manual_program.SERVO_GPIO = SERVO_GPIO
    manual_program.VESC_KILL_GPIO = VESC_KILL_GPIO
    manual_program.FRONT_BUMPER_GPIO = FRONT_BUMPER_GPIO
    manual_program.BACK_BUMPER_GPIO = BACK_BUMPER_GPIO
    manual_program.BRAKE_RELEASED_ANGLE_DEGREES = BRAKE_RELEASED_ANGLE_DEGREES
    manual_program.BRAKE_APPLIED_ANGLE_DEGREES = BRAKE_APPLIED_ANGLE_DEGREES
    manual_program.MOTOR_POLE_PAIRS = MOTOR_POLE_PAIRS
    manual_program.ENCODER_PPR = ENCODER_PPR
    manual_program.ENCODER_QUADRATURE = ENCODER_QUADRATURE
    manual_program.MAIN_LOOP_RATE_HZ = LOG_RATE_HZ
    manual_program.BUMPER_STARTUP_DELAY_SECONDS = BUMPERS_START_AFTER_SECONDS
    manual_program.BUMPER_CONFIRM_SECONDS = BUMPERS_CONFIRM_SECONDS
    manual_program.DEFAULT_VESC_SERIAL_PORT = VESC_SERIAL_PORT
    manual_program.DEFAULT_USB_MEMORY_ROOT = USB_MEMORY_ROOT
    return manual_program.main()


if __name__ == "__main__":
    raise SystemExit(main())
