#!/usr/bin/env python3
"""プロポ操作中の安全監視とテレメトリ記録を開始する。

モーターの速度指令はVESCのPPM入力から与える。ここではDuty指令を
送信せず、EM・前後バンパーの監視、GPIO21のKill、機械ブレーキ、
エンコーダーおよびVESCテレメトリのCSV保存だけを行う。
"""

import main as manual_program


# =============================================================================
# Manual運転パラメーター（機体固有値はconfig.py）
# =============================================================================

LOG_RATE_HZ = 20.0
VESC_SERIAL_PORT = "auto"
USB_MEMORY_ROOT = None

# =============================================================================


def main() -> int:
    """上の設定を共通manual処理へ渡して起動する。"""

    manual_program.MAIN_LOOP_RATE_HZ = LOG_RATE_HZ
    manual_program.DEFAULT_VESC_SERIAL_PORT = VESC_SERIAL_PORT
    manual_program.DEFAULT_USB_MEMORY_ROOT = USB_MEMORY_ROOT
    return manual_program.main()


if __name__ == "__main__":
    raise SystemExit(main())
