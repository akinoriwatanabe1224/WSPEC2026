"""TWELITEシリアル通信アプリ(App_Uart)へメッセージを送る。"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path
from typing import Any

PROJECT_ROOT = Path(__file__).resolve().parents[2]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from config import (
    TWELITE_BAUDRATE,
    TWELITE_MAX_PAYLOAD_BYTES,
    TWELITE_RX_GPIO,
    TWELITE_SERIAL_PORT,
    TWELITE_TX_GPIO,
)


def encode_message(message: str) -> bytes:
    """文字列をApp_Uartの1パケット分に変換する。"""
    if "\r" in message or "\n" in message:
        raise ValueError("メッセージ途中に改行は使用できません")
    payload = message.encode("utf-8")
    if not payload:
        raise ValueError("メッセージが空です")
    if len(payload) > TWELITE_MAX_PAYLOAD_BYTES:
        raise ValueError(
            f"メッセージは{TWELITE_MAX_PAYLOAD_BYTES} byte以内にしてください: "
            f"現在{len(payload)} byte"
        )
    # App_Uartの初期設定はCRLFを受信すると、それ以前のデータを無線送信する。
    return payload + b"\r\n"


class TweliteUart:
    """TWELITEへ接続した3.3 V UARTを扱う小さなラッパー。"""

    def __init__(
        self,
        port: str = TWELITE_SERIAL_PORT,
        baudrate: int = TWELITE_BAUDRATE,
        timeout: float = 0.1,
        serial_port: Any | None = None,
    ) -> None:
        self._owns_port = serial_port is None
        if serial_port is None:
            try:
                import serial
            except ImportError as exc:
                raise RuntimeError(
                    "pyserialが必要です: sudo apt install python3-serial"
                ) from exc
            serial_port = serial.Serial(
                port=port,
                baudrate=baudrate,
                bytesize=8,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=timeout,
                write_timeout=1.0,
            )
        self.serial = serial_port

    def send(self, message: str) -> int:
        """メッセージを1回送信し、本文のbyte数を返す。"""
        packet = encode_message(message)
        written = self.serial.write(packet)
        self.serial.flush()
        if written != len(packet):
            raise IOError(f"UART書込み不足: {written}/{len(packet)} byte")
        return len(packet) - 2

    def read_available(self) -> bytes:
        """現在UARTに届いているデータを読む。"""
        waiting = int(getattr(self.serial, "in_waiting", 0))
        return self.serial.read(waiting if waiting > 0 else 1)

    def close(self) -> None:
        if self._owns_port:
            self.serial.close()

    def __enter__(self) -> "TweliteUart":
        return self

    def __exit__(self, *_: object) -> None:
        self.close()


def _display_bytes(data: bytes) -> None:
    text = data.decode("utf-8", errors="backslashreplace")
    print(f"[RX] {text}", end="" if text.endswith(("\r", "\n")) else "\n")


def _listen(twelite: TweliteUart, duration: float | None) -> bool:
    received = False
    deadline = None if duration is None else time.monotonic() + duration
    while deadline is None or time.monotonic() < deadline:
        data = twelite.read_available()
        if data:
            received = True
            _display_bytes(data)
    return received


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="TWELITE App_Uartのメッセージ送受信テスト"
    )
    parser.add_argument("--port", default=TWELITE_SERIAL_PORT)
    parser.add_argument("--baud", type=int, default=TWELITE_BAUDRATE)
    parser.add_argument(
        "--message",
        default="SELECT4 TWELITE TEST",
        help="送信する文字列（UTF-8で80 byte以内）",
    )
    parser.add_argument(
        "--wait",
        type=float,
        default=3.0,
        help="送信後にUART応答を待つ秒数",
    )
    parser.add_argument(
        "--receive-only",
        action="store_true",
        help="送信せず、受信データをCtrl+Cまで表示する",
    )
    return parser


def main() -> int:
    args = build_parser().parse_args()
    try:
        with TweliteUart(args.port, args.baud) as twelite:
            print("TWELITE UART test")
            print(
                f"Port: {args.port} / {args.baud} bps, 8N1 | "
                f"GPIO{TWELITE_TX_GPIO}(TX) / GPIO{TWELITE_RX_GPIO}(RX)"
            )
            if args.receive_only:
                print("受信待機中です。Ctrl+Cで終了します")
                _listen(twelite, None)
                return 0

            byte_count = twelite.send(args.message)
            print(f"[TX] {args.message} ({byte_count} byte)")
            print(f"UART応答を{args.wait:.1f}秒待ちます...")
            if not _listen(twelite, max(0.0, args.wait)):
                print(
                    "[INFO] UART応答はありませんでした。透過モードでは正常な場合が"
                    "あります。無線到達は受信側の表示で確認してください。"
                )
        return 0
    except KeyboardInterrupt:
        print("\nTWELITE test finished")
        return 0
    except (OSError, RuntimeError, ValueError) as exc:
        print(f"TWELITE error: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
