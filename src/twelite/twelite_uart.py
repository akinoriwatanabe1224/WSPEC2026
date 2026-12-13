"""TWELITE DIPとMONOSTICK間で短いメッセージを送受信する。"""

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


APP_TWELITE = "app-twelite"
APP_UART = "app-uart"


def _encode_payload(message: str) -> bytes:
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
    return payload


def encode_app_twelite_message(message: str, destination: int = 0x00) -> bytes:
    """工場出荷の標準アプリ用ASCIIフレームを生成する。

    destination=0x00は親機（MONOSTICK）を表し、command=0x01は任意データ送信。
    """
    if not 0 <= destination <= 0x78:
        raise ValueError("宛先IDは0x00～0x78で指定してください")
    payload = _encode_payload(message)
    data = bytes((destination, 0x01)) + payload
    lrc8 = (-sum(data)) & 0xFF
    return b":" + (data + bytes((lrc8,))).hex().upper().encode("ascii") + b"\r\n"


def encode_app_uart_message(message: str) -> bytes:
    """App_Uartの透過／ヘッダ付き透過モード用データを生成する。"""
    payload = _encode_payload(message)
    # App_Uartの初期設定はCRLFを受信すると、それ以前のデータを無線送信する。
    return payload + b"\r\n"


def encode_message(
    message: str,
    firmware: str = APP_UART,
    destination: int = 0x00,
) -> bytes:
    """選択したTWELITEアプリに合うUARTデータを生成する。"""
    if firmware == APP_TWELITE:
        return encode_app_twelite_message(message, destination)
    if firmware == APP_UART:
        return encode_app_uart_message(message)
    raise ValueError(f"未対応のTWELITEアプリです: {firmware}")


def decode_app_twelite_frame(frame: bytes) -> tuple[int, int, bytes]:
    """App_TweliteのASCIIフレームを検証し、送信元・コマンド・本文を返す。"""
    line = frame.strip()
    if not line.startswith(b":"):
        raise ValueError("App_Tweliteフレームは':'で始まる必要があります")
    try:
        decoded = bytes.fromhex(line[1:].decode("ascii"))
    except (UnicodeDecodeError, ValueError) as exc:
        raise ValueError("App_Tweliteフレームが16進ASCIIではありません") from exc
    if len(decoded) < 3:
        raise ValueError("App_Tweliteフレームが短すぎます")
    if sum(decoded) & 0xFF:
        raise ValueError("App_TweliteフレームのLRC8が一致しません")
    return decoded[0], decoded[1], decoded[2:-1]


class TweliteUart:
    """TWELITEへ接続した3.3 V UARTを扱う小さなラッパー。"""

    def __init__(
        self,
        port: str = TWELITE_SERIAL_PORT,
        baudrate: int = TWELITE_BAUDRATE,
        timeout: float = 0.1,
        firmware: str = APP_UART,
        destination: int = 0x00,
        serial_port: Any | None = None,
    ) -> None:
        self.firmware = firmware
        self.destination = destination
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
        packet = encode_message(message, self.firmware, self.destination)
        written = self.serial.write(packet)
        self.serial.flush()
        if written != len(packet):
            raise IOError(f"UART書込み不足: {written}/{len(packet)} byte")
        return len(message.encode("utf-8"))

    def read_available(self) -> bytes:
        """現在UARTに届いているデータを読む。"""
        waiting = int(getattr(self.serial, "in_waiting", 0))
        return self.serial.read(waiting if waiting > 0 else 1)

    def read_waiting(self) -> bytes:
        """待機中のUARTデータだけを読み、データがなければ即座に返す。"""

        waiting = int(getattr(self.serial, "in_waiting", 0))
        return self.serial.read(waiting) if waiting > 0 else b""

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


def _display_app_twelite_line(line: bytes) -> None:
    try:
        source, command, payload = decode_app_twelite_frame(line)
    except ValueError:
        _display_bytes(line)
        return
    if command == 0x01:
        message = payload.decode("utf-8", errors="backslashreplace")
        print(f"[RX MESSAGE] source=0x{source:02X}: {message}")
    else:
        print(f"[RX FRAME] source=0x{source:02X}, command=0x{command:02X}: {line.decode('ascii')}")


def _listen(
    twelite: TweliteUart,
    duration: float | None,
    firmware: str,
) -> bool:
    received = False
    line_buffer = bytearray()
    deadline = None if duration is None else time.monotonic() + duration
    while deadline is None or time.monotonic() < deadline:
        data = twelite.read_available()
        if data:
            received = True
            line_buffer.extend(data)
            while b"\n" in line_buffer:
                line, _, remainder = line_buffer.partition(b"\n")
                line_buffer = bytearray(remainder)
                if firmware == APP_UART:
                    _display_bytes(line + b"\n")
                else:
                    _display_app_twelite_line(line + b"\n")
    if line_buffer:
        _display_bytes(bytes(line_buffer))
    return received


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="TWELITE DIPとMONOSTICKのメッセージ送受信テスト"
    )
    parser.add_argument("--port", default=TWELITE_SERIAL_PORT)
    parser.add_argument("--baud", type=int, default=TWELITE_BAUDRATE)
    parser.add_argument(
        "--firmware",
        choices=(APP_TWELITE, APP_UART),
        default=APP_UART,
        help="現在の実機はapp-uart。工場出荷DIPの場合だけapp-twelite",
    )
    parser.add_argument(
        "--destination",
        type=lambda value: int(value, 0),
        default=0x00,
        help="App_Tweliteの宛先ID。MONOSTICK親機は0x00",
    )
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
        with TweliteUart(
            args.port,
            args.baud,
            firmware=args.firmware,
            destination=args.destination,
        ) as twelite:
            print("TWELITE UART test")
            print(
                f"Port: {args.port} / {args.baud} bps, 8N1 | "
                f"GPIO{TWELITE_TX_GPIO}(TX) / GPIO{TWELITE_RX_GPIO}(RX)"
            )
            print(f"Firmware mode: {args.firmware}")
            if args.receive_only:
                print("受信待機中です。Ctrl+Cで終了します")
                _listen(twelite, None, args.firmware)
                return 0

            wire_data = encode_message(
                args.message,
                args.firmware,
                args.destination,
            )
            byte_count = twelite.send(args.message)
            print(f"[TX] {args.message} ({byte_count} byte)")
            if args.firmware == APP_TWELITE:
                print(f"[UART FRAME] {wire_data.decode('ascii').strip()}")
            print(f"UART応答を{args.wait:.1f}秒待ちます...")
            if not _listen(twelite, max(0.0, args.wait), args.firmware):
                if args.firmware == APP_TWELITE:
                    print(
                        "[INFO] App_Tweliteの任意データ送信では、送信側UARTに"
                        "応答がなくても正常です。MONOSTICK側で到達を確認してください。"
                    )
                else:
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
