#!/usr/bin/env python3
"""MONOSTICKを接続したPCからSELECT4遠隔Autoを操作する。"""

from __future__ import annotations

import argparse
import queue
import threading
import time
from dataclasses import dataclass

from src.twelite.remote_protocol import (
    AppUartStreamDecoder,
    RemoteReply,
    build_config_command,
    build_move_command,
    build_simple_command,
    parse_remote_reply,
    sanitize_note,
)
from src.twelite.twelite_uart import APP_UART, TweliteUart


# 写真で確認した基板上TWELITE DIPのSID。基板交換時は変更する。
DEFAULT_ROBOT_ADDRESS = 0x8105ABE5
DEFAULT_BAUDRATE = 115_200
REPLY_TIMEOUT_SECONDS = 3.0
COMMAND_RETRY_COUNT = 3


@dataclass
class ControllerSettings:
    target_distance_m: float
    up_duty_percent: float
    down_duty_percent: float
    note: str


class MonostickController:
    def __init__(
        self,
        port: str,
        baudrate: int,
        robot_address: int,
    ) -> None:
        self.twelite = TweliteUart(
            port=port,
            baudrate=baudrate,
            timeout=0.05,
            firmware=APP_UART,
        )
        self.robot_address = robot_address
        self.decoder = AppUartStreamDecoder()
        self.stop_event = threading.Event()
        self.reader_thread = threading.Thread(
            target=self._reader_loop,
            name="select4-monostick-reader",
            daemon=True,
        )
        self.replies: queue.Queue[RemoteReply] = queue.Queue()
        self.pending_replies: dict[int, list[RemoteReply]] = {}
        self.sequence = int(time.time()) % 1_000_000
        self.write_lock = threading.Lock()

    def start(self) -> None:
        self.reader_thread.start()

    def close(self) -> None:
        self.stop_event.set()
        self.reader_thread.join(timeout=1.0)
        try:
            self.twelite.close()
        except Exception:
            pass

    def next_sequence(self) -> int:
        self.sequence = (self.sequence + 1) % 1_000_000
        return self.sequence

    def _reader_loop(self) -> None:
        while not self.stop_event.is_set():
            try:
                data = self.twelite.read_waiting()
                if not data:
                    time.sleep(0.01)
                    continue
                for frame in self.decoder.feed(data):
                    if frame.source_address != self.robot_address:
                        continue
                    payload = frame.payload
                    if payload.startswith("K,"):
                        try:
                            reply = parse_remote_reply(payload)
                        except ValueError:
                            print(f"\n[RX INVALID] {payload}", flush=True)
                            continue
                        self.replies.put(reply)
                        print(f"\n[ACK] {payload}", flush=True)
                    elif payload.startswith("S,"):
                        print(f"\n[STATE] {payload}", flush=True)
                    elif payload.startswith("E,"):
                        print(f"\n[EVENT] {payload}", flush=True)
                    elif payload[:2] in {"I,", "A,", "M,", "B,", "V,"}:
                        print(f"\n[SENSOR] {payload}", flush=True)
                    else:
                        print(f"\n[RX] {payload}", flush=True)
            except Exception as exc:
                print(f"\n[MONOSTICK ERROR] {type(exc).__name__}: {exc}", flush=True)
                self.stop_event.set()

    def _take_reply(self, sequence: int, timeout: float) -> RemoteReply | None:
        cached = self.pending_replies.get(sequence)
        if cached:
            return cached.pop(0)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            try:
                reply = self.replies.get(
                    timeout=max(0.01, deadline - time.monotonic())
                )
            except queue.Empty:
                return None
            if reply.sequence == sequence:
                return reply
            self.pending_replies.setdefault(reply.sequence, []).append(reply)
        return None

    def send_and_wait(
        self,
        payload: str,
        sequence: int,
    ) -> RemoteReply | None:
        """応答がなければ同じ連番・同じ本文を再送し、二重実行を防ぐ。"""

        for attempt in range(1, COMMAND_RETRY_COUNT + 1):
            with self.write_lock:
                self.twelite.send(payload)
            print(
                f"[TX {attempt}/{COMMAND_RETRY_COUNT}] {payload}",
                flush=True,
            )
            reply = self._take_reply(sequence, REPLY_TIMEOUT_SECONDS)
            if reply is not None:
                return reply
            print("[WARN] 応答なし。同じ連番で再送します", flush=True)
        print(
            "[WARN] Raspberry Piの応答を確認できません。"
            "命令が実行済みの可能性があるため、状態テレメトリを確認してください",
            flush=True,
        )
        return None

    def handle_confirmation(self, reply: RemoteReply) -> bool:
        if reply.status != "CONFIRM":
            return reply.status == "OK"
        if len(reply.arguments) < 4:
            print("[ERROR] 確認応答の項目が不足しています")
            return False
        token, direction, distance, duty = reply.arguments[:4]
        answer = input(
            f"前回動作と通常順序が異なります。{direction}方向へ"
            f"{distance}m、MaxDuty {duty}%で動かしますか？ [y/N]: "
        ).strip().lower()
        sequence = self.next_sequence()
        if answer in ("y", "yes"):
            confirm = build_simple_command(sequence, "CONFIRM", token)
            result = self.send_and_wait(confirm, sequence)
            return result is not None and result.status == "OK"
        cancel = build_simple_command(sequence, "CANCEL", token)
        self.send_and_wait(cancel, sequence)
        return False


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="MONOSTICKからSELECT4遠隔Autoを操作する"
    )
    parser.add_argument("--port", help="MONOSTICKのCOMポート（例: COM4）")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUDRATE)
    parser.add_argument(
        "--robot-address",
        type=lambda value: int(value, 0),
        default=DEFAULT_ROBOT_ADDRESS,
        help="基板TWELITE DIPのSID（例: 0x8105ABE5）",
    )
    parser.add_argument("--list-ports", action="store_true")
    return parser


def list_ports() -> int:
    try:
        from serial.tools import list_ports as serial_list_ports
    except ImportError:
        print("pyserialが必要です: py -m pip install pyserial")
        return 1
    ports = list(serial_list_ports.comports())
    if not ports:
        print("シリアルポートが見つかりません")
    for port in ports:
        print(f"{port.device}\t{port.description}\t{port.hwid}")
    return 0


def prompt_float(label: str, default: float | None = None) -> float:
    while True:
        suffix = "" if default is None else f" [{default:g}]"
        text = input(f"{label}{suffix}: ").strip()
        if not text and default is not None:
            return default
        try:
            return float(text)
        except ValueError:
            print("数字で入力してください")


def prompt_settings(current: ControllerSettings | None = None) -> ControllerSettings:
    target = prompt_float(
        "目標上昇距離[m]",
        current.target_distance_m if current else None,
    )
    up_duty = prompt_float(
        "上昇MaxDuty[%]",
        current.up_duty_percent if current else None,
    )
    down_duty = prompt_float(
        "下降MaxDuty[%]",
        current.down_duty_percent if current else None,
    )
    default_note = current.note if current else "remote"
    note_input = input(f"ログ名 [{default_note}]: ").strip()
    return ControllerSettings(
        target,
        up_duty,
        down_duty,
        sanitize_note(note_input or default_note),
    )


def send_config(
    controller: MonostickController,
    settings: ControllerSettings,
) -> bool:
    sequence = controller.next_sequence()
    payload = build_config_command(
        sequence,
        settings.target_distance_m,
        settings.up_duty_percent,
        settings.down_duty_percent,
        settings.note,
    )
    reply = controller.send_and_wait(payload, sequence)
    return reply is not None and reply.status == "OK"


def main() -> int:
    args = build_parser().parse_args()
    if args.list_ports:
        return list_ports()
    if not args.port:
        raise SystemExit("--port COM4のようにMONOSTICKのポートを指定してください")

    controller = MonostickController(args.port, args.baud, args.robot_address)
    try:
        controller.start()
        print("SELECT4 Remote Auto Controller")
        print(f"MONOSTICK: {args.port} / {args.baud} bps")
        print(f"Robot SID: 0x{args.robot_address:08X}")
        print("TWELITE STAGEなど、同じCOMポートを使うソフトは閉じてください")

        settings = prompt_settings()
        if not send_config(controller, settings):
            print("CONFIGを確認できませんでした")
            return 1

        while not controller.stop_event.is_set():
            print(
                "\n[U]上昇 [D]下降 [C]設定変更 "
                "[S]停止保持 [E]安全終了 [Q]PCだけ終了"
            )
            choice = input("> ").strip().lower()
            if choice == "u":
                distance = prompt_float("UP距離[m]", settings.target_distance_m)
                duty = prompt_float("UP MaxDuty[%]", settings.up_duty_percent)
                sequence = controller.next_sequence()
                payload = build_move_command(sequence, "UP", distance, duty)
                reply = controller.send_and_wait(payload, sequence)
                if reply is not None:
                    controller.handle_confirmation(reply)
            elif choice == "d":
                while True:
                    distance_text = input(
                        "DOWN距離[m]（直前のUP開始位置へ戻るならEnter）: "
                    ).strip()
                    if not distance_text:
                        distance: float | str = "HOME"
                        break
                    try:
                        distance = float(distance_text)
                        break
                    except ValueError:
                        print("数字、またはHOMEへ戻る場合は空欄にしてください")
                duty = prompt_float("DOWN MaxDuty[%]", settings.down_duty_percent)
                sequence = controller.next_sequence()
                payload = build_move_command(sequence, "DOWN", distance, duty)
                reply = controller.send_and_wait(payload, sequence)
                if reply is not None:
                    controller.handle_confirmation(reply)
            elif choice == "c":
                new_settings = prompt_settings(settings)
                if send_config(controller, new_settings):
                    settings = new_settings
            elif choice == "s":
                sequence = controller.next_sequence()
                payload = build_simple_command(sequence, "STOP")
                controller.send_and_wait(payload, sequence)
            elif choice == "e":
                answer = input(
                    "Duty 0・GPIO20 LOW（Kill）・ブレーキを保持してログを閉じますか？ [y/N]: "
                ).strip().lower()
                if answer in ("y", "yes"):
                    sequence = controller.next_sequence()
                    payload = build_simple_command(sequence, "END")
                    controller.send_and_wait(payload, sequence)
                    return 0
            elif choice == "q":
                print(
                    "PC側だけ終了します。Raspberry Pi側は現在の運転または停止保持を継続します"
                )
                return 0
            else:
                print("U/D/C/S/E/Qのいずれかを入力してください")
        return 1
    except KeyboardInterrupt:
        print(
            "\nPC側を終了します。これは非常停止ではありません。"
            "機体停止にはSまたは物理EMを使用してください"
        )
        return 130
    finally:
        controller.close()


if __name__ == "__main__":
    raise SystemExit(main())
