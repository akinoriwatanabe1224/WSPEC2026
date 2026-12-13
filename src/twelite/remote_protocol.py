"""MONOSTICKとSELECT4で共有する遠隔Auto通信プロトコル。"""

from __future__ import annotations

import re
from dataclasses import dataclass

from config import TWELITE_MAX_PAYLOAD_BYTES


COMMAND_PREFIX = "C"
REPLY_PREFIX = "K"
VALID_DIRECTIONS = {"UP", "DOWN"}
VALID_COMMANDS = {"CONFIG", "UP", "DOWN", "STOP", "END", "CONFIRM", "CANCEL"}


@dataclass(frozen=True)
class AppUartFrame:
    """App_UartモードEが出力するセミコロン区切りフレーム。"""

    timestamp: int
    logical_id: int
    source_address: int
    lqi: int
    radio_sequence: int
    payload: str
    checksum: int


@dataclass(frozen=True)
class RemoteCommand:
    """`C,連番,命令,...`を解析した結果。"""

    sequence: int
    name: str
    arguments: tuple[str, ...] = ()


@dataclass(frozen=True)
class RemoteReply:
    """`K,連番,結果,...`を解析した結果。"""

    sequence: int
    status: str
    arguments: tuple[str, ...] = ()


def _xor8(data: bytes) -> int:
    value = 0
    for byte in data:
        value ^= byte
    return value


def _check_payload_size(payload: str) -> str:
    if "\r" in payload or "\n" in payload or ";" in payload:
        raise ValueError("通信内容に改行またはセミコロンは使用できません")
    size = len(payload.encode("utf-8"))
    if not 0 < size <= TWELITE_MAX_PAYLOAD_BYTES:
        raise ValueError(
            f"通信内容は1～{TWELITE_MAX_PAYLOAD_BYTES} byteにしてください: {size}"
        )
    return payload


def sanitize_note(note: str, maximum_characters: int = 20) -> str:
    """ログ名をプロトコルとファイル名の両方で安全なASCIIへ整形する。"""

    cleaned = re.sub(r"[^A-Za-z0-9_.-]+", "_", note.strip())
    return cleaned.strip("._-")[:maximum_characters] or "remote"


def parse_app_uart_frame(line: bytes | bytearray | str) -> AppUartFrame:
    """モードE既定形式`;U;...;payload;XX;`を検査して返す。"""

    if isinstance(line, (bytes, bytearray)):
        text = bytes(line).decode("utf-8", errors="strict")
    else:
        text = line
    text = text.strip("\r\n")
    fields = text.split(";")
    if len(fields) != 10 or fields[0] != "" or fields[1] != "U" or fields[9] != "":
        raise ValueError("App_UartモードEの既定ヘッダではありません")
    try:
        timestamp = int(fields[2], 10)
        logical_id = int(fields[3], 10)
        source_address = int(fields[4], 0)
        lqi = int(fields[5], 10)
        radio_sequence = int(fields[6], 10)
        checksum = int(fields[8], 16)
    except ValueError as exc:
        raise ValueError("App_Uartヘッダの数値が不正です") from exc
    payload = fields[7]
    if _xor8(payload.encode("utf-8")) != checksum:
        raise ValueError("App_UartペイロードのXORチェックサムが一致しません")
    return AppUartFrame(
        timestamp=timestamp,
        logical_id=logical_id,
        source_address=source_address,
        lqi=lqi,
        radio_sequence=radio_sequence,
        payload=payload,
        checksum=checksum,
    )


class AppUartStreamDecoder:
    """分割到着するUARTデータを改行単位のモードEフレームへ戻す。"""

    def __init__(self, maximum_buffer_bytes: int = 4096) -> None:
        self.buffer = bytearray()
        self.maximum_buffer_bytes = maximum_buffer_bytes

    def feed(self, data: bytes) -> tuple[AppUartFrame, ...]:
        self.buffer.extend(data)
        if len(self.buffer) > self.maximum_buffer_bytes:
            # 改行のない壊れた入力でメモリを増やし続けない。
            self.buffer = self.buffer[-self.maximum_buffer_bytes :]

        frames: list[AppUartFrame] = []
        while b"\n" in self.buffer:
            line, _, remainder = self.buffer.partition(b"\n")
            self.buffer = bytearray(remainder)
            line = line.rstrip(b"\r")
            if not line:
                continue
            try:
                frames.append(parse_app_uart_frame(line + b"\n"))
            except (UnicodeDecodeError, ValueError):
                # 起動メッセージや送信完了表示など、対象外の行は無視する。
                continue
        return tuple(frames)


def parse_remote_command(payload: str) -> RemoteCommand:
    fields = payload.split(",")
    if len(fields) < 3 or fields[0] != COMMAND_PREFIX:
        raise ValueError("遠隔命令はC,連番,命令で開始してください")
    if not re.fullmatch(r"\d{1,6}", fields[1]):
        raise ValueError("命令連番は0～999999の数字にしてください")
    name = fields[2].upper()
    if name not in VALID_COMMANDS:
        raise ValueError(f"未対応の遠隔命令です: {name}")
    return RemoteCommand(int(fields[1]), name, tuple(fields[3:]))


def parse_remote_reply(payload: str) -> RemoteReply:
    fields = payload.split(",")
    if len(fields) < 3 or fields[0] != REPLY_PREFIX:
        raise ValueError("応答はK,連番,結果で開始してください")
    if not re.fullmatch(r"\d{1,6}", fields[1]):
        raise ValueError("応答連番が不正です")
    return RemoteReply(int(fields[1]), fields[2].upper(), tuple(fields[3:]))


def build_config_command(
    sequence: int,
    target_distance_m: float,
    up_duty_percent: float,
    down_duty_percent: float,
    note: str,
) -> str:
    return _check_payload_size(
        f"C,{sequence % 1_000_000:06d},CONFIG,"
        f"{target_distance_m:.3f},{up_duty_percent:.2f},"
        f"{down_duty_percent:.2f},{sanitize_note(note)}"
    )


def build_move_command(
    sequence: int,
    direction: str,
    distance: float | str,
    duty_percent: float,
) -> str:
    direction = direction.upper()
    if direction not in VALID_DIRECTIONS:
        raise ValueError(f"移動方向が不正です: {direction}")
    distance_text = (
        distance.upper()
        if isinstance(distance, str)
        else f"{float(distance):.3f}"
    )
    return _check_payload_size(
        f"C,{sequence % 1_000_000:06d},{direction},"
        f"{distance_text},{duty_percent:.2f}"
    )


def build_simple_command(sequence: int, name: str, *arguments: str) -> str:
    name = name.upper()
    if name not in VALID_COMMANDS:
        raise ValueError(f"未対応の遠隔命令です: {name}")
    suffix = "" if not arguments else "," + ",".join(arguments)
    return _check_payload_size(
        f"C,{sequence % 1_000_000:06d},{name}{suffix}"
    )


def build_reply(
    command_sequence: int,
    status: str,
    *arguments: object,
) -> str:
    status = re.sub(r"[^A-Z0-9_]+", "_", status.upper())[:20] or "UNKNOWN"
    argument_text = [
        re.sub(r"[^A-Za-z0-9_.+>-]+", "_", str(value))[:24]
        for value in arguments
    ]
    suffix = "" if not argument_text else "," + ",".join(argument_text)
    return _check_payload_size(
        f"K,{command_sequence % 1_000_000:06d},{status}{suffix}"
    )
