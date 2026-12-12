"""I2Cセンサーで共通使用するSMBus生成処理。"""

from __future__ import annotations

from typing import Any


def open_smbus(bus_number: int) -> Any:
    """smbus2を優先し、なければOS標準のsmbusを使用する。"""

    try:
        from smbus2 import SMBus
    except ImportError:
        try:
            from smbus import SMBus
        except ImportError as exc:
            raise RuntimeError(
                "I2Cライブラリがありません。"
                "sudo apt install python3-smbus または "
                "python3 -m pip install smbus2 を実行してください"
            ) from exc
    return SMBus(bus_number)


def signed_8(value: int) -> int:
    """8 bit値を符号付き整数へ変換する。"""

    return value - 0x100 if value & 0x80 else value


def signed_16_le(data: list[int] | tuple[int, ...], offset: int = 0) -> int:
    """リトルエンディアン2 byteを符号付き整数へ変換する。"""

    value = data[offset] | (data[offset + 1] << 8)
    return value - 0x10000 if value & 0x8000 else value


def unsigned_16_le(data: list[int] | tuple[int, ...], offset: int = 0) -> int:
    """リトルエンディアン2 byteを符号なし整数へ変換する。"""

    return data[offset] | (data[offset + 1] << 8)

