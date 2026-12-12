import unittest

from src.twelite.twelite_uart import (
    APP_TWELITE,
    APP_UART,
    TweliteUart,
    decode_app_twelite_frame,
    encode_app_twelite_message,
    encode_app_uart_message,
)


class FakeSerial:
    def __init__(self) -> None:
        self.written = bytearray()
        self.flushed = False

    def write(self, data: bytes) -> int:
        self.written.extend(data)
        return len(data)

    def flush(self) -> None:
        self.flushed = True


class TweliteEncodingTests(unittest.TestCase):
    def test_app_uart_message_uses_crlf_trigger(self) -> None:
        self.assertEqual(
            encode_app_uart_message("SELECT4 TEST"),
            b"SELECT4 TEST\r\n",
        )

    def test_factory_app_message_has_ascii_frame_and_valid_lrc(self) -> None:
        frame = encode_app_twelite_message("HELLO")
        self.assertEqual(frame, b":000148454C4C4F8B\r\n")
        destination, command, payload = decode_app_twelite_frame(frame)
        self.assertEqual(destination, 0x00)
        self.assertEqual(command, 0x01)
        self.assertEqual(payload, b"HELLO")

    def test_decoder_accepts_received_child_message(self) -> None:
        # 0x78は論理ID未設定の子機。LRC8はフレームに合わせて計算する。
        data = bytes((0x78, 0x01)) + b"HELLO"
        frame = b":" + (data + bytes(((-sum(data)) & 0xFF,))).hex().upper().encode() + b"\r\n"
        self.assertEqual(decode_app_twelite_frame(frame), (0x78, 0x01, b"HELLO"))

    def test_limit_is_measured_in_utf8_bytes(self) -> None:
        with self.assertRaises(ValueError):
            encode_app_twelite_message("あ" * 27)

    def test_internal_newline_is_rejected(self) -> None:
        with self.assertRaises(ValueError):
            encode_app_twelite_message("first\nsecond")

    def test_send_writes_factory_app_frame_and_flushes(self) -> None:
        fake = FakeSerial()
        twelite = TweliteUart(firmware=APP_TWELITE, serial_port=fake)
        self.assertEqual(twelite.send("hello"), 5)
        self.assertEqual(fake.written, encode_app_twelite_message("hello"))
        self.assertTrue(fake.flushed)

    def test_send_can_still_use_app_uart(self) -> None:
        fake = FakeSerial()
        twelite = TweliteUart(firmware=APP_UART, serial_port=fake)
        twelite.send("hello")
        self.assertEqual(fake.written, b"hello\r\n")
        self.assertTrue(fake.flushed)


if __name__ == "__main__":
    unittest.main()
