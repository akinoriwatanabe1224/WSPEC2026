import unittest

from src.twelite.twelite_uart import TweliteUart, encode_message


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
    def test_message_uses_crlf_trigger(self) -> None:
        self.assertEqual(encode_message("SELECT4 TEST"), b"SELECT4 TEST\r\n")

    def test_limit_is_measured_in_utf8_bytes(self) -> None:
        with self.assertRaises(ValueError):
            encode_message("あ" * 27)

    def test_internal_newline_is_rejected(self) -> None:
        with self.assertRaises(ValueError):
            encode_message("first\nsecond")

    def test_send_writes_and_flushes(self) -> None:
        fake = FakeSerial()
        twelite = TweliteUart(serial_port=fake)
        self.assertEqual(twelite.send("hello"), 5)
        self.assertEqual(fake.written, b"hello\r\n")
        self.assertTrue(fake.flushed)


if __name__ == "__main__":
    unittest.main()
