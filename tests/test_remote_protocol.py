import unittest

from src.twelite.remote_protocol import (
    AppUartStreamDecoder,
    build_config_command,
    build_move_command,
    build_reply,
    build_simple_command,
    parse_app_uart_frame,
    parse_remote_command,
    parse_remote_reply,
    sanitize_note,
)


def app_uart_line(payload: str, address: int = 0x810640CD) -> bytes:
    checksum = 0
    for byte in payload.encode("utf-8"):
        checksum ^= byte
    return (
        f";U;00003;120;0x{address:08X};255;007;"
        f"{payload};{checksum:02X};\r\n"
    ).encode("utf-8")


class AppUartFrameTests(unittest.TestCase):
    def test_parses_default_mode_e_frame(self) -> None:
        frame = parse_app_uart_frame(app_uart_line("C,000001,UP,5.000,20.00"))
        self.assertEqual(frame.source_address, 0x810640CD)
        self.assertEqual(frame.logical_id, 120)
        self.assertEqual(frame.lqi, 255)
        self.assertEqual(frame.radio_sequence, 7)
        self.assertEqual(frame.payload, "C,000001,UP,5.000,20.00")

    def test_rejects_bad_checksum(self) -> None:
        line = app_uart_line("HELLO").replace(b";42;", b";00;")
        with self.assertRaises(ValueError):
            parse_app_uart_frame(line)

    def test_stream_decoder_handles_fragmented_input(self) -> None:
        decoder = AppUartStreamDecoder()
        line = app_uart_line("C,000002,DOWN,HOME,15.00")
        self.assertEqual(decoder.feed(line[:13]), ())
        frames = decoder.feed(line[13:])
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0].payload, "C,000002,DOWN,HOME,15.00")


class RemotePayloadTests(unittest.TestCase):
    def test_config_round_trip(self) -> None:
        payload = build_config_command(12, 5.0, 20.0, 15.0, "A202 test")
        command = parse_remote_command(payload)
        self.assertEqual(command.sequence, 12)
        self.assertEqual(command.name, "CONFIG")
        self.assertEqual(command.arguments, ("5.000", "20.00", "15.00", "A202_test"))
        self.assertLessEqual(len(payload.encode("utf-8")), 80)

    def test_move_and_confirmation_commands(self) -> None:
        up = parse_remote_command(build_move_command(13, "UP", 0.1, 5.0))
        down = parse_remote_command(build_move_command(14, "DOWN", "HOME", 15.0))
        confirm = parse_remote_command(build_simple_command(15, "CONFIRM", "000014"))
        self.assertEqual(up.arguments, ("0.100", "5.00"))
        self.assertEqual(down.arguments, ("HOME", "15.00"))
        self.assertEqual(confirm.arguments, ("000014",))

    def test_reply_round_trip(self) -> None:
        reply = parse_remote_reply(
            build_reply(42, "CONFIRM", "000042", "DOWN", "0.100", "5.00")
        )
        self.assertEqual(reply.sequence, 42)
        self.assertEqual(reply.status, "CONFIRM")
        self.assertEqual(reply.arguments[1], "DOWN")

    def test_note_is_safe_for_protocol_and_filename(self) -> None:
        self.assertEqual(sanitize_note(" A202 photo / 1 "), "A202_photo_1")


if __name__ == "__main__":
    unittest.main()
