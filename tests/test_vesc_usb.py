import unittest
from unittest.mock import Mock, patch

from src.motor_controller.vesc_usb import vesc_usb as vesc_module


class VescUsbReconnectTests(unittest.TestCase):
    def test_reconnect_rediscovers_port_after_usb_reenumeration(self) -> None:
        old_serial = Mock()
        new_serial = Mock()

        with (
            patch.object(
                vesc_module,
                "resolve_port",
                side_effect=["/dev/ttyACM0", "/dev/ttyACM1"],
            ) as resolve_port,
            patch.object(
                vesc_module.serial,
                "Serial",
                side_effect=[old_serial, new_serial],
            ) as serial_open,
        ):
            vesc = vesc_module.VescUsb(port="auto", timeout=0.4)
            reopened_port = vesc.reconnect()

        self.assertEqual(reopened_port, "/dev/ttyACM1")
        self.assertEqual(vesc.port, "/dev/ttyACM1")
        self.assertIs(vesc.ser, new_serial)
        old_serial.close.assert_called_once_with()
        self.assertEqual(resolve_port.call_args_list[0].args, ("auto",))
        self.assertEqual(resolve_port.call_args_list[1].args, ("auto",))
        self.assertEqual(serial_open.call_count, 2)
        self.assertEqual(serial_open.call_args_list[1].kwargs["port"], "/dev/ttyACM1")

    def test_reconnect_continues_when_stale_port_close_returns_eio(self) -> None:
        old_serial = Mock()
        old_serial.close.side_effect = OSError(5, "Input/output error")
        new_serial = Mock()

        with (
            patch.object(
                vesc_module,
                "resolve_port",
                side_effect=["/dev/ttyACM0", "/dev/ttyACM1"],
            ),
            patch.object(
                vesc_module.serial,
                "Serial",
                side_effect=[old_serial, new_serial],
            ),
        ):
            vesc = vesc_module.VescUsb(port="auto")
            reopened_port = vesc.reconnect()

        self.assertEqual(reopened_port, "/dev/ttyACM1")
        self.assertIs(vesc.ser, new_serial)

    def test_failed_reopen_leaves_serial_closed(self) -> None:
        old_serial = Mock()

        with (
            patch.object(
                vesc_module,
                "resolve_port",
                side_effect=["/dev/ttyACM0", FileNotFoundError("not found")],
            ),
            patch.object(vesc_module.serial, "Serial", return_value=old_serial),
        ):
            vesc = vesc_module.VescUsb(port="auto")
            with self.assertRaises(FileNotFoundError):
                vesc.reconnect()

        self.assertIsNone(vesc.ser)
        old_serial.close.assert_called_once_with()


if __name__ == "__main__":
    unittest.main()
