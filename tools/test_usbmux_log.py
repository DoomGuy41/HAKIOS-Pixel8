"""Exercise the USB log loop without usbmuxd or a phone."""
import io
from pathlib import Path
import plistlib
import runpy
import struct
import sys
import unittest
from unittest.mock import Mock, patch


def reply(payload, *stream):
    body = plistlib.dumps(payload)
    sock = Mock()
    sock.recv.side_effect = [struct.pack("<IIII", 16 + len(body), 1, 8, 1), body, *stream]
    return sock


class USBLogTest(unittest.TestCase):
    def run_cli(self, stream, output):
        script = str(Path(__file__).with_name("usbmux-log.py"))
        listing = reply({"DeviceList": [{"DeviceID": 7}]})
        connect = Mock(side_effect=[listing, stream])
        with patch("socket.socket", connect), patch("socket.create_connection", connect), \
                patch("time.sleep", side_effect=KeyboardInterrupt), \
                patch.object(sys, "stdout", buffer=output), patch.object(sys, "stderr", io.StringIO()), \
                patch.object(sys, "argv", [script]):
            runpy.run_path(script, run_name="__main__")

    def test_write_failure_is_not_a_disconnect(self):
        output = Mock()
        output.write.side_effect = [BrokenPipeError("output closed"), None]
        stream = reply({"Number": 0}, b"first\n")
        with self.assertRaisesRegex(BrokenPipeError, "output closed"):
            self.run_cli(stream, output)
        output.write.assert_called_once_with(b"first\n")
        stream.close.assert_called_once()

    def test_eof_and_receive_errors_still_reconnect(self):
        for end in (b"", ConnectionResetError()):
            with self.subTest(end=end):
                output = io.BytesIO()
                stream = reply({"Number": 0}, b"first\n", end)
                self.run_cli(stream, output)
                self.assertTrue(output.getvalue().startswith(b"first\n"))
                self.assertIn(b"waiting for it again", output.getvalue())
                stream.close.assert_called_once()


if __name__ == "__main__":
    unittest.main()
