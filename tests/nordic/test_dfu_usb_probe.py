"""Host checks for the read-only native USB DFU probe."""
import base64
import binascii
import contextlib
import io
import unittest
from unittest.mock import patch

from dfu_usb_probe import READ_REQUESTS, port_probe


def response(operation, payload):
    request = READ_REQUESTS[operation][1]
    packet = b"\x09\x00" + len(payload).to_bytes(2, "big") + request[4:8] + payload
    packet += binascii.crc_hqx(packet, 0).to_bytes(2, "big")
    raw = len(packet).to_bytes(2, "big") + packet
    frames = []
    for pos in range(0, len(raw), 93):
        marker = b"\x06\x09" if pos == 0 else b"\x04\x14"
        frames.append(marker + base64.b64encode(raw[pos:pos + 93]) + b"\n")
    return b"".join(frames)


class UsbProbeTest(unittest.TestCase):
    def check_operation(self, operation, payload):
        reply = response(operation, payload)
        chunks = [reply[i:i+17] for i in range(0, len(reply), 17)]
        output = io.StringIO()
        with patch("dfu_usb_probe.os.open", return_value=10), \
                patch("dfu_usb_probe.tty.setraw"), \
                patch("dfu_usb_probe.os.write", side_effect=lambda fd, data: len(data)) as write, \
                patch("dfu_usb_probe.select.select", return_value=([10], [], [])), \
                patch("dfu_usb_probe.os.read", side_effect=chunks), \
                patch("dfu_usb_probe.os.close") as close, \
                contextlib.redirect_stdout(output):
            port_probe("/dev/test", operation)
        request = base64.b64decode(write.call_args.args[1][2:-1])
        self.assertEqual(request[2:-2], READ_REQUESTS[operation][1])
        self.assertEqual(binascii.crc_hqx(request[2:], 0), 0)
        self.assertIn(payload.hex(), output.getvalue())
        close.assert_called_once_with(10)

    def test_parameters(self):
        self.check_operation("parameters", bytes.fromhex("a2686275665f73697a65190200696275665f636f756e7401"))

    def test_image_state_fragmented(self):
        # A single CBOR byte string, long enough to use continuation frames.
        self.check_operation("image-state", b"\x58\x60" + b"x" * 96)


if __name__ == "__main__":
    unittest.main()
