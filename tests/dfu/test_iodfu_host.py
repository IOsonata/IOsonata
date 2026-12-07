"""Host-only tests of the normal IODfu installation sequence."""
import sys
import contextlib
import io
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import AsyncMock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "Python"))

import iodfu
from iodfu_sign import SignRelease
from iodfu_ble import SmpBleTransport

from iodfu_host import (BleDfuDevice, DfuDevice, DfuError, DfuRelease, ParseDevices,
                        ParseBleDevices, ScanBleDevices, SelectBleDevice, ReleaseVersion,
                        ParseImageState, PrepareRelease, SelectDevice,
                        SmpUsbTransport, Update)

DIGEST = "a" * 64
DEVICE = DfuDevice("3763623F4A40D459", "IOsonata DFU", "/dev/cu.usbmodem142301")
LISTING = """3763623F4A40D459
Product         IOsonata DFU
Board version   PCA20053
Ports           /dev/tty.usbmodem142301
Traits          devkit, mcuBoot, nordicUsb, serialPorts, usb

Found 1 supported device
"""
IMAGE = f"""Image
    slot: 0
    version: 1.3.0
    hash: {DIGEST}
    bootable: true
    confirmed: true
    active: false
"""


class Recorder:
    def __init__(self):
        self.Calls = []
        self.Listing = LISTING
        self.Image = IMAGE
        self.FailUpload = False

    def __call__(self, args, timeout=30, capture=True):
        self.Calls.append(args)
        if args[:3] == ["nrfutil", "device", "list"]:
            return self.Listing
        if args[3] == "image-list":
            return self.Image
        if args[3] == "image-upload" and self.FailUpload:
            raise DfuError("upload failed")
        return ""


class DfuHostTest(unittest.TestCase):
    def setUp(self):
        self.Runner = Recorder()
        self.Transport = SmpUsbTransport(self.Runner)
        self.Release = DfuRelease(Path("signed.bin"), "1.3.0", DIGEST)

    def test_complete_version_normalization(self):
        self.assertEqual(ReleaseVersion("2.1.3.12"), "2.1.3+12")
        self.assertEqual(ReleaseVersion("2.1.3+0"), "2.1.3")
        with self.assertRaises(DfuError):
            ReleaseVersion("256.1.0")

    def test_signing_uses_version_only(self):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "firmware.hex"
            output = Path(directory) / "signed.bin"
            key = Path(directory) / "key.pem"
            source.write_bytes(b"test input")
            key.write_bytes(b"test key")
            calls = []

            def run(args):
                calls.append(args)
                if args[3] == "sign":
                    Path(args[-1]).write_bytes(b"signed test image")
                    return ""
                return f"Image version: 1.2.3+4\nImage digest: {DIGEST}\n"

            release = SignRelease(source, output, key, "1.2.3.4", 0x65FE0, run=run)
            self.assertEqual(release.Version, "1.2.3+4")
            self.assertEqual(release.Path, output)
            self.assertNotIn("--security-counter", calls[0])
            self.assertEqual(calls[0][calls[0].index("--version") + 1], "1.2.3+4")
            self.assertEqual(output.read_bytes(), b"signed test image")

    def test_discovery_handles_mac_callout(self):
        self.assertEqual(ParseDevices(LISTING), [DEVICE])

    def test_discovery_excludes_other_products(self):
        self.assertEqual(ParseDevices(LISTING.replace("IOsonata DFU", "Other")), [])

    def test_multiple_devices_require_selection(self):
        self.Runner.Listing = LISTING + LISTING.replace(
            "3763623F4A40D459", "AABBCCDDEEFF").replace("142301", "142302")
        with self.assertRaises(DfuError):
            SelectDevice(self.Transport)
        self.assertEqual(SelectDevice(self.Transport, DEVICE.Port), DEVICE)

    def test_ambiguous_ports_are_not_used(self):
        self.assertEqual(ParseDevices(LISTING.replace(
            "/dev/tty.usbmodem142301", "/dev/tty.usbmodem142301, /dev/tty.usbmodem142302")), [])

    def test_unknown_selected_port_rejected(self):
        with self.assertRaises(DfuError):
            SelectDevice(self.Transport, "/dev/cu.other")

    def test_ble_discovery_matches_advertised_name(self):
        advertisements = {
            address: (SimpleNamespace(address=address),
                      SimpleNamespace(local_name=name, service_uuids=[]))
            for address, name in (("B", "IOsonataOTA"), ("A", "IOsonataOTA"),
                                  ("C", "Other"), ("D", None))
        }
        self.assertEqual(ParseBleDevices(advertisements),
                         [BleDfuDevice("A", "IOsonataOTA"),
                          BleDfuDevice("B", "IOsonataOTA")])

    def test_ble_scanner_uses_native_discovery(self):
        async def discover(**kwargs):
            self.assertEqual(kwargs, {"timeout": 10, "return_adv": True})
            return {}

        scanner = SimpleNamespace(discover=discover)
        with patch.dict(sys.modules, {"bleak": SimpleNamespace(BleakScanner=scanner)}):
            self.assertEqual(ScanBleDevices(), [])

    def test_ble_cli_lists_without_usb(self):
        output = io.StringIO()
        with patch.object(iodfu, "ScanBleDevices",
                          return_value=[BleDfuDevice("A", "IOsonataOTA")]), \
                patch.object(iodfu, "SmpUsbTransport", return_value=self.Transport), \
                patch("sys.argv", ["iodfu.py", "list", "--transport", "ble"]), \
                contextlib.redirect_stdout(output):
            self.assertEqual(iodfu.main(), 0)
        self.assertEqual(output.getvalue(), "IOsonataOTA  A\n")
        self.assertEqual(self.Runner.Calls, [])

    def test_ble_selection(self):
        devices = [BleDfuDevice("A", "IOsonataOTA"), BleDfuDevice("B", "IOsonataOTA")]
        with self.assertRaises(DfuError):
            SelectBleDevice(scan=lambda: devices)
        self.assertEqual(SelectBleDevice("b", scan=lambda: devices), devices[1])
        with self.assertRaises(DfuError):
            SelectBleDevice("C", scan=lambda: devices)

    def test_ble_cli_confirmed_update(self):
        device = BleDfuDevice("A", "IOsonataOTA")

        @contextlib.contextmanager
        def prepared(*args):
            yield self.Release

        transport = SimpleNamespace(Select=lambda _: device, Install=lambda *args: None)
        with patch.object(iodfu, "SmpBleTransport", return_value=transport), \
                patch.object(iodfu, "PrepareRelease", side_effect=prepared), \
                patch.object(transport, "Install") as install, \
                patch("sys.argv", ["iodfu.py", "update", "signed.bin", "--key",
                                   "key.pem", "--transport", "ble", "--device", "A"]), \
                patch("builtins.input", return_value="y"), \
                contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(iodfu.main(), 0)
        install.assert_called_once()
        self.assertEqual(install.call_args.args, (device, self.Release))
        self.assertIsInstance(install.call_args.kwargs["progress"], iodfu.ConsoleProgress)

    def test_ble_progress_bar_terminal(self):
        stream = io.StringIO()
        stream.isatty = lambda: True
        clock = iter([100, 100, 101, 102])
        bar = iodfu.ConsoleProgress(BleDfuDevice("A", "IOsonataOTA"),
                                   stream=stream, clock=lambda: next(clock))
        bar(0)
        bar(50)
        bar(100)
        bar.Close()
        output = stream.getvalue()
        self.assertIn("[00:00:00] ------   0% [IOsonataOTA] Uploading", output)
        self.assertIn("[00:00:01] ###---  50% [IOsonataOTA] Uploading", output)
        self.assertIn("[00:00:02] ###### 100% [IOsonataOTA] Uploaded", output)
        self.assertEqual(output.count("\n"), 1)

    def test_ble_progress_bar_finishes_partial_line(self):
        stream = io.StringIO()
        stream.isatty = lambda: True
        bar = iodfu.ConsoleProgress(BleDfuDevice("A", "IOsonataOTA"), stream=stream)
        bar(30)
        bar.Close()
        bar.Close()
        self.assertTrue(stream.getvalue().endswith("\n"))
        self.assertEqual(stream.getvalue().count("\n"), 1)

    def test_ble_progress_bar_redirected(self):
        stream = io.StringIO()
        bar = iodfu.ConsoleProgress(BleDfuDevice("A", "IOsonataOTA"), stream=stream)
        for percent in (0, 1, 2, 9, 10, 11, 100):
            bar(percent)
        output = stream.getvalue()
        self.assertEqual(len(output.splitlines()), 3)
        self.assertNotIn("\r", output)

    def test_ble_dependency_missing(self):
        with patch.dict(sys.modules, {"bleak": None}):
            with self.assertRaisesRegex(DfuError, "requires bleak"):
                ScanBleDevices()

    def test_image_state_requires_single_primary(self):
        with self.assertRaises(DfuError):
            ParseImageState(IMAGE + IMAGE)

    def test_completed_installation(self):
        Update(self.Transport, DEVICE, self.Release, notify=lambda _: None)
        self.assertEqual([c[2] if c[1] == "device" else c[3] for c in
                          self.Runner.Calls],
                         ["list", "image-list", "image-upload", "image-list", "reset"])

    def test_failed_upload_never_requests_reset(self):
        self.Runner.FailUpload = True
        with self.assertRaises(DfuError):
            Update(self.Transport, DEVICE, self.Release, notify=lambda _: None)
        self.assertFalse(any("reset" in c for c in self.Runner.Calls))

    def test_hash_mismatch_never_requests_reset(self):
        self.Runner.Image = IMAGE.replace(DIGEST, "b" * 64)
        with self.assertRaises(DfuError):
            Update(self.Transport, DEVICE, self.Release, notify=lambda _: None)
        self.assertFalse(any("reset" in c for c in self.Runner.Calls))

    def test_changed_device_never_uploads(self):
        self.Runner.Listing = LISTING.replace("3763623F4A40D459", "AABBCCDDEEFF")
        with self.assertRaises(DfuError):
            Update(self.Transport, DEVICE, self.Release, notify=lambda _: None)
        self.assertFalse(any("image-upload" in c for c in self.Runner.Calls))

    def test_prepared_file_is_a_verified_private_copy(self):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "signed.bin"
            key = Path(directory) / "key.pem"
            source.write_bytes(b"test signed image")
            key.write_text("trusted key")

            def verify(args):
                self.assertEqual(Path(args[-1]).read_bytes(), source.read_bytes())
                return f"Image version: 1.3.0+0\nImage digest: {DIGEST}\n"

            with PrepareRelease(source, key, run=verify) as release:
                self.assertEqual(release.Version, "1.3.0")
                self.assertNotEqual(release.Path, source)
                copy = release.Path
                source.write_bytes(b"changed")
                self.assertEqual(copy.read_bytes(), b"test signed image")
            self.assertFalse(copy.exists())

    def test_cli_cancel_does_not_upload(self):
        @contextlib.contextmanager
        def prepared(*args):
            yield self.Release

        with patch.object(iodfu, "SmpUsbTransport", return_value=self.Transport), \
                patch.object(iodfu, "PrepareRelease", side_effect=prepared), \
                patch("sys.argv", ["iodfu.py", "update", "signed.bin", "--key", "key.pem"]), \
                patch("builtins.input", return_value="n"), \
                contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(iodfu.main(), 0)
        self.assertFalse(any("image-upload" in c for c in self.Runner.Calls))

    def test_cli_confirmed_update(self):
        @contextlib.contextmanager
        def prepared(*args):
            yield self.Release

        with patch.object(iodfu, "SmpUsbTransport", return_value=self.Transport), \
                patch.object(iodfu, "PrepareRelease", side_effect=prepared), \
                patch("sys.argv", ["iodfu.py", "update", "signed.bin", "--key", "key.pem"]), \
                patch("builtins.input", return_value="y"), \
                contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(iodfu.main(), 0)
        self.assertTrue(any("image-upload" in c for c in self.Runner.Calls))
        self.assertTrue(any("reset" in c for c in self.Runner.Calls))

    def test_verification_error_stops_preparation(self):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "signed.bin"
            key = Path(directory) / "key.pem"
            source.write_bytes(b"test")
            key.write_text("trusted key")

            def verify(args):
                raise DfuError("invalid signature")

            with self.assertRaises(DfuError):
                with PrepareRelease(source, key, run=verify):
                    self.fail("Invalid signature accepted")


class BleInstallationTest(unittest.IsolatedAsyncioTestCase):
    async def test_normal_signed_installation(self):
        calls = []
        progress = []
        device = BleDfuDevice("A", "IOsonataOTA")
        old = SimpleNamespace(slot=0, hash=bytes(32), version="1.2.0",
                              bootable=True, active=True, confirmed=True)
        staged = SimpleNamespace(slot=1, hash=bytes.fromhex(DIGEST), version="1.3.0",
                                 bootable=True, pending=False, permanent=False)
        pending = SimpleNamespace(**vars(staged))
        pending.pending = True
        pending.permanent = True
        running = SimpleNamespace(slot=0, hash=bytes.fromhex(DIGEST), version="1.3.0",
                                  bootable=True, active=True, confirmed=True)
        states = iter([[old], [old, staged], [old, pending], [running]])

        class Connection:
            def __init__(self, transport, identifier, timeout_s):
                calls.append(("connect", identifier))

            async def __aenter__(self):
                return self

            async def __aexit__(self, *args):
                pass

            async def request(self, command):
                calls.append(command)
                return SimpleNamespace(images=next(states) if command != "reset" else [])

            async def upload(self, data):
                calls.append("upload")
                yield len(data)

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "signed.bin"
            path.write_bytes(b"signed firmware")
            release = DfuRelease(path, "1.3.0", DIGEST)
            with patch("iodfu_ble.asyncio.sleep", new=AsyncMock()):
                result = await SmpBleTransport().RunInstallation(
                    device, release, lambda _: None, Connection, object,
                    lambda _: True, lambda: "read",
                    lambda **kwargs: ("confirm", kwargs), lambda: "reset", progress.append)
        self.assertTrue(result)
        self.assertEqual(progress, [0, 100])
        self.assertEqual(calls, [
            ("connect", "A"), "read", "upload", "read",
            ("confirm", {"hash": bytes.fromhex(DIGEST), "confirm": True}),
            "reset", ("connect", "A"), "read"])


if __name__ == "__main__":
    unittest.main()
