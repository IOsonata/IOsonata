#!/usr/bin/env python3
"""IODfu: simple signed firmware installation on an IOsonata device."""
import argparse
import os
import sys
import time
from pathlib import Path

from iodfu_host import DfuError, PrepareRelease, ScanBleDevices, SmpUsbTransport
from iodfu_ble import SmpBleTransport
from iodfu_sign import SignRelease


class ConsoleProgress:
    """Render upload progress in the same style as the USB client."""

    def __init__(self, device, stream=None, clock=time.monotonic):
        self.Device = device
        self.Stream = stream if stream is not None else sys.stdout
        self.Clock = clock
        self.Start = None
        self.Percent = -1
        self.LineOpen = False

    def __call__(self, percent):
        if self.Start is None:
            self.Start = self.Clock()
        if percent == self.Percent:
            return
        terminal = self.Stream.isatty()
        previous = self.Percent
        self.Percent = percent
        if not terminal and percent not in (0, 100) and percent // 10 == previous // 10:
            return
        elapsed = int(self.Clock() - self.Start)
        hours, remainder = divmod(elapsed, 3600)
        minutes, seconds = divmod(remainder, 60)
        filled = percent * 6 // 100
        bar = "#" * filled + "-" * (6 - filled)
        status = "Uploaded" if percent == 100 else "Uploading"
        line = (f"[{hours:02d}:{minutes:02d}:{seconds:02d}] {bar} {percent:3d}% "
                f"[{self.Device.Name}] {status}")
        if terminal:
            self.Stream.write("\r" + line + "\033[K")
            self.LineOpen = percent != 100
            if not self.LineOpen:
                self.Stream.write("\n")
        else:
            self.Stream.write(line + "\n")
        self.Stream.flush()

    def Close(self):
        if self.LineOpen:
            self.Stream.write("\n")
            self.Stream.flush()
            self.LineOpen = False


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="Command", required=True)
    listing = commands.add_parser("list", help="List USB devices or BLE candidates")
    listing.add_argument("--transport", choices=("usb", "ble"), default="usb")
    sign = commands.add_parser("sign", help="Sign a firmware release using its version")
    sign.add_argument("Input", type=Path)
    sign.add_argument("Output", type=Path)
    sign.add_argument("--key", type=Path, required=True, help="Product signing private key")
    sign.add_argument("--version", required=True, help="major.minor.revision[+build]")
    sign.add_argument("--slot-size", type=lambda v: int(v, 0), required=True)
    sign.add_argument("--header-size", type=lambda v: int(v, 0), default=0x20)
    sign.add_argument("--align", type=int, choices=(1, 2, 4, 8, 16, 32), default=4)
    update = commands.add_parser("update", help="Install a signed firmware release")
    update.add_argument("Firmware", type=Path)
    update.add_argument("--key", type=Path, default=os.environ.get("IODFU_VERIFY_KEY"),
                        help="Trusted product verification key (or IODFU_VERIFY_KEY)")
    update.add_argument("--transport", choices=("usb", "ble"), default="usb")
    update.add_argument("--port", help="Select a USB port")
    update.add_argument("--device", help="Select a BLE device identifier")
    args = parser.parse_args()

    transport = SmpUsbTransport()
    try:
        if args.Command == "sign":
            release = SignRelease(args.Input, args.Output, args.key, args.version,
                                  args.slot_size, args.header_size, args.align)
            print(f"Signed firmware: {release.Version} ({release.Path})")
            return 0
        if args.Command == "list":
            if args.transport == "ble":
                devices = ScanBleDevices()
                if not devices:
                    print("No IOsonataOTA BLE candidate found.")
                for device in devices:
                    print(f"{device.Name}  {device.Id}")
                return 0
            devices = transport.Devices()
            if not devices:
                print("No compatible IOsonata DFU device found.")
            for device in devices:
                print(f"{device.Name}  {device.Id}  {device.Port}")
            return 0

        if not args.key:
            raise DfuError("Set IODFU_VERIFY_KEY or supply the trusted product --key")
        if args.transport == "ble":
            if args.port:
                raise DfuError("Use --device for BLE selection")
            transport = SmpBleTransport()
            identifier = args.device
        else:
            if args.device:
                raise DfuError("Use --port for USB selection")
            identifier = args.port
        with PrepareRelease(args.Firmware, args.key) as release:
            device = transport.Select(identifier)
            print(f"Device:   {device.Name} ({device.Id})")
            if args.transport == "usb":
                print(f"Port:     {device.Port}")
            print(f"Firmware: {release.Version} (signature verified)")
            answer = input("Install this firmware now? [y/N] ").strip().lower()
            if answer not in ("y", "yes"):
                print("Update cancelled.")
                return 0
            if args.transport == "ble":
                progress = ConsoleProgress(device)
                try:
                    transport.Install(device, release, progress=progress)
                finally:
                    progress.Close()
            else:
                transport.Install(device, release)
        return 0
    except (DfuError, OSError, EOFError) as exc:
        print(f"IODfu: {exc}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("\nIODfu: stopped.", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
