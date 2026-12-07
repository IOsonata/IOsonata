#!/usr/bin/env python3
"""IODfu: simple signed firmware installation on an IOsonata USB device."""
import argparse
import os
import sys
from pathlib import Path

from iodfu_host import DfuError, PrepareRelease, SelectDevice, SmpUsbTransport, Update


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="Command", required=True)
    commands.add_parser("list", help="List compatible connected devices")
    update = commands.add_parser("update", help="Install a signed firmware release")
    update.add_argument("Firmware", type=Path)
    update.add_argument("--key", type=Path, default=os.environ.get("IODFU_VERIFY_KEY"),
                        help="Trusted product verification key (or IODFU_VERIFY_KEY)")
    update.add_argument("--port", help="Select a device if more than one is connected")
    args = parser.parse_args()

    transport = SmpUsbTransport()
    try:
        if args.Command == "list":
            devices = transport.Devices()
            if not devices:
                print("No compatible IOsonata DFU device found.")
            for device in devices:
                print(f"{device.Name}  {device.Id}  {device.Port}")
            return 0

        if not args.key:
            raise DfuError("Set IODFU_VERIFY_KEY or supply the trusted product --key")
        with PrepareRelease(args.Firmware, args.key) as release:
            device = SelectDevice(transport, args.port)
            print(f"Device:   {device.Name} ({device.Id})")
            print(f"Port:     {device.Port}")
            print(f"Firmware: {release.Version} (signature verified)")
            answer = input("Install this firmware now? [y/N] ").strip().lower()
            if answer not in ("y", "yes"):
                print("Update cancelled.")
                return 0
            Update(transport, device, release)
        return 0
    except (DfuError, OSError, EOFError) as exc:
        print(f"IODfu: {exc}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("\nIODfu: stopped.", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
