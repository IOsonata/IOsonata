#!/usr/bin/env python3
"""Read-only validation of an installed signed IOsonata firmware release.

Uses the existing nrfutil mcu-manager command or a captured image-list report.
Optionally checks recorded debugger return values. Does not reset, program,
erase, interrupt power, or alter the device.
"""
import argparse
from pathlib import Path
import re
import subprocess
import sys


def image_list(text):
    images = []
    current = None
    for line in text.splitlines():
        if line.strip() == "Image":
            current = {}
            images.append(current)
            continue
        if current is not None:
            name, sep, value = line.strip().partition(":")
            if sep and name in ("slot", "version", "hash", "bootable",
                                "confirmed", "active"):
                if name in current:
                    raise ValueError(f"Duplicate image field: {name}")
                current[name] = value.strip()
    return images


def check_image(text, version, digest, active=None):
    images = [image for image in image_list(text) if image.get("slot") == "0"]
    if len(images) != 1:
        raise ValueError("Expected exactly one slot 0 entry")
    image = images[0]
    expected = {
        "version": version,
        "hash": digest.lower(),
        "bootable": "true",
        "confirmed": "true",
    }
    if active is not None:
        expected["active"] = active
    return [(key, image.get(key), want)
            for key, want in expected.items()]


def check_counter(text, expected):
    values = []
    reading = False
    for line in text.splitlines():
        if line.startswith("Run till exit from"):
            reading = "DfuSecCntStored" in line
        match = re.fullmatch(r"Value returned is \$\d+ = (\d+)\s*", line)
        if match and reading:
            values.append(match.group(1))
            reading = False
    if not values:
        raise ValueError("No DfuSecCntStored debugger return value found")
    return [(f"counter reading {i + 1}", str(int(value)), str(expected))
            for i, value in enumerate(values)]


def report(results):
    passed = True
    for key, actual, expected in results:
        ok = actual == expected
        passed &= ok
        print(f"{key}: {'PASS' if ok else 'FAIL'} "
              f"(actual={actual}, expected={expected})")
    return passed


def signed_image_info(path, key):
    result = subprocess.run(
        [sys.executable, "-m", "imgtool.main", "verify", "-k",
         str(key), str(path)],
        capture_output=True, text=True, check=True, timeout=30)
    version = re.search(r"^Image version: (\S+)\s*$", result.stdout,
                        flags=re.MULTILINE)
    digest = re.search(r"^Image digest: ([0-9a-fA-F]{64})\s*$", result.stdout,
                       flags=re.MULTILINE)
    if not version or not digest:
        raise ValueError("Could not read verified image version and digest")
    return version.group(1).removesuffix("+0"), digest.group(1).lower()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--port", help="Explicit native USB CDC callout")
    source.add_argument("--image-list-log", type=Path,
                        help="Saved nrfutil image-list output")
    parser.add_argument("--signed-image", type=Path, help="Signed firmware file")
    parser.add_argument("--key", type=Path, help="Trusted verification key")
    parser.add_argument("--version")
    parser.add_argument("--sha256",
                        help="Expected signed image SHA-256 digest")
    parser.add_argument("--active", choices=("true", "false"))
    parser.add_argument("--counter", type=int)
    parser.add_argument("--counter-log", type=Path, action="append", default=[],
                        help="Saved read-only debugger output; may be repeated")
    args = parser.parse_args()
    if args.signed_image:
        if not args.key or args.version is not None or args.sha256 is not None:
            parser.error("--signed-image requires --key, without --version/--sha256")
    elif args.key or not args.version or not args.sha256:
        parser.error("Supply --signed-image and --key, or --version and --sha256")
    elif not re.fullmatch(r"[0-9a-fA-F]{64}", args.sha256):
        parser.error("--sha256 must contain 64 hexadecimal digits")
    if bool(args.counter_log) != (args.counter is not None):
        parser.error("--counter and --counter-log must be supplied together")
    if args.counter is not None and not 0 <= args.counter <= 0xffffffff:
        parser.error("--counter must be a 32-bit unsigned integer")

    try:
        if args.signed_image:
            version, digest = signed_image_info(args.signed_image, args.key)
            print("Local signed image verification: PASS")
        else:
            version, digest = args.version, args.sha256
        if args.port:
            result = subprocess.run(
                ["nrfutil", "mcu-manager", "serial", "image-list",
                 "--serial-port", args.port],
                capture_output=True, text=True, check=True, timeout=30)
            text = result.stdout
        else:
            text = args.image_list_log.read_text()

        passed = report(check_image(text, version, digest, args.active))
        for log in args.counter_log:
            print(f"Counter evidence: {log.name}")
            passed &= report(check_counter(log.read_text(), args.counter))
        if not args.counter_log:
            print("Stored counter: NOT CHECKED (no debugger evidence supplied)")
    except (OSError, ValueError, subprocess.SubprocessError) as exc:
        print(f"Validation error: {exc}", file=sys.stderr)
        return 1

    print(f"Recorded checks: {'PASS' if passed else 'FAIL'}")
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
