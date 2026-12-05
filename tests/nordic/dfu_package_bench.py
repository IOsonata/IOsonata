#!/usr/bin/env python3
"""Provision and exercise Nordic Secure DFU on a dedicated nRF52840 DK."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import time
from urllib.request import urlretrieve
from zipfile import ZipFile
import zlib

from build_managed_power_clock import build_projects, locate_eclipse

ROOT = Path(__file__).resolve().parents[2]
MCU = ROOT / "ARM/Nordic/nRF52/nRF52840"
SD = ROOT.parent / "external/nRF5_SDK/components/softdevice/s140/hex/s140_nrf52_7.2.0_softdevice.hex"
KEY = ROOT / "ARM/Nordic/src/iosonata_dfukey.pem"
APP = 0x27000
BOOT = 0xE0000
STAGE = 0x95000
SETTINGS = 0xFF000
CRC = "VALIDATE_GENERATED_CRC"
SHA = "VALIDATE_GENERATED_SHA256"


def require(condition, message):
    if not condition:
        raise ValueError(message)


def word(image, addr):
    return int.from_bytes(image.gets(addr, 4), "little")


def run(*args, **kwargs):
    subprocess.run([str(x) for x in args], check=True, **kwargs)


def bench_python(hardware, work, *, signing=False, ble=False, jlink=False):
    # IOcomposer installs these packages in Tools/Python on the developer's machine.
    imports = "from intelhex import IntelHex"
    packages = ["intelhex==2.3.0"]
    if hardware:
        imports += "\nfrom serial import Serial\nfrom serial.tools import list_ports"
        packages.append("pyserial==3.5")
    if signing:
        imports += "\nfrom imgtool.main import imgtool"
        packages.append("imgtool==2.5.2")
    if ble:
        imports += "\nfrom smpclient.transport.ble import SMPBLETransport"
        packages.append("smpclient[ble]==7.4.0")
    if jlink:
        imports += "\nfrom pylink import JLink"
        packages.append("pylink-square==2.1.1")
    python = Path("Scripts/python.exe" if os.name == "nt" else "bin/python3")
    roots = [ROOT.parent, Path.home() / "IOcomposer"]
    if os.environ.get("IOCOMPOSER_HOME"):
        roots.insert(0, Path(os.environ["IOCOMPOSER_HOME"]))
    candidates = [Path(sys.executable)] + [root / "Tools/Python" / python for root in roots]
    for candidate in dict.fromkeys(candidates):
        if candidate.is_file() and subprocess.run(
                [str(candidate), "-c", imports], stderr=subprocess.DEVNULL).returncode == 0:
            return candidate

    # Keep pip and the bench dependencies isolated from the invoking Python.
    env = work / "python"
    print("Installing " + ", ".join(packages) + " in a temporary bench environment", flush=True)
    run(sys.executable, "-m", "venv", env)
    candidate = env / python
    run(candidate, "-m", "pip", "install", "--disable-pip-version-check", *packages)
    run(candidate, "-c", imports)
    return candidate


def nordic_cli():
    require(shutil.which("nrfutil"), "Install Nordic nrfutil with nrf5sdk-tools, or pc-nrfutil 6.x")
    for cmd in (["nrfutil", "nrf5sdk-tools"], ["nrfutil"]):
        p = subprocess.run(cmd + ["pkg", "generate", "--help"], capture_output=True, text=True)
        if p.returncode == 0 and "--hw-version" in p.stdout:
            return cmd
    raise ValueError("Install the nrfutil nrf5sdk-tools command or Nordic pc-nrfutil 6.x")


def managed_images(args, work):
    if args.app_hex and args.boot_hex:
        return args.app_hex.resolve(), args.boot_hex.resolve()
    require(not (args.app_hex or args.boot_hex), "Supply both --app-hex and --boot-hex")
    eclipse = locate_eclipse(None)
    projects = [(MCU / "lib/ioc", "Release"),
                (MCU / "exemples/dfu_usb/ioc", "Release_Package"),
                (MCU / "exemples/NordicPackageOta/ioc", "Release")]
    # CDT does not guarantee command-line build order. Both images link the
    # Release archive, so finish that first, then build the images together.
    build_projects(eclipse, work, projects[:1])
    build_projects(eclipse, work, projects[1:])
    images = []
    for project, config in projects[1:]:
        target = project / config / project.parent.name
        image = target.with_suffix(".hex")
        if not image.is_file():
            image = work / (target.name + ".hex")
            run("arm-none-eabi-objcopy", "-O", "ihex", target.with_suffix(".elf"), image)
        images.append(image)
    return images[1], images[0]


def firmware(image, start, limit):
    spans = [(a, b) for a, b in image.segments() if a < 0x10000000]
    require(spans and spans[0][0] == start and spans[-1][1] <= limit, "Unexpected image layout")
    require(0x20000000 < word(image, start) <= 0x20040000, "Invalid initial stack pointer")
    entry = word(image, start + 4)
    require(entry & 1 and start <= entry - 1 < spans[-1][1], "Invalid reset vector")
    return image.tobinstr(start=start, end=(spans[-1][1] + 3) // 4 * 4 - 1)


def zip_entry(filename):
    with ZipFile(filename) as package:
        entries = json.loads(package.read("manifest.json"))["manifest"]
        require(len(entries) == 1, "Expected one Nordic manifest entry")
        entry = next(iter(entries.values()))
        return package.read(entry["dat_file"]), package.read(entry["bin_file"])


def prepare(args, out, work, cli):
    from intelhex import IntelHex
    sd_path = args.softdevice.resolve()
    sd_image = IntelHex(str(sd_path))
    require(sd_image.gets(0x300C, 2) == b"\x00\x01" and word(sd_image, 0x3008) == APP,
            "Expected S140 7.2.0 with an application base of 0x27000")
    sd = sd_image.tobinstr(start=0x1000, end=((sd_image.maxaddr() + 4) // 4) * 4 - 1)
    app_path, boot_path = managed_images(args, work)
    app_image, boot_image = IntelHex(str(app_path)), IntelHex(str(boot_path))
    app = firmware(app_image, APP, STAGE)
    boot = firmware(boot_image, BOOT, 0xFE000)
    require((word(boot_image, 0x10001014), word(boot_image, 0x10001018)) == (BOOT, 0xFE000),
            "Bootloader is missing the Release_Package UICR addresses")
    # Verify both images use the public key matching the bench signing key.
    keyfile = out / "public.c"
    run(*cli, "keys", "display", "--key", "pk", "--format", "code", "--out_file", keyfile, KEY)
    source = keyfile.read_text().split("pk[64]", 1)[-1].split("{", 1)[-1].split("}", 1)[0]
    public = bytes(int(x, 16) for x in re.findall(r"0x([0-9a-fA-F]{2})\b", source))
    require(len(public) == 64 and public in app and public in boot, "Bench public key mismatch")
    app2 = app + b"IOsonata APP 002"
    boot2 = boot + b"IOsonata BL  002"
    boot3 = boot + b"IOsonata BL  003"
    for name, data in [("app1", app), ("app2", app2), ("boot2", boot2), ("boot3", boot3)]:
        (out / (name + ".bin")).write_bytes(data)
    # Use Nordic's generator for both settings pages and signed wire packages.
    run(*cli, "settings", "generate", "--family", "NRF52840", "--application", app_path,
        "--application-version", 1, "--bootloader-version", 1, "--bl-settings-version", 2,
        "--softdevice", sd_path, "--sd-boot-validation", CRC, "--app-boot-validation", CRC,
        out / "settings.hex", cwd=out)
    factory = IntelHex()
    for image in [sd_image, app_image, boot_image, IntelHex(str(out / "settings.hex"))]:
        image.start_addr = None
        factory.merge(image)
    factory.write_hex_file(str(out / "factory.hex"))
    # Each row describes the installed state expected after that transfer.
    cases = [
        ("application", ["--application", "app2.bin", "--application-version", 2], app2, app2, boot, 2, 1, 1),
        ("downgrade", ["--application", "app1.bin", "--application-version", 1], app, app2, boot, 2, 1, 1),
        ("bootloader", ["--bootloader", "boot2.bin", "--bootloader-version", 2], boot2, app2, boot2, 2, 2, 1),
        ("softdevice", ["--softdevice", sd_path, "--sd-boot-validation", SHA], sd, app2, boot2, 2, 2, 2),
        ("combined", ["--softdevice", sd_path, "--bootloader", "boot3.bin", "--bootloader-version", 3,
                      "--sd-boot-validation", CRC], sd + boot3, app2, boot3, 2, 3, 1),
    ]
    steps = []
    for name, flags, expected, installed_app, installed_boot, av, bv, validation in cases:
        package = out / (name + ".zip")
        run(*cli, "pkg", "generate", "--hw-version", 52, "--sd-req", "0x100", "--key-file", KEY,
            *flags, package, cwd=out)
        init, data = zip_entry(package)
        require(data == expected, name + " package contents differ from input firmware")
        steps.append((package, init, data, installed_app, installed_boot, av, bv, validation))
    verify(factory, app, boot, sd, 1, 1, 1)
    return sd, app, boot, steps


def verify(image, app, boot, sd, app_version, boot_version, validation):
    for name, addr, data in [("application", APP, app), ("bootloader", BOOT, boot), ("S140", 0x1000, sd)]:
        require(image.tobinstr(start=addr, size=len(data)) == data, name + " flash readback mismatch")
    settings = image.gets(SETTINGS, 0x323)
    require(zlib.crc32(settings[4:0x5C]) == word(image, SETTINGS), "Settings CRC mismatch")
    require(zlib.crc32(settings[0x260:]) == word(image, SETTINGS + 0x25C), "Boot validation CRC mismatch")
    version, installed_app, installed_boot = struct.unpack_from("<3I", settings, 4)
    require((version, installed_app, installed_boot) == (2, app_version, boot_version),
            f"Settings v{version}, app v{installed_app}, boot v{installed_boot}; "
            f"expected settings v2, app v{app_version}, boot v{boot_version}")
    require(struct.unpack_from("<3I", settings, 0x18) == (len(app), zlib.crc32(app), 1), "Invalid application bank")
    require(word(image, SETTINGS + 0x2C) == 0, "SDK still has a pending bank")
    digest = struct.pack("<I", zlib.crc32(sd)) if validation == 1 else hashlib.sha256(sd).digest()
    require(settings[0x260] == validation and settings[0x261:0x261+len(digest)] == digest,
            "Installed SoftDevice validation mismatch")


def consumed(image, init, data):
    length, offset, size, magic, marker = struct.unpack("<5I", image.gets(STAGE, 20))
    require((length, offset, size, magic, marker) ==
            (len(init), 32 + ((len(init) + 15) & ~15), len(data), 0x474B504E, 0),
            "Bootloader has not consumed this staged package")
    require(image.gets(STAGE + 32, len(init)) == init, "Staged init packet differs from this transfer")


def ping(port):
    import serial
    with serial.Serial(port, 115200, timeout=0.25, write_timeout=1) as uart:
        # Use a new SLIP delimiter and nonce to discard stale replies across resets.
        deadline = time.monotonic() + 60
        token = 1
        while time.monotonic() < deadline:
            uart.reset_input_buffer()
            uart.write(bytes((0xC0, 9, token, 0xC0)))
            expected = bytes((0x60, 9, 1, token, 0xC0))
            if expected in uart.read(len(expected) + 1):
                return
            token = token % 127 + 1
        raise ValueError("No Nordic DFU application ping on " + port)


def report_transfer_state(port, init, data):
    """Read the receiver offsets before the temporary signed package is removed."""
    import serial
    with serial.Serial(port, 115200, timeout=1, write_timeout=1) as uart:
        for kind, name, payload in ((1, "init packet", init), (2, "firmware", data)):
            uart.write(bytes((6, kind, 0xC0)))  # SELECT
            frame = uart.read_until(b"\xc0", size=32)
            reply = frame[:-1].replace(b"\xdb\xdc", b"\xc0").replace(b"\xdb\xdd", b"\xdb")
            if not frame.endswith(b"\xc0") or len(reply) != 15 or reply[:3] != b"\x60\x06\x01":
                print(f"No valid SELECT reply for {name}", flush=True)
                return
            _, offset, crc = struct.unpack_from("<III", reply, 3)
            print(f"{name}: receiver has {offset}/{len(payload)} bytes, CRC 0x{crc:08x}", flush=True)
            if offset <= len(payload):
                print(f"  Package CRC at that offset: 0x{zlib.crc32(payload[:offset]):08x}", flush=True)


def select_probe(snr):
    ids = subprocess.check_output(["nrfjprog", "--ids"], text=True).split()
    sn = snr or (ids[0] if len(ids) == 1 else None)
    require(sn and sn in ids, "Select the target DK with --snr")
    probe = ["nrfjprog", "-f", "NRF52", "--snr", sn]
    part = subprocess.check_output(probe + ["--memrd", "0x10000100", "--n", "4"], text=True)
    require(re.search(r"0x10000100:\s+(?:0x)?00052840\b", part, re.I), "Probe did not identify an nRF52840")
    return probe


def select_dk(args):
    from serial.tools import list_ports
    probe = select_probe(args.snr)
    sn = probe[-1]
    available = list(list_ports.comports())
    ports = [p.device for p in available if p.vid == 0x1366 and
             (p.serial_number or "").lstrip("0") == sn.lstrip("0")]
    port = args.port or (ports[0] if len(ports) == 1 else None)
    require(port, "Select the DK debug-probe virtual COM port with --port")
    selected = next((p for p in available if p.device == port), None)
    require(selected, "UART port is unavailable: " + port)
    if selected.vid == 0x1366 and selected.serial_number:
        require(port in ports, "UART and SWD identify different J-Link probes")
    return probe, port


def readback(probe, out):
    from intelhex import IntelHex
    path = out / "readback.hex"
    path.unlink(missing_ok=True)
    run(*probe, "--readcode", path)
    run(*probe, "--run")
    return IntelHex(str(path))


def bench(args, out, cli, sd, app, boot, steps):
    probe, port = select_dk(args)
    print(f"Erasing nRF52840 on probe {probe[-1]}, UART {port}", flush=True)
    run(*probe, "--eraseall")
    run(*probe, "--program", out / "factory.hex", "--verify")
    run(*probe, "--reset")

    ping(port)
    verify(readback(probe, out), app, boot, sd, 1, 1, 1)
    print("Factory application and bootloader v1 PASS", flush=True)
    for package, init, data, installed_app, installed_boot, av, bv, validation in steps:
        transfer(cli, port, package, init, data)
        image = readback(probe, out)
        consumed(image, init, data)
        verify(image, installed_app, installed_boot, sd, av, bv, validation)
        print(f"{package.stem} PASS (application v{av}, bootloader v{bv})", flush=True)


def transfer(cli, port, package, init, data):
    print(f"Testing {package.stem}", flush=True)
    try:
        run(*cli, "dfu", "serial", "--package", package, "--port", port,
            "--baud-rate", 115200, "--flow-control", 0, "--packet-receipt-notification", 1)
    except subprocess.CalledProcessError:
        try:
            report_transfer_state(port, init, data)
        except OSError as err:
            print(f"Could not read DFU receiver state: {err}", flush=True)
        raise
    ping(port)


def upgrade_s140(args, out, cli):
    from intelhex import IntelHex
    filename = "s140_nrf52_7.3.0_softdevice.hex"
    path = args.upgrade_s140
    if path is True:
        path = out / filename
        url = ("https://raw.githubusercontent.com/adafruit/Adafruit_nRF52_Bootloader/"
               "110d60de03496d75c1b5a8dabcbf06c856f7b58e/"
               "lib/softdevice/s140_nrf52_7.3.0/" + filename)
        urlretrieve(url, path)
    target = IntelHex(str(path))
    require(target.maxaddr() == 0x26497, "Unexpected S140 7.3.0 image extent")
    sd = target.tobinstr(start=0x1000, end=target.maxaddr())
    require(hashlib.sha256(sd).hexdigest() ==
            "fbd42f29af8f95309e7aaef9f60994e4749526c3e0c08cb30a8bf44bbda78663",
            "Expected the Nordic S140 7.3.0 firmware")
    package = out / "s140-7.3.0.zip"
    run(*cli, "pkg", "generate", "--hw-version", 52, "--sd-req", "0x100", "--key-file", KEY,
        "--softdevice", path.resolve(), "--sd-boot-validation", SHA, package, cwd=out)
    init, data = zip_entry(package)
    require(data == sd, "Generated package differs from S140 7.3.0")

    probe, port = select_dk(args)
    before = readback(probe, out)
    old_sd = before.tobinstr(start=0x1000, size=153140)
    require(hashlib.sha256(old_sd).hexdigest() ==
            "192af010d0c5ca2111e14e644c02f79ac149f980c5ce7c729b006b1cf70eafd2",
            "Expected installed S140 7.2.0 before transfer")
    size = word(before, SETTINGS + 0x18)
    require(0 < size <= STAGE - APP, "Invalid installed application size")
    app = before.tobinstr(start=APP, size=size)
    boot = before.tobinstr(start=BOOT, end=0xFE000 - 1)
    require(app.endswith(b"IOsonata APP 002") and b"IOsonata BL  003" in boot,
            "Expected the completed package bench application and bootloader")
    verify(before, app, boot, old_sd, 2, 3, 1)
    print("Installed S140 7.2.0, bench application v2 and bootloader v3 verified", flush=True)
    # Start the verified application after the SWD reads, before waiting on UART.
    run(*probe, "--reset")
    try:
        ping(port)
    except ValueError:
        print("No application reply after reset. Reading CPU registers before resuming the DK.", flush=True)
        subprocess.run([*probe, "--readregs"], check=False)
        subprocess.run([*probe, "--run"], check=False)
        raise
    transfer(cli, port, package, init, data)
    after = readback(probe, out)
    consumed(after, init, data)
    verify(after, app, boot, sd, 2, 3, 2)
    print("S140 7.2.0 -> 7.3.0 PASS (application v2, bootloader v3)", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--prepare", type=Path, metavar="DIR", help="Create bench files in a new directory without a DK")
    mode.add_argument("--erase-and-test", action="store_true", help="Erase the selected DK, provision it and test all packages")
    mode.add_argument("--upgrade-s140", nargs="?", const=True, type=Path, metavar="HEX",
                      help="Upgrade the completed DK bench from S140 7.2.0 to 7.3.0 in place; "
                           "download the pinned HEX or use a local copy")
    parser.add_argument("--snr", help="J-Link serial number")
    parser.add_argument("--port", help="DK debug-probe virtual COM port")
    parser.add_argument("--softdevice", type=Path, default=SD)
    parser.add_argument("--app-hex", type=Path)
    parser.add_argument("--boot-hex", type=Path)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as scratch:
        work = Path(scratch)
        hardware = args.erase_and_test or args.upgrade_s140 is not None
        python = bench_python(hardware, work)
        if python != Path(sys.executable):
            sys.exit(subprocess.call([str(python), __file__, *sys.argv[1:]]))
        cli = nordic_cli()
        if hardware:
            require(shutil.which("nrfjprog"), "Install Nordic nrfjprog with J-Link support")
        out = args.prepare.resolve() if args.prepare else work / "bench"
        out.mkdir()
        if args.upgrade_s140 is not None:
            upgrade_s140(args, out, cli)
            return
        fixtures = prepare(args, out, work / "workspace", cli)
        if args.erase_and_test:
            bench(args, out, cli, *fixtures)
        else:
            print("Factory image and five Nordic packages prepared and checked.")


if __name__ == "__main__":
    try:
        main()
    except (OSError, RuntimeError, ValueError, subprocess.CalledProcessError) as err:
        sys.exit(str(err))
