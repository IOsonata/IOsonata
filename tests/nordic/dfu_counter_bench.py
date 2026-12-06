#!/usr/bin/env python3
"""Test the native DfuBoot permanent-install counter on a dedicated nRF52840 DK."""
import argparse
import asyncio
from pathlib import Path
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import time

from build_managed_power_clock import build_projects, locate_eclipse
from dfu_package_bench import (MCU, ROOT, SD, bench_python, firmware, readback,
                               require, run, select_probe, word)

APP, COUNTER, STAGE, STAGE_END, RECORD, BOOT = (
    0x27000, 0x8A000, 0x8B000, 0xF1000, 0xF3000, 0xF4000)
UNIT = 16
PENDING = STAGE_END - 2 * UNIT
DONE = STAGE_END - UNIT
KEY = ROOT / "exemples/dfu/dfu_dev_key.pem"


def read_core_register(link, *names):
    # PyLink 2.1.1's name lookup passes the list position to the DLL. The
    # probe returns actual register IDs, which can have gaps.
    for register in link.register_list():
        if link.register_name(register).upper() in names:
            return link.register_read(register)
    raise ValueError(f"J-Link did not report register {names[0]}")


def read_pc(link):
    return read_core_register(link, "R15 (PC)", "PC", "R15")


def managed_hex(work):
    eclipse = locate_eclipse(None)
    build_projects(eclipse, work, [(MCU / "lib/ioc", "Release")])
    projects = [MCU / "exemples" / name / "ioc" for name in ("BleOta", "DfuBoot")]
    build_projects(eclipse, work, [(project, "Release") for project in projects])
    return [release_hex(project, work) for project in projects]


def release_hex(project, work):
    target = project / "Release" / project.parent.name
    image = target.with_suffix(".hex")
    elf = target.with_suffix(".elf")
    if image.is_file() and (not elf.is_file() or image.stat().st_mtime_ns >= elf.stat().st_mtime_ns):
        return image
    objcopy = shutil.which("arm-none-eabi-objcopy")
    if not objcopy:
        objcopy = next(Path("/opt/xPacks").glob("xpack-arm-none-eabi-*/bin/arm-none-eabi-objcopy"), None)
    require(objcopy, "arm-none-eabi-objcopy is needed to convert the Release ELF")
    image = work / (target.name + ".hex")
    run(objcopy, "-O", "ihex", elf, image)
    return image


def sign_fixture(out, app, name, counter):
    payload = app + name.encode("ascii")
    require(len(payload) <= COUNTER - APP, "Bench application exceeds slot 0")
    raw = out / (name + ".bin")
    signed = out / (name + ".signed.bin")
    raw.write_bytes(payload)
    tool = [sys.executable, "-m", "imgtool.main"]
    run(*tool, "sign", "-k", KEY, "-v", "1.0.0", "--security-counter", counter,
        "--header-size", "0x20", "--pad-header", "--align", 4,
        "--slot-size", PENDING - STAGE, raw, signed)
    run(*tool, "verify", "-k", KEY, signed)
    image = signed.read_bytes()
    require(image[32:32 + len(payload)] == payload and len(image) <= PENDING - STAGE,
            "Unexpected signed image size or payload")
    return payload, image


def record_body(payload, image):
    tlvs = image[32 + len(payload):]
    return struct.pack("<HH", 32, len(tlvs)) + image[:32] + tlvs


def boot_code(boot):
    require(word(boot, 0x10001014) == BOOT, "Native DfuBoot UICR address mismatch")
    code = firmware(boot, BOOT, 0x100000)
    key_source = (KEY.parent / "dfu_boot_key.c").read_text().split("{", 1)[1].split("}", 1)[0]
    public = bytes(int(x, 16) for x in re.findall(r"0x([0-9a-fA-F]{2})", key_source))
    require(len(public) == 91 and public in code, "Expected native DfuBoot development public key")
    return code


def refresh_boot(out, probe):
    from intelhex import IntelHex
    address = subprocess.check_output([*probe, "--memrd", "0x10001014", "--n", "4"], text=True)
    require(re.search(rf"0x10001014:\s+(?:0x)?{BOOT:08x}\b", address, re.I),
            "This DK does not have the native DfuBoot UICR layout")
    project = MCU / "exemples/DfuBoot/ioc"
    eclipse = locate_eclipse(None)
    workspace = out / "workspace"
    for directory in (MCU / "lib/ioc", project):
        build_projects(eclipse, workspace, [(directory, "Release")])
    code = boot_code(IntelHex(str(release_hex(project, out))))
    # The managed HEX also contains UICR. Program only the stage 0 flash pages.
    image = IntelHex()
    image.puts(BOOT, code)
    path = out / "stage0.hex"
    image.write_hex_file(str(path))
    run(*probe, "--program", path, "--sectorerase", "--verify")


def prepare(out, sd_path, app_path, boot_path):
    from intelhex import IntelHex
    sd = IntelHex(str(sd_path))
    boot = IntelHex(str(boot_path))
    require(sd.minaddr() == 0 and sd.maxaddr() < APP and word(sd, 0x3008) == APP
            and sd.gets(0x300C, 2) == b"\x00\x01", "Expected S140 7.2.0 with MBR")
    boot_code(boot)
    app = firmware(IntelHex(str(app_path)), APP, COUNTER)
    sd.start_addr = boot.start_addr = None
    sd.merge(boot)
    # SW5 on the nRF52840 DK drives P0.18. A chip erase clears both UICR selectors.
    sd.puts(0x10001200, struct.pack("<II", 18, 18))
    sd.write_hex_file(str(out / "factory.hex"))
    fixtures = {}
    for name, counter in (("one", 1), ("two", 2), ("two-peer", 2)):
        payload, image = sign_fixture(out, app, name, counter)
        stage = IntelHex()
        stage.puts(STAGE, image)
        stage.puts(PENDING, b"PEND")
        stage.puts(DONE, b"\xff" * UNIT)
        stage.write_hex_file(str(out / (name + ".hex")))
        fixtures[name] = (payload, record_body(payload, image))
    return fixtures


def check_install(image, fixture, counters):
    payload, body = fixture
    require(image.gets(DONE, 4) == b"DONE", "Stage 0 did not consume the pending image")
    require(image.gets(APP, len(payload)) == payload, "Installed application differs")
    require(image.gets(RECORD, 4) == b"DREC" and image.gets(RECORD + UNIT, len(body)) == body,
            "Installed signed record differs")
    require(image.gets(COUNTER, STAGE - COUNTER) == counter_page(counters),
            "Unexpected counter page contents")


def counter_page(counters):
    page = b"".join(struct.pack("<4sIII", b"SCNT", n, 0xffffffff ^ n, 0xffffffff)
                    for n in counters)
    return page.ljust(STAGE - COUNTER, b"\xff")


def bench(probe, out, fixtures):
    print(f"Replacing the firmware on dedicated nRF52840 probe {probe[-1]}", flush=True)
    run(*probe, "--eraseall")
    run(*probe, "--program", out / "factory.hex", "--verify")
    for candidate, active, counters in (("one", "one", [1]), ("two", "two", [1, 2]),
                                         ("one", "two", [1, 2]), ("two-peer", "two-peer", [1, 2])):
        # Only the slot 1 payload and its trailer pages are erased by this HEX.
        run(*probe, "--program", out / (candidate + ".hex"), "--sectorerase", "--verify")
        run(*probe, "--reset")
        deadline = time.monotonic() + 60
        while True:
            time.sleep(2)
            image = readback(probe, out)
            if image.gets(DONE, 4) == b"DONE" or time.monotonic() >= deadline:
                break
        check_install(image, fixtures[active], counters)
        print(f"Candidate {candidate}, installed {active}, stored counter {counters[-1]} PASS",
              flush=True)


def ble_bench(out, args):
    from intelhex import IntelHex
    from dfu_ble_interrupt import interrupt, image_digest

    target = MCU / "exemples/BleOta/ioc/Release/BleOta"
    path = args.app_hex or target.with_suffix(".hex")
    if not args.app_hex and not path.is_file():
        path = out / "BleOta.hex"
        run("arm-none-eabi-objcopy", "-O", "ihex", target.with_suffix(".elf"), path)
    app = firmware(IntelHex(str(path)), APP, COUNTER)
    if args.usb_recovery_cut:
        from dfu_usb_recovery_cut import recovery_cut
        asyncio.run(recovery_cut(out, args, app))
    elif args.install_power_cut:
        from dfu_install_cut import install_power_cut
        asyncio.run(install_power_cut(out, args, app))
    else:
        _, peer = sign_fixture(out, app, "two-peer", 2)
        _, candidate = sign_fixture(out, app, "ble-interrupt", 2)
        asyncio.run(interrupt(args.ble_interrupt, image_digest(peer), candidate))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group(required=True)
    modes.add_argument("--prepare", metavar="DIR", type=Path, help="Write fixtures without a board")
    modes.add_argument("--erase-and-test", action="store_true", help="Erase and reprovision the DK")
    modes.add_argument("--ble-interrupt", nargs="?", const="IOsonataOTA", metavar="DEVICE",
                       help="Interrupt a BLE upload on the DK left running two-peer")
    modes.add_argument("--install-power-cut", nargs="?", const="IOsonataOTA", metavar="DEVICE",
                       help="Halt during the next counter increase for a physical power cut")
    modes.add_argument("--usb-recovery-cut", nargs="?", const="IOsonataOTA", metavar="DEVICE",
                       help="Interrupt a native USB recovery upload on the counter 4 DK")
    parser.add_argument("--refresh-boot", action="store_true",
                        help="Clean-build and flash only DfuBoot before the USB recovery cut")
    parser.add_argument("--snr", help="J-Link probe serial number")
    parser.add_argument("--softdevice", type=Path, default=SD)
    parser.add_argument("--app-hex", type=Path)
    parser.add_argument("--boot-hex", type=Path)
    args = parser.parse_args()
    require(not args.refresh_boot or args.usb_recovery_cut, "--refresh-boot requires --usb-recovery-cut")
    use_ble = bool(args.ble_interrupt or args.install_power_cut or args.usb_recovery_cut)
    if use_ble:
        require(not args.boot_hex, "BLE bench modes only use the application HEX")
    else:
        require(bool(args.app_hex) == bool(args.boot_hex), "Supply both --app-hex and --boot-hex")
    with tempfile.TemporaryDirectory() as scratch:
        work = Path(scratch)
        python = bench_python(bool(args.install_power_cut or args.usb_recovery_cut), work, signing=True, ble=use_ble,
                              jlink=bool(args.install_power_cut or args.usb_recovery_cut))
        if python != Path(sys.executable):
            sys.exit(subprocess.call([str(python), __file__, *sys.argv[1:]]))
        out = args.prepare or work / "bench"
        out.mkdir()
        if use_ble:
            ble_bench(out, args)
            return
        images = (args.app_hex, args.boot_hex) if args.app_hex else managed_hex(work / "workspace")
        fixtures = prepare(out, args.softdevice, *images)
        if args.erase_and_test:
            bench(select_probe(args.snr), out, fixtures)
        else:
            print("Prepared and verified three signed native images at version 1.0.0.")


if __name__ == "__main__":
    try:
        main()
    except (OSError, RuntimeError, ValueError, subprocess.CalledProcessError) as err:
        sys.exit(str(err))
