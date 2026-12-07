"""Shared native nRF52840 development-board helpers."""
from pathlib import Path
import re
import shutil
import subprocess

from build_managed_power_clock import build_projects, locate_eclipse
from dfu_package_bench import MCU, ROOT, firmware, readback, require, run, word

BOOT = 0xF4000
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
