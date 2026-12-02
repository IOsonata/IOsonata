#!/usr/bin/env python3
"""Check the startup CPU clock register with the board request and vendor headers."""
import os
from pathlib import Path
import struct
import subprocess
import tempfile
import xml.etree.ElementTree as ET

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_MCLASS, UC_MODE_THUMB
from unicorn.arm_const import UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_R0, UC_ARM_REG_SP

ROOT = Path(__file__).resolve().parents[2] / "ARM/Nordic"
FLASH = 0x08000000
RAM = 0x20000000
STOP = FLASH + 0x1F000
REQUESTS = [0, 0xFFFFFFFF, 1, 64000000, 96000000, 96000001, 127999999,
            128000000, 192000000, 192000001, 256000000]


def options(config, suffix):
    option = next(item for item in config.iter("option") if item.get("superClass", "").endswith(suffix))
    return [value.get("value").strip('"') for value in option.findall("listOptionValue")]


def check(part, family, rates, source, mode, nonsecure, directory):
    project = ROOT / family / part / "lib/ioc"
    config = ET.parse(project / ".cproject").find(f'.//configuration[@name="{mode}"]')
    definitions = options(config, "c.compiler.defs")
    includes = [(project / mode / path).resolve() for path in options(config, "c.compiler.include.paths")]
    fixture = directory / "startup.c"
    elf = directory / "startup.elf"
    app53 = family == "nRF53"
    if app53:
        if nonsecure:
            definitions.append("NRF_TRUSTZONE_NONSECURE")
        clock = "NRF_CLOCK_NS" if nonsecure else "NRF_CLOCK_S"
        registers = [f"(uint32_t)&{clock}->HFCLKCTRL", "1U", "0U"]
        body = """
uint32_t SystemMicroSecLoopCnt;
McuOsc_t g_McuOsc;

void CheckRequest(uint32_t Request)
{
	g_McuOsc.CoreFreq = Request;
	SystemInit();
}
"""
    else:
        name = "nRF71CpuFreqSet" if family == "nRF71" else "nRF54LCpuFreqSet"
        registers = ["(uint32_t)&NRF_OSCILLATORS->PLL.FREQ"] + [
            f"OSCILLATORS_PLL_FREQ_FREQ_CK{rate}M" for rate in rates]
        body = f"void CheckRequest(uint32_t Request)\n{{\n\t{name}(Request);\n}}\n"
    fixture.write_text(f'#include "{source}"\n' + body +
                       "const uint32_t ClockSettings[] = {" + ", ".join(registers) + "};\n" +
                       ("const uint32_t TrimAddress = (uint32_t)&NRF_FICR_S->TRIMCNF[0].ADDR;\n" if app53 else ""))
    subprocess.run([os.environ.get("ARM_GCC", "arm-none-eabi-gcc"), "-mcpu=cortex-m33", "-mthumb",
                    "-Os" if mode == "Release" else "-O0", "-std=gnu17", "-ffunction-sections",
                    "-fdata-sections", *["-D" + name for name in definitions],
                    *["-I" + str(path) for path in includes], "-nostdlib", str(fixture),
                    "-Wl,--gc-sections,-u,ClockSettings,-e,CheckRequest",
                    *(["-Wl,-u,TrimAddress"] if app53 else []), "-Ttext=" + hex(FLASH),
                    "-Tdata=" + hex(RAM), "-lgcc", "-o", str(elf)], check=True)
    with elf.open("rb") as stream:
        image = ELFFile(stream)
        symbols = {s.name: s["st_value"] for s in image.get_section_by_name(".symtab").iter_symbols()}
        sections = [(s["sh_addr"], s.data()) for s in image.iter_sections()
                    if s["sh_flags"] & 2 and s["sh_type"] != "SHT_NOBITS"]

    for request in REQUESTS:
        expected = max(rates) if request in (0, 0xFFFFFFFF) else min(
            rates, key=lambda rate: (abs(rate * 1000000 - request), rate))
        cpu = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        cpu.mem_map(FLASH, 0x20000)
        cpu.mem_map(RAM, 0x80000)
        for address, content in sections:
            cpu.mem_write(address, content)
        count = len(registers)
        address, *encodings = struct.unpack("<" + "I" * count, cpu.mem_read(symbols["ClockSettings"], 4 * count))
        if app53:
            for base, size in [(0x00FF0000, 0x10000), (0x40000000, 0x100000), (0x50000000, 0x100000),
                               (0x50842000, 0x2000), (0xE000E000, 0x2000)]:
                cpu.mem_map(base, size)
            trim = int.from_bytes(cpu.mem_read(symbols["TrimAddress"], 4), "little")
            cpu.mem_write(trim, bytes([0xFF]) * 4)
        else:
            cpu.mem_map(address & ~0xFFF, 0x1000)
        # Start at 64 MHz so a retained higher frequency never requires a reset.
        cpu.mem_write(address, struct.pack("<I", encodings[0]))
        cpu.reg_write(UC_ARM_REG_SP, RAM + 0xFFF0)
        cpu.reg_write(UC_ARM_REG_LR, STOP | 1)
        cpu.reg_write(UC_ARM_REG_R0, request)
        cpu.emu_start(symbols["CheckRequest"] | 1, STOP, count=200000)
        actual = int.from_bytes(cpu.mem_read(address, 4), "little")
        assert cpu.reg_read(UC_ARM_REG_PC) == STOP and actual == encodings[rates.index(expected)], (part, request)
    print(part, mode, "nonsecure" if nonsecure else "secure", len(REQUESTS), "startup requests passed")


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as temp:
        directory = Path(temp)
        for mode in ("Debug", "Release"):
            for nonsecure in (False, True):
                source = ROOT / "nRF53/nRF5340_App/lib/src/system_nrf5340_application.c"
                check("nRF5340_App", "nRF53", [64, 128], source, mode, nonsecure, directory)
        for part in ("nRF54L15", "nRF54LM20A", "nRF54LM20B"):
            check(part, "nRF54", [64, 128], ROOT / "nRF54/src/system_nrf54l.c", "Release", False, directory)
        check("nRF7120x", "nRF71", [64, 128, 256], ROOT / "nRF71/src/system_nrf71.c", "Release", False, directory)
