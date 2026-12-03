#!/usr/bin/env python3
"""Run the D11 and D21 startup and CPU mode code against a PM register model.

Requires arm-none-eabi-gcc, unicorn and pyelftools. Oscillator-ready flags
are supplied by the model. Timing and oscillator lock need board tests.
"""
import os
import subprocess
import tempfile
from pathlib import Path

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_MCLASS, UC_MODE_THUMB, UC_HOOK_MEM_WRITE
from unicorn.arm_const import UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_R0, UC_ARM_REG_SP

ROOT = Path(__file__).resolve().parents[2]
SAMD = ROOT / "ARM/Microchip/SAMD"
PM_CPUSEL = 0x40000408
SYSCTRL_PCLKSR = 0x4000080C
SYSCTRL_DPLLSTATUS = 0x40000850
FLASH = 0x08000000
RAM = 0x20000000
RETURN = FLASH + 0xFFF0

FIXTURE = """
#include "coredev/system_core_clock.h"
uint32_t SystemMicroSecLoopCnt;

void SetRequest(uint32_t Freq)
{
	g_McuOsc.CoreFreq = Freq;
}

// A 32 kHz external main reference is below the DPLL input range.
void SetBadReference(void)
{
	g_McuOsc.CoreOsc.Type = OSC_TYPE_XTAL;
	g_McuOsc.CoreOsc.Freq = 32768U;
}
"""


def build(temp, device, part):
	source = temp / "fixture.c"
	source.write_text(FIXTURE)
	elf = temp / (device + ".elf")
	includes = [ROOT / "include", ROOT / "ARM/include", ROOT / "ARM/CMSIS/Core/Include",
	            SAMD / "include", SAMD / device / "include"]
	subprocess.run([os.environ.get("ARM_GCC", "arm-none-eabi-gcc"), "-Os", "-mthumb",
	                "-mcpu=cortex-m0plus", "-D__PROGRAM_START", "-D" + part,
	                *["-I" + str(path) for path in includes], "-nostdlib",
	                str(SAMD / "src/system_samd.c"), str(source), "-Ttext=" + hex(FLASH),
	                "-Tdata=" + hex(RAM), "-Wl,-e,SystemInit", "-lgcc", "-o", str(elf)],
	               check=True)
	with elf.open("rb") as stream:
		image = ELFFile(stream)
		symbols = {s.name: s["st_value"] for s in image.get_section_by_name(".symtab").iter_symbols()}
		sections = [(s["sh_addr"], s.data()) for s in image.iter_sections()
		            if s["sh_flags"] & 2 and s["sh_type"] != "SHT_NOBITS"]
	return symbols, sections


def check_case(symbols, sections, request, divider, fallback):
	cpu = Uc(UC_ARCH_ARM, UC_MODE_MCLASS | UC_MODE_THUMB)
	for address, size in [(FLASH, 0x10000), (RAM, 0x10000), (0x00800000, 0x10000),
	                      (0x40000000, 0x10000), (0x41004000, 0x1000)]:
		cpu.mem_map(address, size)
	for address, content in sections:
		cpu.mem_write(address, content)
	cpu.mem_write(SYSCTRL_PCLKSR, bytes([0xFF] * 4))
	cpu.mem_write(SYSCTRL_DPLLSTATUS, bytes([3]))  # LOCK and CLKRDY

	def write_divider(uc, access, address, size, value, data):
		dividers = uc.mem_read(PM_CPUSEL, 4)
		dividers[address - PM_CPUSEL] = value
		assert all(bus >= dividers[0] for bus in dividers[1:]), dividers

	cpu.hook_add(UC_HOOK_MEM_WRITE, write_divider, begin=PM_CPUSEL, end=PM_CPUSEL + 3)

	def call(name, arg=0):
		cpu.reg_write(UC_ARM_REG_SP, RAM + 0xFFF0)
		cpu.reg_write(UC_ARM_REG_LR, RETURN | 1)
		cpu.reg_write(UC_ARM_REG_R0, arg)
		cpu.emu_start(symbols[name] | 1, RETURN, count=100000)
		assert cpu.reg_read(UC_ARM_REG_PC) == RETURN, name
		return cpu.reg_read(UC_ARM_REG_R0)

	root = 8000000 if fallback else 48000000

	def check_clocks(shift):
		assert cpu.mem_read(PM_CPUSEL, 4) == bytes([shift] * 4)
		assert call("SystemCoreClockGet") == root >> shift
		assert call("SystemPeriphClockGet", 0) == root
		assert call("SystemPeriphClockGet", 1) == 32768

	call("SetRequest", request)
	if fallback:
		call("SetBadReference")
	call("SystemInit")
	check_clocks(divider)
	assert call("SystemPowerModeGet") == 0
	factor = symbols["SystemMicroSecLoopCnt"]
	initial_factor = int.from_bytes(cpu.mem_read(factor, 4), "little")
	assert initial_factor > 0
	assert call("SystemPowerModeSet", 1) == int(divider < 7)
	check_clocks(min(7, divider + 1))
	assert call("SystemPowerModeGet") == int(divider < 7)
	if divider < 7:
		assert int.from_bytes(cpu.mem_read(factor, 4), "little") < initial_factor
	assert call("SystemPowerModeSet", 0) == 1
	check_clocks(divider)
	assert int.from_bytes(cpu.mem_read(factor, 4), "little") == initial_factor


def main():
	with tempfile.TemporaryDirectory() as directory:
		for device, part in [("SAMD11", "__SAMD11D14AM__"), ("SAMD21", "__SAMD21J18A__")]:
			symbols, sections = build(Path(directory), device, part)
			for fallback in (False, True):
				root = 8000000 if fallback else 48000000
				cases = [(0, 0), (0xFFFFFFFF, 0), (root + 1, 0), (1, 7)]
				for divider in range(8):
					rate = root >> divider
					cases.extend([(rate, divider), (rate - 1, divider)])
					if divider < 7:
						mid = (rate + (rate >> 1)) // 2
						cases.extend([(mid, divider + 1), (mid + 1, divider)])
				for request, divider in cases:
					check_case(symbols, sections, request, divider, fallback)
			print(device, "startup, all CPU dividers, mode restoration and OSC8M fallback PASS")


if __name__ == "__main__":
	main()
