#!/usr/bin/env python3
"""Check the 32-bit nsDelay loop count of the Cortex-M0 and M0+.

ARM/include/idelay.h counts the nsDelay loops with 32-bit operations on the
Cortex-M0 and M0+. A fixture calling nsDelay runs in the Arm emulator for
the M0 and M0+, at -Os, -O0, -Og and -O2. For each rate and count up to 2198
loops, the loops run must be the 64-bit count, cnt * rate / 10^9 rounded
up, and the instructions outside the loop the same for every count. The
image must call no run-time division or multiply routine.

Run: python3 tests/arm/run_nsdelay_m0.py
"""
from pathlib import Path
import random
import struct
import subprocess
import tempfile

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_MCLASS, UC_MODE_THUMB, UC_HOOK_CODE
from unicorn.arm_const import UC_ARM_REG_LR, UC_ARM_REG_R0, UC_ARM_REG_SP

ROOT = Path(__file__).resolve().parents[2]
RETURN = 0x8000
MAX_LOOPS = 2198

FIXTURE = r'''
#include <stdint.h>
#include "idelay.h"

uint32_t SystemCoreClock;
uint32_t SystemMicroSecLoopCnt;
uint32_t SystemnsDelayFactor;

void TestNsDelay(uint32_t Count)
{
	nsDelay(Count);
}
'''

# Loop rates of the ports, in loops per second, and random ones
RATES = [1000000, 2666666, 5333333, 10752688, 15994721, 15994881, 29411764,
	41640016, 44300000]


def build(cpu, opt, directory):
	image = directory / ('%s%s.elf' % (cpu, opt))
	fixture = directory / 'fixture.c'
	fixture.write_text(FIXTURE)
	subprocess.run(['arm-none-eabi-gcc', '-mcpu=' + cpu, '-mthumb', opt, '-nostdlib',
		'-Iinclude', '-IARM/include', '-IARM/CMSIS/Core/Include', str(fixture),
		'-Wl,-e,TestNsDelay,-Ttext=0x1000,-Tdata=0x7000', '-o', str(image)],
		cwd=ROOT, check=True)
	return image


# Address of the SUBS of the countdown: a SUBS #1 with a BGT back to it
def loop_address(image):
	text = subprocess.run(['arm-none-eabi-objdump', '-d', '--no-show-raw-insn', str(image)],
		capture_output=True, text=True, check=True).stdout
	lines = [l.split('\t') for l in text.splitlines() if l.startswith(' ') and '\t' in l]
	for i in range(len(lines) - 1):
		ins = [x.strip() for x in lines[i]]
		nxt = [x.strip() for x in lines[i + 1]]
		if len(ins) > 2 and len(nxt) > 2 and ins[1] == 'subs' and ins[2].endswith('#1') and \
			nxt[1].startswith('bgt') and nxt[2].split()[0] == ins[0].rstrip(':'):
			return int(ins[0].rstrip(':'), 16)
	raise AssertionError('no countdown in ' + image.name)


def cases(rng):
	rates = RATES + [rng.randrange(1000000, 60000000) for _ in range(5)]
	for rate in rates:
		top = MAX_LOOPS * 1000000000 // rate
		counts = [0, 1, 2, 299, 300, 1000, top - 1, top]
		counts += [rng.randrange(0, top + 1) for _ in range(8)]
		for count in counts:
			yield rate, count


def check(cpu, opt, directory, rng):
	image = build(cpu, opt, directory)
	with image.open('rb') as stream:
		elf = ELFFile(stream)
		segments = [(s['p_paddr'], s.data()) for s in elf.iter_segments()
			if s['p_type'] == 'PT_LOAD' and s['p_filesz']]
		symbols = {s.name: s['st_value'] for s in elf.get_section_by_name('.symtab').iter_symbols()
			if s.name}
	calls = [n for n in symbols if n.startswith('__aeabi_') or n.startswith('__udiv')]
	assert not calls, (cpu, opt, calls)
	countdown = loop_address(image)
	outside = set()

	for rate, count in cases(rng):
		arm = Uc(UC_ARCH_ARM, UC_MODE_MCLASS | UC_MODE_THUMB)
		arm.mem_map(0, 0xA000)
		for address, data in segments:
			arm.mem_write(address, data)
		arm.mem_write(symbols['SystemnsDelayFactor'], struct.pack('<I', rate))
		arm.reg_write(UC_ARM_REG_SP, 0x9F00)
		arm.reg_write(UC_ARM_REG_LR, RETURN | 1)
		arm.reg_write(UC_ARM_REG_R0, count)
		run = [0, 0]

		def hook(uc, address, size, data):
			run[0] += 1
			if address == countdown:
				run[1] += 1

		arm.hook_add(UC_HOOK_CODE, hook)
		arm.emu_start(symbols['TestNsDelay'] | 1, RETURN, count=100000)
		want = -(-count * rate // 1000000000)
		assert run[1] == want, (cpu, opt, rate, count, run[1], want)
		if want != 0:
			outside.add(run[0] - 2 * want)
	assert len(outside) == 1, (cpu, opt, 'instructions outside the loop', sorted(outside))
	print('%s %s: PASS, %d instructions outside the loop' % (cpu, opt, outside.pop()))


if __name__ == '__main__':
	generator = random.Random(2198)
	with tempfile.TemporaryDirectory() as folder:
		for core in ('cortex-m0', 'cortex-m0plus'):
			for level in ('-Os', '-O0', '-Og', '-O2'):
				check(core, level, Path(folder), generator)
