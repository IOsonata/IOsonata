#!/usr/bin/env python3
"""Check the nsDelay and usDelay loop counts of ARM/include/idelay.h in the Arm emulator.

A fixture calling nsDelay and usDelay is built for the Cortex-M0, M0+, M3, M4
and M33 at -O0, -Og, -Os and -O2. Each countdown run is cut short to one
loop after its count is taken, so long delays run in little time. For each
factor and count:
- usDelay and nsDelay run cnt * factor / 2^16 loops, rounded down, the
  factor from a loop rate by UsDelayFactor or NsDelayFactor. nsDelay is
  checked while cnt * factor is below 2^32, its range;
- the asm instructions run besides the countdown are the same at the four
  optimization levels, and the same for every count below 65536.

Run: python3 tests/arm/run_delay_count.py
"""
from pathlib import Path
import random
import struct
import subprocess
import tempfile

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_MCLASS, UC_MODE_THUMB, UC_HOOK_CODE
from unicorn import arm_const
from unicorn.arm_const import UC_ARM_REG_LR, UC_ARM_REG_R0, UC_ARM_REG_SP

ROOT = Path(__file__).resolve().parents[2]
RETURN = 0x8000
LEVELS = ('-O0', '-Og', '-Os', '-O2')
CORES = ('cortex-m0', 'cortex-m0plus', 'cortex-m3', 'cortex-m4', 'cortex-m33')
CALLERS = {'ns': 'TestNsDelay', 'us': 'TestUsDelay'}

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

void TestUsDelay(uint32_t Count)
{
	usDelay(Count);
}
'''

REGS = {'r%d' % i: getattr(arm_const, 'UC_ARM_REG_R%d' % i) for i in range(8)}



def build(cpu, opt, directory):
	image = directory / ('%s%s.elf' % (cpu, opt))
	fixture = directory / 'fixture.c'
	fixture.write_text(FIXTURE)
	subprocess.run(['arm-none-eabi-gcc', '-mcpu=' + cpu, '-mthumb', opt, '-nostdlib',
		'-Iinclude', '-IARM/include', str(fixture),
		'-Wl,-e,TestNsDelay,-u,TestUsDelay,-Ttext=0x1000,-Tdata=0x7000', '-o', str(image)],
		cwd=ROOT, check=True)
	return image


def disassembly(image, name):
	text = subprocess.run(['arm-none-eabi-objdump', '-d', '--no-show-raw-insn', str(image)],
		capture_output=True, text=True, check=True).stdout
	body = text.split('<%s>:\n' % name, 1)[1].split('\n\n', 1)[0]
	lines = []
	for line in body.splitlines():
		parts = [x.strip() for x in line.split('\t')]
		if len(parts) >= 2 and parts[0].endswith(':'):
			lines.append((int(parts[0][:-1], 16), parts[1], parts[2] if len(parts) > 2 else ''))
	return lines


def target(args):
	return int(args.split()[0], 16)


# The first asm instruction, the countdown and its register, and the end of
# the asm: the BCC target after the countdown, or the address after the BGT
def layout(image, name, first):
	lines = disassembly(image, name)
	start = next(a for a, o, x in lines if o == first[0] and x.startswith(first[1]))
	for i, (addr, op, args) in enumerate(lines[:-1]):
		nxt = lines[i + 1]
		if addr > start and op == 'subs' and args.endswith('#1') and nxt[1].startswith('bgt'):
			loop = target(nxt[2])
			end = nxt[0] + 2
			after = lines[i + 2:i + 4]
			if len(after) == 2 and after[0][1] == 'subs' and after[1][1].startswith('bcc'):
				end = target(after[1][2])
			assert loop % 32 == 0, (name, hex(loop))
			return start, end, loop, nxt[0], args.split(',')[0]
	raise AssertionError('no countdown in ' + name)


class Image:
	def __init__(self, cpu, opt, directory):
		self.path = build(cpu, opt, directory)
		with self.path.open('rb') as stream:
			elf = ELFFile(stream)
			self.segments = [(s['p_paddr'], s.data()) for s in elf.iter_segments()
				if s['p_type'] == 'PT_LOAD' and s['p_filesz']]
			self.symbols = {s.name: s['st_value'] for s in
				elf.get_section_by_name('.symtab').iter_symbols() if s.name}
		self.layout = {
			'ns': layout(self.path, 'TestNsDelay', ('muls', '')),
			'us': layout(self.path, 'TestUsDelay', ('uxth', '')),
		}

	# Loops run and asm instructions run besides the countdown
	def run(self, kind, count, factor):
		start, end, loop, bgt, reg = self.layout[kind]
		arm = Uc(UC_ARCH_ARM, UC_MODE_MCLASS | UC_MODE_THUMB)
		arm.mem_map(0, 0xA000)
		for address, data in self.segments:
			arm.mem_write(address, data)
		name = 'SystemnsDelayFactor' if kind == 'ns' else 'SystemMicroSecLoopCnt'
		arm.mem_write(self.symbols[name], struct.pack('<I', factor))
		arm.reg_write(UC_ARM_REG_SP, 0x9F00)
		arm.reg_write(UC_ARM_REG_LR, RETURN | 1)
		arm.reg_write(UC_ARM_REG_R0, count)
		state = {'prev': None, 'loops': 0, 'asm': 0}

		def hook(uc, address, size, data):
			if address == loop and state['prev'] != bgt:
				state['loops'] += uc.reg_read(REGS[reg])
				uc.reg_write(REGS[reg], 1)
			if start <= address < end and not loop <= address <= bgt:
				state['asm'] += 1
			state['prev'] = address

		arm.hook_add(UC_HOOK_CODE, hook)
		arm.emu_start(self.symbols[CALLERS[kind]] | 1, RETURN, count=3000000)
		return state['loops'], state['asm']


def expected(count, factor):
	return count * factor >> 16


def cases(rng):
	us_rates = [1000000, 1844990, 3691125, 4922682, 9604243, 16777215, 70000000]
	ns_rates = [1000000, 2666666, 10752688, 15994721, 41640016, 64000000, 213333333]
	counts = [0, 1, 2, 7, 100, 1000, 65535, 65536, 65537, 100000, 1000000,
		4294967295] + [rng.getrandbits(32) for _ in range(3)] + [rng.randrange(65536) for _ in range(3)]
	for rate in us_rates:
		factor = rate * 281474977 >> 32
		for count in counts:
			yield 'us', count, factor
	for rate in ns_rates:
		factor = rate * 281475 >> 32
		top = (1 << 32) // factor - 1
		for count in [c for c in counts if c <= top] + [top, 1000, 100000]:
			yield 'ns', count, factor


def main():
	rng = random.Random(2026)
	with tempfile.TemporaryDirectory() as folder:
		for cpu in CORES:
			images = [Image(cpu, opt, Path(folder)) for opt in LEVELS]
			short = {}
			for kind, count, factor in cases(rng):
				want = expected(count, factor)
				runs = []
				for image, opt in zip(images, LEVELS):
					loops, asm = image.run(kind, count, factor)
					assert loops == want, (cpu, opt, kind, count, factor, loops, want)
					runs.append(asm)
				assert len(set(runs)) == 1, (cpu, kind, count, factor, runs)
				if (kind == 'ns' or count < 65536) and want != 0:
					short.setdefault(kind, set()).add(runs[0])
			for kind, values in short.items():
				assert len(values) == 1, (cpu, kind, sorted(values))
			print('%s: PASS, the same asm instructions at %s, besides the loop: ns %d, us %d' % (
				cpu, ' '.join(LEVELS), short['ns'].pop(), short['us'].pop()))


if __name__ == '__main__':
	main()
