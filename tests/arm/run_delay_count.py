#!/usr/bin/env python3
"""Check the nsDelay and usDelay counts of ARM/include/idelay.h in the Arm emulator.

A fixture calling nsDelay and usDelay is built for the Cortex-M0, M0+, M3, M4
and M33 at -O0, -Og, -Os and -O2, with GCC, and with Clang when clang and
ld.lld are installed. The delays call ArmDelayNs and ArmDelayUs. Each
countdown chunk is run once with its counter set to 1 after its count is
taken, so long delays run in little time. For each rate and count:
- the loops are cnt * rate / 10^9 or 10^6 rounded up, the long delays and
  the chunks of INT32_MAX loops included;
- the instructions run in the routine, less the countdown, are the same in
  every build;
- in the 32-bit calculation, they are the same for every count.
Each countdown is checked to be in one 32-byte flash fetch block. The instructions of the calling function, its frame included, are printed
for each build.

Run: python3 tests/arm/run_delay_count.py
"""
from pathlib import Path
import random
import shutil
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
ROUTINES = {'ns': 'ArmDelayNs', 'us': 'ArmDelayUs'}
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

COMPILERS = {'gcc': ['arm-none-eabi-gcc']}
if shutil.which('clang') and shutil.which('ld.lld'):
	COMPILERS['clang'] = ['clang', '--target=arm-none-eabi', '-fuse-ld=lld']


def thumb1(cpu):
	return cpu in ('cortex-m0', 'cortex-m0plus')


def build(compiler, cpu, opt, directory):
	image = directory / ('%s-%s%s.elf' % (compiler, cpu, opt))
	fixture = directory / 'fixture.c'
	fixture.write_text(FIXTURE)
	subprocess.run([*COMPILERS[compiler], '-mcpu=' + cpu, '-mthumb', opt, '-nostdlib',
		'-Iinclude', '-IARM/include', '-IARM/CMSIS/Core/Include', str(fixture),
		'-Wl,-e,TestNsDelay,-u,TestUsDelay,-Ttext=0x1000,-Tdata=0x7000', '-o', str(image)],
		cwd=ROOT, check=True)
	return image


def disassembly(image):
	text = subprocess.run(['arm-none-eabi-objdump', '-d', '--no-show-raw-insn', str(image)],
		capture_output=True, text=True, check=True).stdout
	lines = []
	for line in text.splitlines():
		parts = [x.strip() for x in line.split('\t')]
		if len(parts) >= 2 and parts[0].endswith(':'):
			try:
				addr = int(parts[0][:-1], 16)
			except ValueError:
				continue
			lines.append((addr, parts[1], parts[2] if len(parts) > 2 else ''))
	return lines


# The countdown starts the routine section, before the routine entry: its
# first and last address, and the end of the routine
def routine_layout(lines, entry, size):
	for i, (addr, op, args) in enumerate(lines[:-1]):
		nxt = lines[i + 1]
		if entry - 64 <= addr < entry and op == 'subs' and args == 'r2, #1' and \
			nxt[1].startswith('bgt'):
			loop = int(nxt[2].split()[0], 16)
			# In one 32-byte flash fetch block
			assert loop % 32 == 0 and nxt[0] + 2 <= loop + 32, (hex(loop), hex(nxt[0]))
			return loop, nxt[0], entry + size
	raise AssertionError('no countdown before %x' % entry)


class Image:
	def __init__(self, compiler, cpu, opt, directory):
		self.cpu = cpu
		self.path = build(compiler, cpu, opt, directory)
		with self.path.open('rb') as stream:
			elf = ELFFile(stream)
			self.segments = [(s['p_paddr'], s.data()) for s in elf.iter_segments()
				if s['p_type'] == 'PT_LOAD' and s['p_filesz']]
			symbols = [s for s in elf.get_section_by_name('.symtab').iter_symbols() if s.name]
			self.symbols = {s.name: s['st_value'] for s in symbols}
			sizes = {s.name: s['st_size'] for s in symbols}
		lines = disassembly(self.path)
		self.layout = {}
		for kind, name in ROUTINES.items():
			entry = self.symbols[name] & ~1
			self.layout[kind] = routine_layout(lines, entry, sizes[name])

	# Loops run, routine instructions besides the countdown, caller instructions
	def run(self, kind, count, rate):
		loop, bgt, end = self.layout[kind]
		arm = Uc(UC_ARCH_ARM, UC_MODE_MCLASS | UC_MODE_THUMB)
		# ld.lld places the headers and .bss above 64 KiB
		arm.mem_map(0, 0x40000)
		for address, data in self.segments:
			arm.mem_write(address, data)
		name = 'SystemnsDelayFactor' if kind == 'ns' else 'SystemMicroSecLoopCnt'
		arm.mem_write(self.symbols[name], struct.pack('<I', rate))
		arm.reg_write(UC_ARM_REG_SP, 0x3FF00)
		arm.reg_write(UC_ARM_REG_LR, RETURN | 1)
		arm.reg_write(UC_ARM_REG_R0, count)
		state = {'prev': None, 'loops': 0, 'routine': 0, 'caller': 0}

		def hook(uc, address, size, data):
			if address == loop and state['prev'] != bgt:
				state['loops'] += uc.reg_read(REGS['r2'])
				uc.reg_write(REGS['r2'], 1)
			if loop <= address < end:
				if not loop <= address <= bgt:
					state['routine'] += 1
			else:
				state['caller'] += 1
			state['prev'] = address

		arm.hook_add(UC_HOOK_CODE, hook)
		entry = self.symbols[CALLERS[kind]]
		arm.emu_start(entry | 1, RETURN, count=3000000)
		return state['loops'], state['routine'], state['caller']


def cases(cpu, rng):
	ns_rates = [1000000, 2666666, 10752688, 15994721, 41640016, 64000000]
	us_rates = [1000000, 1844990, 3691125, 9604243, 16777215]
	if not thumb1(cpu):
		ns_rates += [213333333, 4294967295]
		us_rates += [16777216, 70000000, 4294967295]
	else:
		us_rates += [16777216, 30000000]
	for rate in ns_rates:
		top = 2198 * 1000000000 // rate
		counts = [0, 1, 2, 300, 1000, top] + [rng.randrange(0, top + 1) for _ in range(4)]
		if not thumb1(cpu):
			edge = ((511 << 32) - 1) // rate
			counts += [edge, edge + 1, top + 1, 100000000, 4294967295, rng.getrandbits(32)]
		for count in counts:
			yield 'ns', min(count, 4294967295), rate
	for rate in us_rates:
		counts = [0, 1, 7, 100, 1000, 16383, 16384, 100000, 4294967295,
			rng.randrange(0, 16384), rng.getrandbits(32)]
		if not thumb1(cpu):
			edge = ((63 << 32) - 1) // rate
			counts += [edge, edge + 1]
		for count in counts:
			yield 'us', min(count, 4294967295), rate


# Delays whose count is the 32-bit calculation, the same time for every count
def fixed_time(cpu, kind, count, rate):
	if kind == 'ns':
		return thumb1(cpu) or count * rate < 511 << 32
	if thumb1(cpu):
		return count < 16384 and rate < 1 << 24
	return count * rate < 63 << 32


def main():
	rng = random.Random(2195)
	with tempfile.TemporaryDirectory() as folder:
		for cpu in CORES:
			builds = [(c, opt) for c in COMPILERS for opt in LEVELS]
			images = [Image(c, cpu, opt, Path(folder)) for c, opt in builds]
			fixed = {}
			callers = {}
			for kind, count, rate in cases(cpu, rng):
				want = -(-count * rate // (10 ** 9 if kind == 'ns' else 10 ** 6))
				routines = []
				for image, which in zip(images, builds):
					loops, routine, caller = image.run(kind, count, rate)
					assert loops == want, (cpu, which, kind, count, rate, loops, want)
					routines.append(routine)
					callers.setdefault((which, kind), set()).add(caller)
				assert len(set(routines)) == 1, (cpu, kind, count, rate, routines)
				if fixed_time(cpu, kind, count, rate) and want != 0:
					fixed.setdefault(kind, set()).add(routines[0])
			for kind, values in fixed.items():
				assert len(values) == 1, (cpu, kind, sorted(values))
			print('%s: PASS, routine instructions the same in %d builds, 32-bit count: %s' % (
				cpu, len(builds), ', '.join('%s %d' % (k, v.pop()) for k, v in sorted(fixed.items()))))
			for kind in ('ns', 'us'):
				print('  %s, calling function with its frame: %s' % (kind, ', '.join('%s %s %s' % (
					c, o, '-'.join(str(x) for x in sorted({min(callers[((c, o), kind)]),
					max(callers[((c, o), kind)])}))) for c, o in builds)))


if __name__ == '__main__':
	main()
