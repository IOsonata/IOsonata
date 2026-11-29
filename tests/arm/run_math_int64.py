#!/usr/bin/env python3
"""Check math_int64.h and the conversions using it in the Arm emulator.

The fixture is compiled for the Cortex-M0+, where math_int64.h uses 32-bit
operations, and for the Cortex-M4 and M33, where it uses the C operations.
Each result is compared with the 64-bit formula the code had before, computed
here: Mul32To64, Mul64, Div64By32, Div64, NextMultiple64By32, NextMultiple64,
TimerTickToTime, TimerNanosecondToTick, CalcDelayFactor, and the SysTick timer driver conversion of a trigger period
to cycles and back. On the Cortex-M0+ no 64-bit multiply or divide library
function may be linked.

Run: python3 tests/arm/run_math_int64.py
"""
from pathlib import Path
import random
import struct
import subprocess
import tempfile

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_MCLASS, UC_MODE_THUMB
from unicorn.arm_const import UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_SP

ROOT = Path(__file__).resolve().parents[2]
RETURN = 0x8000
M64 = (1 << 64) - 1
M32 = (1 << 32) - 1
NS = 1000000000

FIXTURE = r'''
#include <stdint.h>
#include "math_int64.h"
#include "coredev/timer.h"
#include "coredev/system_core_clock.h"
#include "timer_systick.h"

extern "C" volatile uint64_t g_A;
extern "C" volatile uint64_t g_B;
extern "C" volatile uint64_t g_R;
extern "C" volatile uint64_t g_R2;
extern "C" volatile uint32_t g_D;
extern "C" volatile uint32_t g_Rem;
extern "C" volatile uint32_t g_In[5];

volatile uint64_t g_A;
volatile uint64_t g_B;
volatile uint64_t g_R;
volatile uint64_t g_R2;
volatile uint32_t g_D;
volatile uint32_t g_Rem;
volatile uint32_t g_In[5];

static TimerDev_t s_Timer;

extern "C" uint32_t SystemCoreClockGet(void)
{
	return g_D;
}

extern "C" void TestMul32(void)
{
	g_R = Mul32To64((uint32_t)g_A, (uint32_t)g_B);
}

extern "C" void TestMul64(void)
{
	g_R = Mul64(g_A, g_B);
}

extern "C" void TestDiv(void)
{
	uint32_t rem;

	g_R = Div64By32(g_A, g_D, &rem);
	g_Rem = rem;
}

extern "C" void TestDiv64(void)
{
	uint64_t rem;

	g_R = Div64(g_A, g_B, &rem);
	g_R2 = rem;
}

extern "C" void TestNext(void)
{
	g_R = NextMultiple64By32(g_A, g_D);
	g_R2 = NextMultiple64(g_A, g_B);
}

extern "C" void TestTickToTime(void)
{
	s_Timer.Freq = g_D;
	g_R = TimerTickToTime(&s_Timer, g_A, (uint32_t)g_B);
}

extern "C" void TestNsToTick(void)
{
	s_Timer.Freq = g_D;
	g_R = TimerNanosecondToTick(&s_Timer, g_A);
}

extern "C" void TestDelayFactor(void)
{
	g_R = CalcDelayFactor(g_In[0], g_In[1], g_In[2], g_In[3], g_In[4]);
}

// Trigger of g_A nsec on SysTick at g_D Hz: the real period in g_R, the
// cycles in g_Rem
extern "C" void TestSysTick(void)
{
	TimerCfg_t cfg = {};

	cfg.IntPrio = 1;
	if (!SysTickTimerInit(&s_Timer, &cfg))
	{
		g_R = ~0ULL;
		return;
	}
	g_R = nsTimerEnableTrigger(&s_Timer, 0, g_A, TIMER_TRIG_TYPE_SINGLE, NULL, NULL);
	g_Rem = *(volatile uint32_t *)0xE000E014UL + 1U;
}
'''

NAMES = ('__aeabi_uldivmod', '__aeabi_lmul', '__udivmoddi4', '__aeabi_ldivmod', '__muldi3')


def build(cpu, directory):
	image = directory / (cpu + '.elf')
	fixture = directory / 'fixture.cpp'
	fixture.write_text(FIXTURE)
	subprocess.run([
		'arm-none-eabi-g++', '-mcpu=' + cpu, '-mthumb', '-Os', '-nostdlib', '-fno-exceptions',
		'-fno-rtti', '-ffunction-sections', '-Iinclude', '-IARM/include',
		'-IARM/CMSIS/Core/Include', '-D__PROGRAM_START', '-DSYSTICK_TIMER_NO_DEFAULT_INIT',
		'ARM/src/timer_systick.cpp',
		str(fixture), '-Wl,--gc-sections,-e,TestMul32,-Ttext=0x1000,-Tdata=0x7000',
		'-Wl,-u,TestMul64,-u,TestDiv,-u,TestDiv64,-u,TestNext,-u,TestTickToTime,-u,TestNsToTick,-u,TestDelayFactor,-u,TestSysTick',
		'-lc', '-lgcc', '-o', str(image)], cwd=ROOT, check=True)
	return image


class Fixture:
	def __init__(self, image):
		with image.open('rb') as stream:
			elf = ELFFile(stream)
			self.segments = [(s['p_paddr'], s.data()) for s in elf.iter_segments()
							 if s['p_type'] == 'PT_LOAD' and s['p_filesz']]
			self.symbols = {s.name: s['st_value'] for s in
							elf.get_section_by_name('.symtab').iter_symbols() if s.name}
		self.arm = None

	def reset(self):
		self.arm = Uc(UC_ARCH_ARM, UC_MODE_MCLASS | UC_MODE_THUMB)
		self.arm.mem_map(0, 0xA000)
		# SysTick and the System Control Block
		self.arm.mem_map(0xE000E000, 0x1000)
		for address, data in self.segments:
			self.arm.mem_write(address, data)

	def put(self, name, value, fmt):
		self.arm.mem_write(self.symbols[name], struct.pack(fmt, value))

	def get(self, name, fmt):
		size = struct.calcsize(fmt)
		return struct.unpack(fmt, self.arm.mem_read(self.symbols[name], size))[0]

	def run(self, entry, a=0, b=0, d=0, inputs=None, fresh=False):
		if fresh or self.arm is None:
			self.reset()
		self.put('g_A', a & M64, '<Q')
		self.put('g_B', b & M64, '<Q')
		self.put('g_D', d & M32, '<I')
		for i, value in enumerate(inputs or ()):
			self.arm.mem_write(self.symbols['g_In'] + 4 * i, struct.pack('<I', value & M32))
		self.arm.reg_write(UC_ARM_REG_SP, 0x9F00)
		self.arm.reg_write(UC_ARM_REG_LR, RETURN | 1)
		self.arm.emu_start(self.symbols[entry] | 1, RETURN, count=200000)
		assert self.arm.reg_read(UC_ARM_REG_PC) == RETURN, entry
		return self.get('g_R', '<Q'), self.get('g_Rem', '<I')


def ref_delay_factor(cpu, low, lowf, high, highf):
	if cpu <= low or high <= low:
		if low == 0:
			return lowf
		return ((lowf * cpu + low // 2) // low) & M32
	if cpu >= high:
		return ((highf * cpu + high // 2) // high) & M32
	span = high - low
	return ((lowf * (high - cpu) + highf * (cpu - low) + span // 2) // span) & M32


def ref_systick(clk, ns):
	ns_max = ((1 << 24) * NS + clk - 1) // clk
	cyc_q32 = (clk << 32) // NS
	ns_hi = NS // clk
	ns_lo = (((NS % clk) << 32) // clk) & M32
	period = 1 << 24
	if ns < ns_max:
		num = (ns * clk + 500000000) & M64
		cycles = (((ns * cyc_q32) & M64) >> 32) & M32
		rem = (num - cycles * NS) & M64
		while rem >= NS:
			cycles += 1
			rem -= NS
		if cycles < 2:
			period = 2
		elif cycles < (1 << 24):
			period = cycles
	return period * ns_hi + ((period * ns_lo + 0x80000000) >> 32), period


def mag(rng, bits):
	return rng.getrandbits(bits) >> rng.randrange(bits)


def check(cpu, directory):
	image = build(cpu, directory)
	fx = Fixture(image)
	rng = random.Random(1)
	if cpu == 'cortex-m0plus':
		linked = [n for n in NAMES if n in fx.symbols]
		assert not linked, (cpu, 'linked', linked)

	edges = [0, 1, M32, 1 << 32, (1 << 33) - 1, (1 << 63) - 1, 1 << 63, M64 - M32, M64]
	divs = [1, 3, 1000, 32768, 1000000, NS, 0x7FFFFFFF, 0x80000000, 0x80000001, M32 - 1, M32]
	for _ in range(3000):
		a = mag(rng, 64)
		b = mag(rng, 64)
		assert fx.run('TestMul32', a, b)[0] == (a & M32) * (b & M32), (cpu, 'Mul32To64', a, b)
		assert fx.run('TestMul64', a, b)[0] == (a * b) & M64, (cpu, 'Mul64', a, b)
	for d in divs:
		for n in edges + [d << 32, (d << 32) - 1, (d - 1) << 32]:
			n &= M64
			assert fx.run('TestDiv', n, 0, d) == (n // d, n % d), (cpu, 'Div64By32', n, d)
	for _ in range(3000):
		n = mag(rng, 64)
		d = mag(rng, 32) or 1
		assert fx.run('TestDiv', n, 0, d) == (n // d, n % d), (cpu, 'Div64By32', n, d)

	for d in [1, M32, 1 << 32, (1 << 32) + 1, (1 << 63) + 1, M64] + [mag(rng, 64) or 1 for _ in range(2000)]:
		for n in [0, d - 1, d, M64] + [mag(rng, 64) for _ in range(3)]:
			n &= M64
			fx.run('TestDiv64', n, d)
			got = (fx.get('g_R', '<Q'), fx.get('g_R2', '<Q'))
			assert got == (n // d, n % d), (cpu, 'Div64', n, d, got)
	# Quotients of 1 to 32 bits around each alignment of the divisor
	for d in (1 << 32, (1 << 33) - 1, 0xFF00000000, 0x10000FFFF0000, 0x7FFFFFFF80000000, M64):
		for k in range(32):
			for q in ((1 << k) - 1, 1 << k, (1 << k) + 1):
				for n in (q * d - 1, q * d, q * d + d - 1):
					if 0 <= n <= M64:
						fx.run('TestDiv64', n, d)
						got = (fx.get('g_R', '<Q'), fx.get('g_R2', '<Q'))
						assert got == (n // d, n % d), (cpu, 'Div64', n, d, got)
	# Next multiple, modulo 2^64 near the top
	for _ in range(1500):
		n = mag(rng, 64)
		d32 = mag(rng, 32) or 1
		d = mag(rng, 64) or 1
		for x in (n, M64 - (n % (d32 + 1))):
			fx.run('TestNext', x, d, d32)
			got = (fx.get('g_R', '<Q'), fx.get('g_R2', '<Q'))
			assert got == (((x // d32 + 1) * d32) & M64, ((x // d + 1) * d) & M64), (cpu, 'NextMultiple', x, d32, d, got)

	for f in (1, 32768, 1000000, 48000000, 480000000, M32):
		for unit in (1000, 1000000, NS):
			for count in edges + [mag(rng, 64) for _ in range(150)]:
				ref = ((count // f) * unit + (count % f) * unit // f) & M64
				assert fx.run('TestTickToTime', count, unit, f)[0] == ref, (cpu, 'TickToTime', f, count)
		for ns in edges + [mag(rng, 64) for _ in range(150)]:
			ref = ((ns // NS) * f + ((ns % NS) * f + 500000000) // NS) & M64
			assert fx.run('TestNsToTick', ns, 0, f)[0] == ref, (cpu, 'NsToTick', f, ns)

	for _ in range(3000):
		inputs = [mag(rng, 32) for _ in range(5)]
		assert fx.run('TestDelayFactor', inputs=inputs)[0] == ref_delay_factor(*inputs), \
			(cpu, 'CalcDelayFactor', inputs)

	for clk in (1000000, 8000000, 16000000, 32000000, 48000000, 64000000, 133000000, 480000000):
		for ns in [1, 2, 62, 1000, 999999, 1000000, NS, 2 * NS, 1 << 32, 1 << 40] + \
				[mag(rng, 40) or 1 for _ in range(60)]:
			got = fx.run('TestSysTick', ns, 0, clk, fresh=True)
			assert got == ref_systick(clk, ns), (cpu, 'SysTick', clk, ns, got, ref_systick(clk, ns))
	print(cpu, 'PASS')


if __name__ == '__main__':
	with tempfile.TemporaryDirectory() as folder:
		for core in ('cortex-m0plus', 'cortex-m4', 'cortex-m33'):
			check(core, Path(folder))
