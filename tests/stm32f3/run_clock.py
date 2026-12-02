#!/usr/bin/env python3
"""Build the STM32F3 system file with clock_fw.c and run it in Unicorn.

Run: python3 tests/stm32f3/run_clock.py

The production system file, ARM/ST/STM32F3xx/src/system_stm32f3xx.c, is built
at -O0 and -Os for the F302x8. The emulator calls its functions directly
against a model of the RCC, FLASH ACR, PWR CR and SCB SCR. The model applies:

- HSI always ready. HSE ready when the test says the oscillator starts, the
  PLL ready when its source is. SWS follows SW when the source is ready.
- PLLMUL, PLLSRC and PREDIV written only while the PLL is off, HSEON and
  HSEBYP held while the oscillator is in use or the bypass changes with it on
- LSI and LSE ready after a number of reads of CSR or BDCR, BDCR written only
  with DBP set
- flash wait states: HCLK above 24 MHz with none, above 48 MHz with one fails,
  whatever register write leads to it. HCLK above 72 MHz, the HSI PLL above
  64 MHz, a PLL input outside 1 to 24 MHz or output outside 16 to 72 MHz, and
  PCLK1 above 36 MHz fail the same way
- Stop mode at WFI: SLEEPDEEP, LPDS and no PDDS clear HSEON and PLLON and
  select the HSI

Checks: the clock SystemInit selects for CoreFreq 0, a limit, a value below
and above the range, the APB1 divider, with the HSI, an 8, 12 and 25 MHz crystal and a bypass
clock, compared with a search of the same rules in this script; a crystal that
does not start; the peripheral clock; the power mode and the AHB divider with
the wait states; the HF and LF enable and disable counts and the registers they
write; the LF start time; an oscillator the RTC counts on or that ran before
the first enable is not stopped; SystemSleep registers, the wait states, the
SCR restore and the clock restore, also when the crystal does not restart; the
delay factors follow the frequency, no measured value yet. Requires arm-none-eabi-gcc, unicorn and
pyelftools. Hardware not tested by this script.

MIT License

Copyright (c) 2026, I-SYST inc., all rights reserved

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
"""
import os
from pathlib import Path
import struct
import subprocess
import tempfile

from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_CODE
from unicorn import arm_const
from unicorn.arm_const import UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3
from elftools.elf.elffile import ELFFile
from elftools.elf.sections import SymbolTableSection

ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
RET = 0x0800F000
SCS = 0xE000E000
HSI = 8000000
MAX_HZ = 72000000
HSI_PLL_MAX = 64000000
WS0_MAX = 24000000
WS1_MAX = 48000000
APB1_MAX = 36000000
PLL_IN = (1000000, 24000000)
PLL_OUT = (16000000, 72000000)

# Register bits of the reference manual
HSION, HSIRDY, HSEON, HSERDY, HSEBYP, CSSON, PLLON, PLLRDY = 1 << 0, 1 << 1, 1 << 16, 1 << 17, 1 << 18, 1 << 19, 1 << 24, 1 << 25
SW, SWS, HPRE, PPRE1, PPRE2, PLLSRC, PLLXTPRE, PLLMUL = 3, 3 << 2, 15 << 4, 7 << 8, 7 << 11, 1 << 16, 1 << 17, 15 << 18
LSION, LSIRDY = 1, 2
LSEON, LSERDY, LSEBYP, RTCSEL, RTCEN = 1, 2, 4, 3 << 8, 1 << 15
PWREN = 1 << 28
LATENCY, PRFTBE, PRFTBS = 7, 1 << 4, 1 << 5
LPDS, PDDS, CWUF, DBP = 1, 2, 4, 1 << 8
SLEEPONEXIT, SLEEPDEEP = 2, 4
OSC_RC, OSC_XTAL, OSC_TCXO = 0, 1, 2
PERF, LOWP = 0, 1
AHB_SHIFT = [0, 0, 0, 0, 0, 0, 0, 0, 1, 2, 3, 4, 6, 7, 8, 9]

OFF = {'CR': 0x40021000, 'CFGR': 0x40021004, 'CFGR2': 0x4002102C, 'BDCR': 0x40021020, 'CSR': 0x40021024,
       'APB1ENR': 0x4002101C, 'ACR': 0x40022000, 'PWRCR': 0x40007000, 'SCR': SCS + 0xD10}
NAMES = ['CR', 'CFGR', 'CFGR2', 'BDCR', 'CSR', 'APB1ENR', 'ACR', 'PWRCR', 'SCR']


class Fail(Exception):
	pass


def run(cmd):
	p = subprocess.run(cmd, capture_output=True, text=True)
	if p.returncode:
		raise RuntimeError(' '.join(map(str, cmd)) + '\n' + p.stdout + p.stderr)


def check(what, got, exp):
	if got != exp:
		raise Fail(f'{what}: {got}, expected {exp}')


class Model:
	def __init__(self):
		self.hse_hz = 8000000
		self.hse_ok = True
		self.lse_ok = True
		self.lsi_reads = 3
		self.lse_reads = 5
		self.reset()

	def reset(self):
		self.mem = {a: 0 for a in OFF.values()}
		self.mem[OFF['CR']] = HSION | HSIRDY
		self.log = []
		self.lsi_cnt = 0
		self.lse_cnt = 0

	def need_ws(self, hz):
		return 2 if hz > WS1_MAX else (1 if hz > WS0_MAX else 0)

	def hclk(self, cfgr=None, cfgr2=None):
		cfgr = self.mem[OFF['CFGR']] if cfgr is None else cfgr
		cfgr2 = self.mem[OFF['CFGR2']] if cfgr2 is None else cfgr2
		sws = (cfgr & SWS) >> 2
		if sws == 0:
			f = HSI
		elif sws == 1:
			f = self.hse_hz
		else:
			mul = ((cfgr & PLLMUL) >> 18) + 2
			f = (self.hse_hz // ((cfgr2 & 15) + 1) if cfgr & PLLSRC else HSI // 2) * mul
		return f >> AHB_SHIFT[(cfgr & HPRE) >> 4]

	def ok_wait(self):
		acr = self.mem[OFF['ACR']]
		hz = self.hclk()
		if (acr & LATENCY) < self.need_ws(hz):
			raise Fail(f'HCLK {hz} Hz with {acr & LATENCY} flash wait states')
		if hz > MAX_HZ:
			raise Fail(f'HCLK {hz} Hz above the limit')
		cfgr = self.mem[OFF['CFGR']]
		p1 = (cfgr & PPRE1) >> 8
		pclk1 = hz >> (((p1 & 3) + 1) if p1 & 4 else 0)
		if pclk1 > APB1_MAX:
			raise Fail(f'PCLK1 {pclk1} Hz above the limit')
		p2 = (cfgr & PPRE2) >> 11
		pclk2 = hz >> (((p2 & 3) + 1) if p2 & 4 else 0)
		if pclk2 > MAX_HZ:
			raise Fail(f'PCLK2 {pclk2} Hz above the limit')

	def check_pll(self, cfgr, cfgr2):
		if cfgr & PLLSRC:
			pin = self.hse_hz // ((cfgr2 & 15) + 1)
		else:
			pin = HSI // 2
		mul = ((cfgr & PLLMUL) >> 18) + 2
		out = pin * mul
		if not PLL_IN[0] <= pin <= PLL_IN[1]:
			raise Fail(f'PLL input {pin} Hz out of range')
		if not PLL_OUT[0] <= out <= PLL_OUT[1]:
			raise Fail(f'PLL output {out} Hz out of range')
		if not cfgr & PLLSRC and out > HSI_PLL_MAX:
			raise Fail(f'HSI PLL output {out} Hz above {HSI_PLL_MAX}')

	def settle(self):
		cr = self.mem[OFF['CR']]
		cfgr = self.mem[OFF['CFGR']]
		cr |= HSIRDY if cr & HSION else 0
		cr = (cr & ~HSERDY) | (HSERDY if cr & HSEON and self.hse_ok else 0)
		cr = (cr & ~HSEON) if (cr & HSEON) == 0 else cr
		src_ok = (cr & HSERDY) if cfgr & PLLSRC else 1
		if cr & PLLON and not cr & PLLRDY and src_ok:
			self.check_pll(cfgr, self.mem[OFF['CFGR2']])
		cr = (cr & ~PLLRDY) | (PLLRDY if cr & PLLON and src_ok else 0)
		self.mem[OFF['CR']] = cr
		sw = cfgr & SW
		ready = {0: cr & HSIRDY, 1: cr & HSERDY, 2: cr & PLLRDY}.get(sw, 0)
		if ready:
			cfgr = (cfgr & ~SWS) | (sw << 2)
			self.mem[OFF['CFGR']] = cfgr
		self.ok_wait()

	def read(self, uc, offset, size, base):
		a = base + offset
		if a == OFF['CSR'] and self.mem[a] & LSION:
			self.lsi_cnt += 1
			if self.lsi_cnt >= self.lsi_reads:
				self.mem[a] |= LSIRDY
		if a == OFF['BDCR'] and self.mem[a] & LSEON:
			self.lse_cnt += 1
			if self.lse_cnt >= self.lse_reads and self.lse_ok:
				self.mem[a] |= LSERDY
		return self.mem.get(a & ~3, 0) >> (8 * (a & 3)) & ((1 << (8 * size)) - 1)

	def write(self, uc, offset, size, value, base):
		a = base + offset
		if size != 4:
			old = self.mem.get(a & ~3, 0)
			sh = 8 * (a & 3)
			mask = ((1 << (8 * size)) - 1) << sh
			value = (old & ~mask) | ((value << sh) & mask)
			a &= ~3
		self.log.append((a, value))
		old = self.mem.get(a, 0)
		cr = self.mem[OFF['CR']]
		if a == OFF['CR']:
			value &= ~(HSIRDY | HSERDY | PLLRDY)
			value |= old & (HSIRDY | HSERDY | PLLRDY)
			if old & HSEON and not value & HSEON and (self.mem[OFF['CFGR']] & SWS) == 1 << 2:
				value |= HSEON
			if old & HSEON and not value & HSEON and old & PLLON and value & PLLON and self.mem[OFF['CFGR']] & PLLSRC:
				value |= HSEON
			if old & HSEON and (value & HSEBYP) != (old & HSEBYP):
				value = (value & ~HSEBYP) | (old & HSEBYP)
			if not value & PLLON and old & PLLON and (self.mem[OFF['CFGR']] & SWS) == 2 << 2:
				value |= PLLON
		elif a == OFF['CFGR']:
			if cr & PLLON:
				keep = PLLSRC | PLLXTPRE | PLLMUL
				value = (value & ~keep) | (old & keep)
			value = (value & ~SWS) | (old & SWS)
		elif a == OFF['CFGR2']:
			if cr & PLLON:
				value = old
		elif a == OFF['BDCR']:
			if not self.mem[OFF['PWRCR']] & DBP:
				return
			if (old ^ value) & LSEBYP and old & LSEON:
				value = (value & ~LSEBYP) | (old & LSEBYP)
			value = (value & ~LSERDY) | (old & LSERDY)
			if not value & LSEON:
				value &= ~LSERDY
				self.lse_cnt = 0
		elif a == OFF['CSR']:
			value = (value & ~LSIRDY) | (old & LSIRDY)
			if not value & LSION:
				value &= ~LSIRDY
				self.lsi_cnt = 0
		elif a == OFF['ACR']:
			value = (value & ~PRFTBS) | (PRFTBS if value & PRFTBE else 0)
		elif a == OFF['PWRCR']:
			if not self.mem[OFF['APB1ENR']] & PWREN:
				raise Fail('PWR CR written without the PWR clock')
			value &= ~CWUF
		self.mem[a] = value & 0xFFFFFFFF
		if a in (OFF['CR'], OFF['CFGR'], OFF['CFGR2']):
			self.settle()
		elif a == OFF['ACR']:
			self.ok_wait()


class Emu:
	def __init__(self, path):
		self.uc = uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
		uc.ctl_set_cpu_model(arm_const.UC_CPU_ARM_CORTEX_M4)
		uc.mem_map(0x08000000, 0x10000)
		uc.mem_map(0x20000000, 0x4000)
		self.sym = {}
		with path.open('rb') as f:
			elf = ELFFile(f)
			for seg in elf.iter_segments():
				if seg['p_type'] == 'PT_LOAD':
					uc.mem_write(seg['p_paddr'] if seg['p_paddr'] < 0x20000000 else seg['p_vaddr'], seg.data())
					if seg['p_vaddr'] >= 0x20000000:
						uc.mem_write(seg['p_vaddr'], seg.data())
			for sec in elf.iter_sections():
				if isinstance(sec, SymbolTableSection):
					for s in sec.iter_symbols():
						if s.name:
							self.sym[s.name] = (s['st_value'], s['st_size'])
		ta, sz = self.sym['g_ClkTestAddr']
		got = struct.unpack(f'<{sz // 4}I', bytes(uc.mem_read(ta, sz)))
		for n, g in zip(NAMES, got):
			check('address of ' + n, g, OFF[n])
		self.m = Model()
		uc.mmio_map(0x40000000, 0x100000, self.m.read, 0x40000000, self.m.write, 0x40000000)
		uc.mem_map(0xE0000000, SCS - 0xE0000000)
		self.uc.mmio_map(SCS, 0x1000, self.m.read, SCS, self.m.write, SCS)
		self.wfi = None
		self.wfi_state = None
		fn, size = self.sym['SystemSleep']
		code = bytes(uc.mem_read(fn & ~1, size))
		self.wfi_at = None
		for i in range(0, size - 1, 2):
			if code[i:i + 2] == b'\x30\xbf':
				self.wfi_at = (fn & ~1) + i
				uc.mem_write(self.wfi_at, b'\x00\xbf')
		if self.wfi_at is None:
			raise Fail('no WFI in SystemSleep')
		uc.hook_add(UC_HOOK_CODE, self.code, begin=self.wfi_at, end=self.wfi_at + 2)

	def code(self, uc, address, size, _):
		m = self.m
		cr = m.mem[OFF['PWRCR']]
		scr = m.mem[OFF['SCR']]
		self.wfi = (scr, cr, m.mem[OFF['CR']])
		if scr & SLEEPDEEP and cr & LPDS and not cr & PDDS:
			m.mem[OFF['CR']] &= ~(HSEON | HSERDY | PLLON | PLLRDY)
			m.mem[OFF['CFGR']] &= ~(SW | SWS)

	def call(self, fn, *args):
		uc = self.uc
		self.m.log.clear()
		self.wfi = None
		for r, v in zip((UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3), args):
			uc.reg_write(r, v & 0xFFFFFFFF)
		uc.reg_write(UC_ARM_REG_LR, RET | 1)
		uc.reg_write(UC_ARM_REG_SP, 0x20003F00)
		uc.emu_start(self.sym[fn][0] | 1, RET, count=400_000_000)
		return uc.reg_read(UC_ARM_REG_R0)

	def quiet(self):
		# The LF waits poll with usDelay: no loops, the poll count is the time
		a, sz = self.sym['SystemMicroSecLoopCnt']
		self.uc.mem_write(a, bytes(sz))

	def var(self, name):
		a, sz = self.sym[name]
		return int.from_bytes(bytes(self.uc.mem_read(a, sz)), 'little')

	def reg(self, name):
		return self.m.mem[OFF[name]]

	def start(self, core, hz, low, freq, hse_ok=True):
		self.m.reset()
		self.m.hse_hz = hz or 8000000
		self.m.hse_ok = hse_ok
		self.call('ClkTestOsc', core, hz, low, freq)
		self.call('SystemInit')


def plan(target, hse, fixed):
	"""The fastest clock at or below target of the rules of the port: HSI, HSI/2
	PLL x2..16, HSE, HSE/PREDIV PLL x2..16, with the PLL limits of the part.
	Returns (Hz, source, pll, mul, div)"""
	if target == 0 or target > MAX_HZ:
		target = MAX_HZ
	cands = [(HSI, 'HSI', False, 1, 1)]
	cands += [(HSI // 2 * m, 'HSI', True, m, 1) for m in range(2, 17) if PLL_OUT[0] <= HSI // 2 * m <= HSI_PLL_MAX]
	if hse:
		cands.append((hse, 'HSE', False, 1, 1))
		for d in range(1, 17):
			if PLL_IN[0] <= hse // d <= PLL_IN[1]:
				cands += [((hse * m + d // 2) // d, 'HSE', True, m, d) for m in range(2, 17)
						  if PLL_OUT[0] <= (hse * m + d // 2) // d <= PLL_OUT[1]]
	cands = [c for c in cands if c[0] <= MAX_HZ]
	below = [c for c in cands if c[0] <= target]
	pool = below if below else [min(cands, key=lambda c: (c[0], c[1] != 'HSE', c[2]))]
	def rank(c):
		return (c[0], c[1] == 'HSE', not c[2])
	best = max(pool, key=rank) if below else pool[0]
	return best


def ws_of(hz):
	return 2 if hz > WS1_MAX else (1 if hz > WS0_MAX else 0)


def ppre1_of(hz):
	return 4 if hz > APB1_MAX else 0


def pclk(hz, idx):
	return hz >> 1 if idx == 0 and hz > APB1_MAX else hz


def verify_clock(e, hz, src, pll, mul, div, hse_hz, label):
	cfgr = e.reg('CFGR')
	cr = e.reg('CR')
	sws = (cfgr & SWS) >> 2
	check(label + ' SWS', sws, 2 if pll else (1 if src == 'HSE' else 0))
	if pll:
		check(label + ' PLLMUL', ((cfgr & PLLMUL) >> 18) + 2, mul)
		check(label + ' PLLSRC', bool(cfgr & PLLSRC), src == 'HSE')
		if src == 'HSE':
			check(label + ' PREDIV', (e.reg('CFGR2') & 15) + 1, div)
		check(label + ' PLLON', bool(cr & PLLON), True)
	else:
		check(label + ' PLLON', bool(cr & PLLON), False)
	check(label + ' HSEON', bool(cr & HSEON), src == 'HSE')
	check(label + ' HPRE', cfgr & HPRE, 0)
	check(label + ' PPRE1', (cfgr & PPRE1) >> 8, ppre1_of(hz))
	check(label + ' PPRE2', cfgr & PPRE2, 0)
	check(label + ' HCLK model', e.m.hclk(), hz)
	check(label + ' SystemCoreClockGet', e.call('SystemCoreClockGet'), hz)
	check(label + ' wait states', e.reg('ACR') & LATENCY, ws_of(hz))
	check(label + ' prefetch', bool(e.reg('ACR') & PRFTBE), True)


def test_init(e):
	cases = [
		(OSC_RC, 0, 0), (OSC_RC, 0, 24000000), (OSC_RC, 0, 30000000), (OSC_RC, 0, 8000000),
		(OSC_RC, 0, 4000000), (OSC_RC, 0, 64000000), (OSC_RC, 0, 72000000), (OSC_RC, 0, 100000000),
		(OSC_RC, 0, 36000000), (OSC_RC, 0, 40000000), (OSC_RC, 0, 48000000), (OSC_RC, 0, 52000000),
		(OSC_RC, 0, 56000000), (OSC_RC, 0, 60000000), (OSC_RC, 0, 1000),
		(OSC_XTAL, 8000000, 0), (OSC_XTAL, 8000000, 8000000), (OSC_XTAL, 8000000, 36000000),
		(OSC_XTAL, 8000000, 48000000), (OSC_XTAL, 8000000, 72000000), (OSC_XTAL, 8000000, 71000000),
		(OSC_XTAL, 12000000, 0), (OSC_XTAL, 12000000, 24000000), (OSC_XTAL, 25000000, 0),
		(OSC_XTAL, 25000000, 25000000), (OSC_XTAL, 32000000, 0), (OSC_XTAL, 4000000, 0),
		(OSC_XTAL, 16000000, 12000000), (OSC_XTAL, 16000000, 0), (OSC_TCXO, 8000000, 0),
		(OSC_TCXO, 26000000, 0), (OSC_TCXO, 24000000, 0),
		(OSC_XTAL, 3000000, 0), (OSC_XTAL, 40000000, 0),
	]
	for core, hz, freq in cases:
		e.start(core, hz, OSC_RC, freq)
		hse = hz if core != OSC_RC and 4000000 <= hz <= 32000000 else 0
		p = plan(freq, hse, False)
		label = f'core {core} {hz} Hz CoreFreq {freq}'
		verify_clock(e, p[0], p[1], p[2], p[3], p[4], hz, label)
		check(label + ' bypass', bool(e.reg('CR') & HSEBYP), core == OSC_TCXO and p[1] == 'HSE')
		check(label + ' SystemPowerModeGet', e.call('SystemPowerModeGet'), PERF)
		check(label + ' peripheral 0', e.call('SystemPeriphClockGet', 0), pclk(p[0], 0))
		check(label + ' peripheral set', e.call('SystemPeriphClockSet', 0, 1234), pclk(p[0], 0))
		check(label + ' peripheral 1', e.call('SystemPeriphClockGet', 1), p[0])
		check(label + ' peripheral set 1', e.call('SystemPeriphClockSet', 1, 1234), p[0])
		check(label + ' peripheral 2', e.call('SystemPeriphClockGet', 2), 0)


def test_hse_fail(e):
	for core in (OSC_XTAL, OSC_TCXO):
		e.start(core, 8000000, OSC_RC, 0, hse_ok=False)
		verify_clock(e, HSI_PLL_MAX, 'HSI', True, 16, 1, 8000000, 'crystal not started')
		check('HSEON cleared', e.reg('CR') & (HSEON | HSEBYP), 0)
	e.start(OSC_XTAL, 8000000, OSC_RC, 24000000, hse_ok=False)
	verify_clock(e, 24000000, 'HSI', True, 6, 1, 8000000, 'crystal not started 24 MHz')


def test_power_mode(e):
	pm = 'SystemPowerModeSet'
	e.start(OSC_XTAL, 8000000, OSC_RC, 0)
	check('start at 72 MHz', e.call('SystemCoreClockGet'), MAX_HZ)
	check('same mode', e.call(pm, PERF), 1)
	check('log of the same mode', e.m.log, [])
	check('refuse a mode', e.call(pm, 7), 0)
	check('refuse a mode 2', e.call(pm, 2), 0)
	check('low power', e.call(pm, LOWP), 1)
	check('mode get', e.call('SystemPowerModeGet'), LOWP)
	check('AHB divider', e.reg('CFGR') & HPRE, 8 << 4)
	check('core clock', e.call('SystemCoreClockGet'), 36000000)
	check('wait state at 36 MHz', e.reg('ACR') & LATENCY, 1)
	check('APB1 divider kept', (e.reg('CFGR') & PPRE1) >> 8, 4)
	check('peripheral clock 0', e.call('SystemPeriphClockGet', 0), 18000000)
	check('peripheral clock 1', e.call('SystemPeriphClockGet', 1), 36000000)
	f_low = e.var('SystemMicroSecLoopCnt')
	check('same mode again', e.call(pm, LOWP), 1)
	check('performance', e.call(pm, PERF), 1)
	check('wait state at 72 MHz', e.reg('ACR') & LATENCY, 2)
	check('AHB divider back', e.reg('CFGR') & HPRE, 0)
	check('core clock back', e.call('SystemCoreClockGet'), MAX_HZ)
	check('peripheral clock 0 back', e.call('SystemPeriphClockGet', 0), 36000000)
	check('delay factor follows the clock', e.var('SystemMicroSecLoopCnt') > f_low, True)
	# A divider set by other code is refused
	e.m.mem[OFF['CFGR']] |= 4 << 4
	e.m.mem[OFF['CFGR']] &= ~(8 << 4)
	check('refused after external divider', e.call(pm, LOWP), 0)
	check('mode kept', e.call('SystemPowerModeGet'), PERF)
	e.m.mem[OFF['CFGR']] &= ~HPRE
	e.start(OSC_RC, 0, OSC_RC, 0)
	check('start at 64 MHz', e.call('SystemCoreClockGet'), HSI_PLL_MAX)
	check('low power from the HSI PLL', e.call(pm, LOWP), 1)
	check('32 MHz', e.call('SystemCoreClockGet'), 32000000)
	check('wait state at 32 MHz', e.reg('ACR') & LATENCY, 1)
	check('performance from the HSI PLL', e.call(pm, PERF), 1)
	check('wait states at 64 MHz', e.reg('ACR') & LATENCY, 2)
	e.start(OSC_RC, 0, OSC_RC, 8000000)
	check('low power from the HSI', e.call(pm, LOWP), 1)
	check('4 MHz', e.call('SystemCoreClockGet'), 4000000)
	check('performance from the HSI', e.call(pm, PERF), 1)
	check('8 MHz', e.call('SystemCoreClockGet'), 8000000)


def test_hf(e):
	e.start(OSC_RC, 0, OSC_RC, 0)
	e.call('SystemHighFreqClockDisable')
	check('Disable at zero', e.m.log, [])
	for n in range(1, 4):
		check(f'Enable {n}', e.call('SystemHighFreqClockEnable'), 1)
	check('Enable writes nothing', e.m.log, [])
	for n in range(4):
		e.call('SystemHighFreqClockDisable')
	check('Disable writes nothing', e.m.log, [])
	check('Enable after Disable', e.call('SystemHighFreqClockEnable'), 1)
	check('HF start time', e.call('SystemHighFreqClockStartTime'), 0)
	check('HF calibrate', e.call('SystemHighFreqClockCalibrate'), 0)
	check('LF calibrate', e.call('SystemLowFreqClockCalibrate'), 0)
	check('core clock kept', e.call('SystemCoreClockGet'), HSI_PLL_MAX)


def test_lf_lsi(e):
	e.start(OSC_RC, 0, OSC_RC, 0)
	e.quiet()
	m = e.m
	check('LSI off', e.reg('CSR') & LSION, 0)
	check('Enable', e.call('SystemLowFreqClockEnable'), 1)
	check('LSION', bool(e.reg('CSR') & LSION), True)
	check('start time', e.call('SystemLowFreqClockStartTime') > 0, True)
	t = e.call('SystemLowFreqClockStartTime')
	check('start time multiple of the poll', t % 10, 0)
	m.log.clear()
	check('Enable again', e.call('SystemLowFreqClockEnable'), 1)
	check('second Enable writes nothing', [x for x in m.log if x[0] != OFF['CSR']], [])
	check('running LSI has no start wait', e.call('SystemLowFreqClockStartTime'), 0)
	e.call('SystemLowFreqClockDisable')
	check('LSI stays for the second user', bool(e.reg('CSR') & LSION), True)
	e.call('SystemLowFreqClockDisable')
	check('LSI stopped by the last user', e.reg('CSR') & LSION, 0)
	e.call('SystemLowFreqClockDisable')
	check('Disable at zero', e.reg('CSR') & LSION, 0)
	# Running before the first Enable: not stopped
	m.mem[OFF['CSR']] = LSION | LSIRDY
	check('Enable on a running LSI', e.call('SystemLowFreqClockEnable'), 1)
	check('no wait', e.call('SystemLowFreqClockStartTime'), 0)
	e.call('SystemLowFreqClockDisable')
	check('running LSI kept', bool(e.reg('CSR') & LSION), True)
	# Counted on by the RTC: not stopped
	m.mem[OFF['CSR']] = 0
	m.lsi_cnt = 0
	check('Enable', e.call('SystemLowFreqClockEnable'), 1)
	m.mem[OFF['BDCR']] = RTCEN | (3 << 8)
	e.call('SystemLowFreqClockDisable')
	check('LSI kept for the RTC', bool(e.reg('CSR') & LSION), True)
	# RTC on the other oscillator does not hold the LSI
	m.mem[OFF['BDCR']] = RTCEN | (1 << 8)
	m.mem[OFF['CSR']] = 0
	m.lsi_cnt = 0
	e.call('SystemLowFreqClockEnable')
	e.call('SystemLowFreqClockDisable')
	check('LSI stopped, the RTC uses the LSE', e.reg('CSR') & LSION, 0)


def test_lf_lse(e):
	for kind in (OSC_XTAL, OSC_TCXO):
		e.start(OSC_RC, 0, kind, 0)
		e.quiet()
		m = e.m
		check('Enable', e.call('SystemLowFreqClockEnable'), 1)
		check('PWR clock', bool(e.reg('APB1ENR') & PWREN), True)
		check('DBP', bool(e.reg('PWRCR') & DBP), True)
		check('LSEON', bool(e.reg('BDCR') & LSEON), True)
		check('LSEBYP', bool(e.reg('BDCR') & LSEBYP), kind == OSC_TCXO)
		check('LSI untouched', e.reg('CSR') & LSION, 0)
		check('start time', e.call('SystemLowFreqClockStartTime') > 0, True)
		check('second LSE Enable', e.call('SystemLowFreqClockEnable'), 1)
		check('running LSE has no start wait', e.call('SystemLowFreqClockStartTime'), 0)
		e.call('SystemLowFreqClockDisable')
		check('LSE stays on for the first user', bool(e.reg('BDCR') & LSERDY), True)
		e.call('SystemLowFreqClockDisable')
		check('LSE stopped', e.reg('BDCR') & (LSEON | LSEBYP), 0)
		# The LSE does not start: Enable fails, the oscillator is stopped, no count is kept
		m.lse_ok = False
		check('LSE failure', e.call('SystemLowFreqClockEnable'), 0)
		check('LSE off after failure', e.reg('BDCR') & (LSEON | LSEBYP), 0)
		m.lse_ok = True
		check('Enable after a failure', e.call('SystemLowFreqClockEnable'), 1)
		e.call('SystemLowFreqClockDisable')
		check('one Disable stops it', e.reg('BDCR') & LSEON, 0)
		# RTC counts on the LSE
		check('Enable', e.call('SystemLowFreqClockEnable'), 1)
		m.mem[OFF['BDCR']] |= RTCEN | (1 << 8)
		e.call('SystemLowFreqClockDisable')
		check('LSE kept for the RTC', bool(e.reg('BDCR') & LSEON), True)


def test_sleep(e):
	for core, hz, freq in ((OSC_RC, 0, 0), (OSC_XTAL, 8000000, 0), (OSC_XTAL, 12000000, 24000000), (OSC_TCXO, 24000000, 0), (OSC_XTAL, 8000000, 48000000)):
		e.start(core, hz, OSC_RC, freq)
		hz_before = e.call('SystemCoreClockGet')
		cfgr = e.reg('CFGR')
		cr_before = e.reg('CR')
		e.m.mem[OFF['SCR']] = SLEEPONEXIT
		e.call('SystemSleep')
		label = f'sleep core {core} {hz} {freq}'
		check(label + ' reached WFI', e.wfi is not None, True)
		scr, pwr, cr = e.wfi
		check(label + ' SLEEPDEEP and no SLEEPONEXIT at WFI', scr & (SLEEPDEEP | SLEEPONEXIT), SLEEPDEEP)
		check(label + ' LPDS', bool(pwr & LPDS), True)
		check(label + ' no PDDS', pwr & PDDS, 0)
		check(label + ' SCR restored', e.reg('SCR'), SLEEPONEXIT)
		check(label + ' SW', e.reg('CFGR') & SW, cfgr & SW)
		check(label + ' SWS', e.reg('CFGR') & SWS, cfgr & SWS)
		check(label + ' CR', e.reg('CR') & (HSEON | PLLON), cr_before & (HSEON | PLLON))
		check(label + ' clock', e.call('SystemCoreClockGet'), hz_before)
		check(label + ' wait states', e.reg('ACR') & LATENCY, ws_of(hz_before))
		check(label + ' APB1 divider', (e.reg('CFGR') & PPRE1) >> 8, ppre1_of(hz_before))
	# Low power mode before Stop: the divider stays
	e.start(OSC_RC, 0, OSC_RC, 0)
	e.call('SystemPowerModeSet', LOWP)
	e.call('SystemSleep')
	check('divider after Stop', e.reg('CFGR') & HPRE, 8 << 4)
	check('clock after Stop in low power', e.call('SystemCoreClockGet'), HSI_PLL_MAX // 2)
	# The crystal does not restart: the core runs on the HSI
	e.start(OSC_XTAL, 8000000, OSC_RC, 0)
	e.m.hse_ok = False
	e.call('SystemSleep')
	check('HSI after a failed restore', e.reg('CFGR') & SWS, 0)
	check('core clock on the HSI', e.call('SystemCoreClockGet'), HSI)
	check('wait states kept', e.reg('ACR') & LATENCY, 2)
	# Sleep in the HSI start: nothing to restore
	e.start(OSC_RC, 0, OSC_RC, 8000000)
	e.call('SystemSleep')
	check('HSI start: clock', e.call('SystemCoreClockGet'), HSI)


def test_factors(e):
	# No measured value for the part yet: the factors grow with the frequency
	prev_us = prev_ns = 0
	for hz in (8000000, 16000000, 32000000, 64000000):
		e.start(OSC_RC, 0, OSC_RC, hz)
		us = e.var('SystemMicroSecLoopCnt')
		ns = e.var('SystemnsDelayFactor')
		check(f'{hz} Hz us factor grows', us > prev_us, True)
		check(f'{hz} Hz ns factor grows', ns > prev_ns, True)
		prev_us, prev_ns = us, ns


def test_register_readback(e):
	e.m.reset()
	e.uc.mem_write(e.sym['SystemCoreClock'][0], (123).to_bytes(4, 'little'))
	# PLL from HSI/2, x6, AHB /2, APB1 /4, APB2 /2. SW still requests HSI.
	e.m.mem[OFF['CFGR']] = (2 << 2) | (4 << 18) | (8 << 4) | (5 << 8) | (4 << 11)
	check('live CPU clock', e.call('SystemCoreClockGet'), 12_000_000)
	check('live APB1 clock', e.call('SystemPeriphClockGet', 0), 3_000_000)
	check('live APB2 clock', e.call('SystemPeriphClockGet', 1), 6_000_000)
	check('no third bus', e.call('SystemPeriphClockGet', 2), 0)
	check('getter preserves CMSIS clock', e.var('SystemCoreClock'), 123)
	e.call('SystemCoreClockUpdate')
	check('CMSIS clock after update', e.var('SystemCoreClock'), 12_000_000)
	# HSE 8 MHz through PREDIV /2, x9 = 36 MHz, no AHB divider
	e.m.mem[OFF['CFGR']] = (2 << 2) | (1 << 16) | (7 << 18)
	e.m.mem[OFF['CFGR2']] = 1
	e.call('ClkTestOsc', 1, 8_000_000, 0, 0)
	check('live CPU clock from the HSE PLL', e.call('SystemCoreClockGet'), 36_000_000)


TESTS = [test_register_readback, test_init, test_hse_fail, test_power_mode, test_hf, test_lf_lsi, test_lf_lse, test_sleep, test_factors]


def check_vectors():
	"""The vector file of each part compiles, with the device header included as the
	library project does and without it, and defines one vector table of 82 entries
	at least."""
	for part in ('STM32F301x8', 'STM32F302x8'):
		src = ROOT / 'ARM/ST/STM32F3xx' / part / 'lib/src' / ('Vectors_' + part + '.c')
		inc = ['-I' + str(ROOT / 'ARM/ST/include'), '-I' + str(ROOT / 'ARM/ST/STM32F3xx/include'),
			   '-I' + str(ROOT / 'ARM/CMSIS/Core/Include'), '-I' + str(ROOT / 'include')]
		for forced in ([], ['-include', 'stm32.h']):
			with tempfile.TemporaryDirectory() as tmp:
				obj = Path(tmp) / 'v.o'
				run(['arm-none-eabi-gcc', '-mcpu=cortex-m4', '-mthumb', '-mfloat-abi=hard', '-mfpu=fpv4-sp-d16', '-Os',
					 '-std=gnu17', '-Wall', '-Werror', '-D' + part, *inc, *forced, '-c', src, '-o', obj])
				syms = subprocess.run(['arm-none-eabi-nm', '-S', obj], capture_output=True, text=True, check=True).stdout
				ok = any(line.split()[-1] == '__Vectors' and int(line.split()[1], 16) >= 82 * 4
						 for line in syms.splitlines() if len(line.split()) == 4)
				if not ok:
					raise SystemExit(f'FAIL {part} vector file: no __Vectors table of 82 entries')
		print(f'{part} vector file: PASS')


def main():
	flags = ['-mcpu=cortex-m4', '-mthumb', '-mfloat-abi=soft', '-DSTM32F302x8', '-ffunction-sections', '-fdata-sections',
			 '-I' + str(ROOT / 'include'), '-I' + str(ROOT / 'ARM/include'), '-I' + str(ROOT / 'ARM/ST/include'),
			 '-I' + str(ROOT / 'ARM/ST/STM32F3xx/include'), '-I' + str(ROOT / 'ARM/CMSIS/Core/Include')]
	check_vectors()
	fail = 0
	with tempfile.TemporaryDirectory() as tmp:
		for opt in ('-O0', '-Os'):
			objs = []
			for src in (HERE / 'clock_fw.c', ROOT / 'ARM/ST/STM32F3xx/src/system_stm32f3xx.c'):
				obj = Path(tmp) / (src.stem + opt + '.o')
				run(['arm-none-eabi-gcc', *flags, opt, '-c', src, '-o', obj])
				objs.append(obj)
			elf = Path(tmp) / ('clock' + opt + '.elf')
			run(['arm-none-eabi-gcc', '-mcpu=cortex-m4', '-mthumb', '-mfloat-abi=soft', '-nostartfiles', '-T' + str(HERE / 'clock_fw.ld'),
				 *objs, '-specs=nosys.specs', '-lc', '-lgcc', '-o', elf])
			e = Emu(elf)
			for t in TESTS:
				try:
					t(e)
				except Fail as x:
					fail += 1
					print(f'STM32F302x8 {opt} {t.__name__}: FAIL {x}')
				except Exception as x:
					fail += 1
					print(f'STM32F302x8 {opt} {t.__name__}: ERROR {type(x).__name__} {x}')
			print(f'STM32F302x8 {opt}: {len(TESTS)} tests run')
	if fail:
		raise SystemExit(1)
	print('STM32F3 system file: PASS. Register model only. Hardware not tested by this script.')


if __name__ == '__main__':
	main()
