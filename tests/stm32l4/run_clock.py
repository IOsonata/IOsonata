#!/usr/bin/env python3
"""Build the STM32L4 and L4+ system file with clock_fw.c and run it in Unicorn.

Run: python3 tests/stm32l4/run_clock.py

The production system file, ARM/ST/STM32L4xx/src/system_stm32l4xx.c, is built
at -O0 and -Os for the STM32L432 and STM32L476 (80 MHz) and STM32L4R5 (120 MHz, boost
mode). The emulator calls its functions directly against a model of the RCC,
FLASH ACR, PWR CR1, SR2, SCR and CR5 and SCB SCR. The model applies:

- MSI, HSI16 always able to start, HSE when the test says the oscillator
  starts, the PLL ready when its source is and its settings are legal: input
  divider, input frequency, multiplier, VCO range. SWS follows SW when the
  source is ready, the PLL output enabled for the PLL.
- PLLCFGR written only while the PLL is off, the HSEBYP bit only while the HSE
  is off, an oscillator held while it is the system clock or the PLL source
- LSI and LSE ready after a number of reads of CSR or BDCR, BDCR written only
  with DBP set, PWR registers only with the PWR clock
- flash wait states: HCLK above the limit of the latency fails, whatever
  register write leads to it. L4+: SYSCLK above 80 MHz without boost mode
  fails, and so does a switch to a clock above 80 MHz with the AHB divider 1.
- Stop mode at WFI: SLEEPDEEP and LPMS Stop 1 stop the HSE and the PLL and
  select the MSI or the HSI16 per STOPWUCK

Checks: the clock SystemInit selects for several declared clocks and CoreFreq
values, compared with a search of all the PLL settings by this script; the
registers of the selected clock; a crystal that does not start; entry with the
PLL already running; the peripheral clock and the power mode, where the APB
frequency stays when the AHB divides by two; the HF and LF enable and disable
counts and the registers they write; the LF start time; an oscillator the RTC
counts on or that ran before the first enable is not stopped; SystemSleep
registers, the wait states, the SCR restore and the clock restore, also when
the crystal does not restart; the delay factors follow the frequency. Requires
arm-none-eabi-gcc, unicorn and pyelftools. Hardware not tested by this script.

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
RET = 0x0801F000
SCS = 0xE000E000
HSI = 16000000
HSE_MIN, HSE_MAX = 4000000, 48000000
MSI_TABLE = [100000, 200000, 400000, 800000, 1000000, 2000000, 4000000, 8000000, 16000000, 24000000, 32000000, 48000000]

# RCC CR
MSION, MSIRDY, MSIRGSEL, MSIRANGE = 1 << 0, 1 << 1, 1 << 3, 15 << 4
HSION, HSIKERON, HSIRDY = 1 << 8, 1 << 9, 1 << 10
HSEON, HSERDY, HSEBYP, CSSON, PLLON, PLLRDY = 1 << 16, 1 << 17, 1 << 18, 1 << 19, 1 << 24, 1 << 25
# RCC CFGR
SW, SWS, HPRE, PPRE1, PPRE2, STOPWUCK = 3, 3 << 2, 15 << 4, 7 << 8, 7 << 11, 1 << 15
# RCC PLLCFGR
PLLSRC, PLLM, PLLN, PLLREN, PLLR = 3, 15 << 4, 127 << 8, 1 << 24, 3 << 25
LSION, LSIRDY = 1, 2
LSEON, LSERDY, LSEBYP, RTCSEL, RTCEN = 1, 2, 4, 3 << 8, 1 << 15
MSIPLLEN = 1 << 2
PWREN = 1 << 28
LATENCY = 7
PRFTEN, ICEN, DCEN = 1 << 8, 1 << 9, 1 << 10
LPMS, DBP = 7, 1 << 8
VOSF, R1MODE = 1 << 10, 1 << 8
SLEEPONEXIT, SLEEPDEEP = 2, 4
OSC_RC, OSC_XTAL, OSC_TCXO = 0, 1, 2
PERF, LOWP = 0, 1
AHB_SHIFT = [0, 0, 0, 0, 0, 0, 0, 0, 1, 2, 3, 4, 6, 7, 8, 9]

NAMES = ['CR', 'CFGR', 'PLLCFGR', 'CIER', 'APB1ENR1', 'BDCR', 'CSR', 'ACR', 'PWRCR1', 'PWRSR2', 'PWRSCR', 'PWRCR5', 'SCR']
OFF = {'CR': 0x40021000, 'CFGR': 0x40021008, 'PLLCFGR': 0x4002100C, 'CIER': 0x40021018, 'APB1ENR1': 0x40021058,
       'BDCR': 0x40021090, 'CSR': 0x40021094, 'ACR': 0x40022000, 'PWRCR1': 0x40007000, 'PWRSR2': 0x40007014,
       'PWRSCR': 0x40007018, 'PWRCR5': 0x40007080, 'SCR': SCS + 0xD10}


class Part:
	def __init__(self, name, define, mcpu, max_hz, plin_min, nmax, mmax, ws_step, boost):
		self.name, self.define, self.mcpu = name, define, mcpu
		self.max_hz, self.plin_min, self.nmax, self.mmax = max_hz, plin_min, nmax, mmax
		self.ws_step, self.boost = ws_step, boost


PARTS = [
	Part('STM32L432', 'STM32L432xx', 'cortex-m4', 80000000, 4000000, 86, 8, 16000000, False),
	Part('STM32L476', 'STM32L476xx', 'cortex-m4', 80000000, 4000000, 86, 8, 16000000, False),
	Part('STM32L4R5', 'STM32L4R5xx', 'cortex-m4', 120000000, 2660000, 127, 16, 20000000, True),
]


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
	def __init__(self, part):
		self.part = part
		self.hse_hz = 8000000
		self.hse_ok = True
		self.lse_ok = True
		self.lsi_reads = 3
		self.lse_reads = 5
		self.reset()

	def reset(self):
		self.mem = {a: 0 for a in OFF.values() if a}
		self.mem[OFF['CR']] = MSION | MSIRDY
		self.mem[OFF['CSR']] = 6 << 8
		self.mem[OFF['PLLCFGR']] = 0x1000
		self.mem[OFF['ACR']] = ICEN | DCEN
		self.mem[OFF['PWRCR1']] = 0x200
		self.mem[OFF['PWRCR5']] = R1MODE
		self.log = []
		self.lsi_cnt = 0
		self.lse_cnt = 0

	def msi_hz(self):
		cr = self.mem[OFF['CR']]
		r = (cr & MSIRANGE) >> 4 if cr & MSIRGSEL else (self.mem[OFF['CSR']] >> 8) & 15
		return MSI_TABLE[min(r, 11)]

	def pll_hz(self):
		p = self.mem[OFF['PLLCFGR']]
		src = {1: self.msi_hz(), 2: HSI, 3: self.hse_hz}.get(p & PLLSRC, 0)
		m = ((p & PLLM) >> 4) + 1
		n = (p & PLLN) >> 8
		r = (((p & PLLR) >> 25) + 1) * 2
		return src, m, n, r

	def sysclk(self, sws=None):
		cfgr = self.mem[OFF['CFGR']]
		sws = (cfgr & SWS) >> 2 if sws is None else sws
		if sws == 0:
			return self.msi_hz()
		if sws == 1:
			return HSI
		if sws == 2:
			return self.hse_hz
		src, m, n, r = self.pll_hz()
		return src * n // (m * r)

	def hclk(self):
		return self.sysclk() >> AHB_SHIFT[(self.mem[OFF['CFGR']] & HPRE) >> 4]

	def ok_limits(self):
		p = self.part
		hz = self.hclk()
		acr = self.mem[OFF['ACR']]
		need = max(0, -(-hz // p.ws_step) - 1)
		if (acr & LATENCY) < need:
			raise Fail(f'HCLK {hz} Hz with {acr & LATENCY} flash wait states, {need} needed')
		sysclk = self.sysclk()
		if sysclk > p.max_hz or hz > p.max_hz:
			raise Fail(f'SYSCLK {sysclk} Hz above the limit')
		if p.boost and sysclk > 80000000 and self.mem[OFF['PWRCR5']] & R1MODE:
			raise Fail(f'SYSCLK {sysclk} Hz without boost mode')

	def check_pll(self):
		p = self.part
		src, m, n, r = self.pll_hz()
		if src == 0:
			raise Fail('PLL on without a source')
		pin = src / m
		if pin < p.plin_min or pin > 16000000:
			raise Fail(f'PLL input {pin} Hz out of range')
		if not 8 <= n <= p.nmax:
			raise Fail(f'PLLN {n} out of range')
		vco = src * n / m
		if vco < 64000000 or vco > 344000000:
			raise Fail(f'VCO {vco} Hz out of range')

	def settle(self):
		cr = self.mem[OFF['CR']]
		cfgr = self.mem[OFF['CFGR']]
		pc = self.mem[OFF['PLLCFGR']]
		cr = (cr & ~MSIRDY) | (MSIRDY if cr & MSION else 0)
		cr = (cr & ~HSIRDY) | (HSIRDY if cr & HSION else 0)
		cr = (cr & ~HSERDY) | (HSERDY if cr & HSEON and self.hse_ok else 0)
		src = pc & PLLSRC
		src_ok = {1: cr & MSIRDY, 2: cr & HSIRDY, 3: cr & HSERDY}.get(src, 0)
		if cr & PLLON and not cr & PLLRDY:
			self.mem[OFF['CR']] = cr
			self.check_pll()
		cr = (cr & ~PLLRDY) | (PLLRDY if cr & PLLON and src_ok else 0)
		self.mem[OFF['CR']] = cr
		sw = cfgr & SW
		ready = {0: cr & MSIRDY, 1: cr & HSIRDY, 2: cr & HSERDY, 3: cr & PLLRDY and pc & PLLREN}.get(sw, 0)
		if ready and (cfgr & SWS) >> 2 != sw:
			if self.part.boost and self.sysclk(sw) > 80000000 and not cfgr & HPRE:
				raise Fail('switch to a clock above 80 MHz with the AHB divider 1')
			cfgr = (cfgr & ~SWS) | (sw << 2)
			self.mem[OFF['CFGR']] = cfgr
		self.ok_limits()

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
		cfgr = self.mem[OFF['CFGR']]
		pc = self.mem[OFF['PLLCFGR']]
		sws = (cfgr & SWS) >> 2
		pll_src = pc & PLLSRC
		if a == OFF['CR']:
			ro = MSIRDY | HSIRDY | HSERDY | PLLRDY
			value = (value & ~ro) | (old & ro)
			if old & MSION and not value & MSION and (sws == 0 or (old & PLLON and pll_src == 1)):
				value |= MSION
			if old & HSION and not value & HSION and (sws == 1 or (old & PLLON and pll_src == 2)):
				value |= HSION
			if old & HSEON and not value & HSEON and (sws == 2 or (old & PLLON and pll_src == 3)):
				value |= HSEON
			if old & HSEON and (value & HSEBYP) != (old & HSEBYP):
				value = (value & ~HSEBYP) | (old & HSEBYP)
			if value & MSIPLLEN and not self.mem[OFF['BDCR']] & LSERDY:
				raise Fail('MSIPLLEN set without the LSE ready')
			if not self.mem[OFF['BDCR']] & LSERDY:
				value &= ~MSIPLLEN
			if old & PLLON and not value & PLLON and sws == 3:
				value |= PLLON
		elif a == OFF['CFGR']:
			value = (value & ~SWS) | (old & SWS)
		elif a == OFF['PLLCFGR']:
			if cr & (PLLON | PLLRDY):
				if (value ^ old) & ~PLLREN:
					raise Fail('PLLCFGR written with the PLL on')
			if (value ^ old) & PLLREN and sws == 3:
				raise Fail('PLLREN changed while the PLL is the system clock')
		elif a == OFF['BDCR']:
			if not self.mem[OFF['PWRCR1']] & DBP:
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
		elif a in (OFF['PWRCR1'], OFF['PWRSCR'], OFF['PWRCR5']):
			if not self.mem[OFF['APB1ENR1']] & PWREN:
				raise Fail('PWR register written without the PWR clock')
			if a == OFF['PWRSCR']:
				return
			if a == OFF['PWRCR5']:
				if not self.part.boost:
					raise Fail('PWR CR5 written on a part without boost mode')
				self.mem[OFF['PWRSR2']] = VOSF
		if a == OFF['PWRSR2']:
			return
		self.mem[a] = value & 0xFFFFFFFF
		if a in (OFF['CR'], OFF['CFGR'], OFF['PLLCFGR'], OFF['ACR'], OFF['PWRCR5']):
			self.settle()
		if a == OFF['PWRCR5']:
			self.mem[OFF['PWRSR2']] = 0


class Emu:
	def __init__(self, path, part):
		self.part = part
		self.uc = uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
		uc.ctl_set_cpu_model(arm_const.UC_CPU_ARM_CORTEX_M4)
		uc.mem_map(0x08000000, 0x20000)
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
			check('address of ' + n, g, OFF[n] if n != 'PWRCR5' or part.boost else 0)
		self.m = Model(part)
		uc.mmio_map(0x40000000, 0x100000, self.m.read, 0x40000000, self.m.write, 0x40000000)
		uc.mem_map(0xE0000000, SCS - 0xE0000000)
		uc.mmio_map(SCS, 0x1000, self.m.read, SCS, self.m.write, SCS)
		self.wfi = None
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
		pwr = m.mem[OFF['PWRCR1']]
		scr = m.mem[OFF['SCR']]
		self.wfi = (scr, pwr, m.mem[OFF['CR']], m.mem[OFF['CFGR']])
		if scr & SLEEPDEEP and pwr & LPMS == 1:
			hsi = bool(m.mem[OFF['CFGR']] & STOPWUCK)
			cr = m.mem[OFF['CR']] & ~(HSEON | HSERDY | PLLON | PLLRDY | MSION | MSIRDY | HSION | HSIRDY)
			cr |= (HSION | HSIRDY) if hsi else (MSION | MSIRDY)
			m.mem[OFF['CR']] = cr
			m.mem[OFF['CFGR']] = (m.mem[OFF['CFGR']] & ~(SW | SWS)) | (1 if hsi else 0) | ((1 if hsi else 0) << 2)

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
		self.m.hse_hz = hz if core != OSC_RC and HSE_MIN <= hz <= HSE_MAX else 8000000
		self.m.hse_ok = hse_ok
		self.call('ClkTestOsc', core, hz, low, freq)
		self.call('SystemInit')


def msi_range(hz):
	r = 0
	while r < 11 and MSI_TABLE[r + 1] <= hz:
		r += 1
	return r


def plan(part, target, msi_src, hse):
	"""The fastest clock at or below target by a search of every setting:
	MSI at the range of msi_src, HSI16, HSE, direct or through the PLL.
	Returns (Hz, source, pll) where source is HSE, MSI or HSI."""
	if target == 0 or target > part.max_hz:
		target = part.max_hz
	srcs = []
	if hse:
		srcs.append(('HSE', hse))
	else:
		srcs += [('HSI', HSI), ('MSI', MSI_TABLE[msi_range(msi_src)])]
	cands = []
	for name, f in srcs:
		cands.append((f, name, False))
		for m in range(1, part.mmax + 1):
			if not part.plin_min * m <= f <= 16000000 * m:
				continue
			for n in range(8, part.nmax + 1):
				if f * n < 64000000 * m or f * n > 344000000 * m:
					continue
				for r in (2, 4, 6, 8):
					cands.append((f * n // (m * r), name, True))
	cands = [c for c in cands if c[0] <= part.max_hz]

	def rank(c):
		return (c[1] == 'HSE', not c[2], c[1] == 'MSI')
	below = [c for c in cands if c[0] <= target]
	if below:
		best = max(below, key=lambda c: (c[0], rank(c)))
	else:
		best = min(cands, key=lambda c: (c[0], tuple(not x for x in rank(c))))
	return best


def expected(part, core, hz, freq, hse_ok=True):
	hse_usable = core != OSC_RC and HSE_MIN <= hz <= HSE_MAX
	if hse_usable and hse_ok:
		return plan(part, freq, 0, hz)
	return plan(part, freq, hz if core == OSC_RC else (freq if freq else part.max_hz), 0)


def verify_clock(e, p, core, msi_src, label):
	hz, src, pll = p
	cfgr = e.reg('CFGR')
	cr = e.reg('CR')
	sws = (cfgr & SWS) >> 2
	check(label + ' SWS', sws, 3 if pll else {'MSI': 0, 'HSI': 1, 'HSE': 2}[src])
	if pll:
		pc = e.reg('PLLCFGR')
		check(label + ' PLLSRC', pc & PLLSRC, {'MSI': 1, 'HSI': 2, 'HSE': 3}[src])
		check(label + ' PLLREN', bool(pc & PLLREN), True)
	check(label + ' PLLON', bool(cr & PLLON), pll)
	check(label + ' HSEON', bool(cr & HSEON), src == 'HSE')
	check(label + ' HSION', bool(cr & HSION), src == 'HSI')
	check(label + ' MSION', bool(cr & MSION), src == 'MSI')
	if src == 'MSI':
		check(label + ' MSIRGSEL', bool(cr & MSIRGSEL), True)
		check(label + ' MSI range', MSI_TABLE[(cr & MSIRANGE) >> 4], MSI_TABLE[msi_range(msi_src)])
	check(label + ' bypass', bool(cr & HSEBYP), core == OSC_TCXO and src == 'HSE')
	check(label + ' CSSON', cr & CSSON, 0)
	check(label + ' HPRE', cfgr & HPRE, 0)
	check(label + ' PPRE1', (cfgr & PPRE1) >> 8, 4)
	check(label + ' PPRE2', (cfgr & PPRE2) >> 11, 4)
	check(label + ' HCLK model', e.m.hclk(), hz)
	check(label + ' SystemCoreClockGet', e.call('SystemCoreClockGet'), hz)
	check(label + ' SystemHFClockGet', e.call('SystemHFClockGet'), hz)
	need = max(0, -(-hz // e.part.ws_step) - 1)
	check(label + ' wait state', e.reg('ACR') & LATENCY, need)
	check(label + ' caches', e.reg('ACR') & (PRFTEN | ICEN | DCEN), PRFTEN | ICEN | DCEN)
	if e.part.boost:
		check(label + ' boost mode', bool(e.reg('PWRCR5') & R1MODE), hz <= 80000000)


def cases(part):
	t = [0, part.max_hz, 80000000, 48000000, 24000000, 16000000, 10000000, 4000000, 1000000, 1000]
	rc = [(OSC_RC, 48000000, f) for f in t] + [(OSC_RC, 4000000, 0), (OSC_RC, 4000000, 4000000), (OSC_RC, 8000000, 0),
		(OSC_RC, 24000000, 30000000), (OSC_RC, 100000, 0), (OSC_RC, 2000000, 16000000), (OSC_RC, 0, 0)]
	xt = []
	for hz in (8000000, 12000000, 16000000, 25000000, 32000000, 48000000, 4000000, 40000000):
		xt += [(OSC_XTAL, hz, f) for f in (0, 24000000, 80000000, 10000000)]
	xt += [(OSC_TCXO, 26000000, 0), (OSC_TCXO, 24000000, 0), (OSC_TCXO, 32000000, 48000000), (OSC_XTAL, 3000000, 0),
		   (OSC_XTAL, 60000000, 0), (OSC_XTAL, 8000000, 1000)]
	return rc + xt


def test_init(e):
	for core, hz, freq in cases(e.part):
		e.start(core, hz, OSC_RC, freq)
		label = f'core {core} {hz} Hz CoreFreq {freq}'
		p = expected(e.part, core, hz, freq)
		verify_clock(e, p, core, hz if core == OSC_RC else (freq if freq else e.part.max_hz), label)
		check(label + ' SystemPowerModeGet', e.call('SystemPowerModeGet'), PERF)
		check(label + ' peripheral 0', e.call('SystemPeriphClockGet', 0), p[0] // 2)
		check(label + ' peripheral 1', e.call('SystemPeriphClockGet', 1), p[0] // 2)
		check(label + ' peripheral 2', e.call('SystemPeriphClockGet', 2), 0)


def test_clock_readback(e):
	e.start(OSC_RC, 48000000, OSC_RC, 0)
	# Change the active source and dividers without a CMSIS clock update.
	e.m.mem[OFF['CR']] = MSION | MSIRDY | MSIRGSEL | (6 << 4)
	e.m.mem[OFF['CFGR']] = (8 << 4) | (4 << 8) | (5 << 11)
	check('live MSI and AHB', e.call('SystemCoreClockGet'), 2000000)
	check('live HF clock', e.call('SystemHFClockGet'), 2000000)
	check('live APB1', e.call('SystemPeriphClockGet', 0), 1000000)
	check('live APB2', e.call('SystemPeriphClockGet', 1), 500000)
	e.call('SystemCoreClockUpdate')
	check('CMSIS clock update', e.var('SystemCoreClock'), 2000000)


def test_hse_fail(e):
	for core in (OSC_XTAL, OSC_TCXO):
		for freq in (0, 24000000, 10000000):
			e.start(core, 8000000, OSC_RC, freq, hse_ok=False)
			p = expected(e.part, core, 8000000, freq, hse_ok=False)
			verify_clock(e, p, core, freq if freq else e.part.max_hz, f'crystal not started core {core} {freq}')
			check('HSEON cleared', e.reg('CR') & (HSEON | HSEBYP), 0)


def test_boot_state(e):
	# Entry with the PLL running as the system clock, as left by a bootloader
	m = e.m
	for core, hz, freq in ((OSC_RC, 48000000, 0), (OSC_XTAL, 8000000, 24000000), (OSC_RC, 4000000, 0)):
		e.start(OSC_RC, 0, OSC_RC, 0)
		m.mem[OFF['PLLCFGR']] = 3 | (1 << 4) | (20 << 8) | PLLREN
		m.mem[OFF['CR']] |= HSEON | HSERDY | PLLON | PLLRDY | HSION | HSIRDY
		m.mem[OFF['ACR']] = 2 | ICEN
		m.mem[OFF['CFGR']] = 3 | (3 << 2)
		m.hse_hz = 8000000
		e.call('ClkTestOsc', core, hz, OSC_RC, freq)
		e.call('SystemInit')
		p = expected(e.part, core, hz, freq)
		verify_clock(e, p, core, hz if core == OSC_RC else (freq if freq else e.part.max_hz), f'boot state {core} {hz} {freq}')


def test_power_mode(e):
	part = e.part
	pm = 'SystemPowerModeSet'
	e.start(OSC_RC, 48000000, OSC_RC, 0)
	hz = e.call('SystemCoreClockGet')
	check('same mode', e.call(pm, PERF), 1)
	check('log of the same mode', e.m.log, [])
	check('refuse a mode', e.call(pm, 7), 0)
	check('refuse a mode 2', e.call(pm, 2), 0)
	apb = [hz // 2] * 2
	for index, rate in enumerate(apb):
		for request in (0, rate // 2, 0xFFFFFFFF):
			check('shared APB rate', e.call('SystemPeriphClockSet', index, request), rate)
			check('shared APB register writes', e.m.log, [])
	check('low power', e.call(pm, LOWP), 1)
	check('mode get', e.call('SystemPowerModeGet'), LOWP)
	check('AHB divider', e.reg('CFGR') & HPRE, 8 << 4)
	check('core clock', e.call('SystemCoreClockGet'), hz // 2)
	check('wait state', e.reg('ACR') & LATENCY, max(0, -(-(hz // 2) // part.ws_step) - 1))
	for index, rate in enumerate(apb):
		low_rate = min(rate, hz // 2)
		check('APB in low power', e.call('SystemPeriphClockGet', index), low_rate)
		check('shared APB request in low power', e.call('SystemPeriphClockSet', index, low_rate // 2), low_rate)
		check('shared APB register writes in low power', e.m.log, [])
	f_low = e.var('SystemMicroSecLoopCnt')
	check('same mode again', e.call(pm, LOWP), 1)
	check('performance', e.call(pm, PERF), 1)
	check('wait state back', e.reg('ACR') & LATENCY, max(0, -(-hz // part.ws_step) - 1))
	check('AHB divider back', e.reg('CFGR') & HPRE, 0)
	check('core clock back', e.call('SystemCoreClockGet'), hz)
	for index, rate in enumerate(apb):
		check('APB after restore', e.call('SystemPeriphClockGet', index), rate)
	check('delay factor follows the clock', e.var('SystemMicroSecLoopCnt') > f_low, True)
	# A divider set by other code is refused
	e.m.mem[OFF['CFGR']] |= 4 << 4
	check('refused after external divider', e.call(pm, LOWP), 0)
	check('mode kept', e.call('SystemPowerModeGet'), PERF)
	e.m.mem[OFF['CFGR']] &= ~HPRE
	# Out of range
	check('peripheral index', e.call('SystemPeriphClockSet', 2, 1000), 0)
	e.start(OSC_RC, 48000000, OSC_RC, 16000000)
	check('low power at 16 MHz', e.call(pm, LOWP), 1)
	check('8 MHz', e.call('SystemCoreClockGet'), 8000000)
	check('wait state 8 MHz', e.reg('ACR') & LATENCY, 0)
	check('performance at 16 MHz', e.call(pm, PERF), 1)
	check('16 MHz', e.call('SystemCoreClockGet'), 16000000)


def test_hf(e):
	e.start(OSC_RC, 48000000, OSC_RC, 0)
	hz = e.call('SystemCoreClockGet')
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
	check('core clock kept', e.call('SystemCoreClockGet'), hz)


def test_lf_lsi(e):
	e.start(OSC_RC, 48000000, OSC_RC, 0)
	e.quiet()
	m = e.m
	check('LSI off', e.reg('CSR') & LSION, 0)
	check('Enable', e.call('SystemLowFreqClockEnable'), 1)
	check('LSION', bool(e.reg('CSR') & LSION), True)
	t = e.call('SystemLowFreqClockStartTime')
	check('start time', t > 0, True)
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
	m.mem[OFF['CSR']] = LSION | LSIRDY | (6 << 8)
	check('Enable on a running LSI', e.call('SystemLowFreqClockEnable'), 1)
	check('no wait', e.call('SystemLowFreqClockStartTime'), 0)
	e.call('SystemLowFreqClockDisable')
	check('running LSI kept', bool(e.reg('CSR') & LSION), True)
	# Counted on by the RTC (RTCSEL 2 is the LSI): not stopped
	m.mem[OFF['CSR']] = 6 << 8
	m.lsi_cnt = 0
	check('Enable', e.call('SystemLowFreqClockEnable'), 1)
	m.mem[OFF['BDCR']] = RTCEN | (2 << 8)
	e.call('SystemLowFreqClockDisable')
	check('LSI kept for the RTC', bool(e.reg('CSR') & LSION), True)
	# RTC on the LSE does not hold the LSI
	m.mem[OFF['BDCR']] = RTCEN | (1 << 8)
	m.mem[OFF['CSR']] = 6 << 8
	m.lsi_cnt = 0
	e.call('SystemLowFreqClockEnable')
	e.call('SystemLowFreqClockDisable')
	check('LSI stopped, the RTC uses the LSE', e.reg('CSR') & LSION, 0)


def test_lf_lse(e):
	for kind in (OSC_XTAL, OSC_TCXO):
		e.start(OSC_RC, 48000000, kind, 0)
		e.quiet()
		m = e.m
		check('Enable', e.call('SystemLowFreqClockEnable'), 1)
		check('PWR clock', bool(e.reg('APB1ENR1') & PWREN), True)
		check('DBP', bool(e.reg('PWRCR1') & DBP), True)
		check('LSEON', bool(e.reg('BDCR') & LSEON), True)
		check('LSEBYP', bool(e.reg('BDCR') & LSEBYP), kind == OSC_TCXO)
		check('LSI untouched', e.reg('CSR') & LSION, 0)
		check('start time', e.call('SystemLowFreqClockStartTime') > 0, True)
		check('MSI locked to the LSE', bool(e.reg('CR') & MSIPLLEN), True)
		check('second LSE Enable', e.call('SystemLowFreqClockEnable'), 1)
		check('running LSE has no start wait', e.call('SystemLowFreqClockStartTime'), 0)
		e.call('SystemLowFreqClockDisable')
		check('LSE stays on for the first user', bool(e.reg('BDCR') & LSERDY), True)
		e.call('SystemLowFreqClockDisable')
		check('LSE stopped', e.reg('BDCR') & (LSEON | LSEBYP), 0)
		check('MSI lock off', e.reg('CR') & MSIPLLEN, 0)
		# The LSE does not start: Enable fails, the oscillator is stopped, no count is kept
		m.lse_ok = False
		check('LSE failure', e.call('SystemLowFreqClockEnable'), 0)
		check('LSE off after failure', e.reg('BDCR') & (LSEON | LSEBYP), 0)
		m.lse_ok = True
		check('Enable after a failure', e.call('SystemLowFreqClockEnable'), 1)
		e.call('SystemLowFreqClockDisable')
		check('one Disable stops it', e.reg('BDCR') & LSEON, 0)
		# RTC counts on the LSE (RTCSEL 1)
		check('Enable', e.call('SystemLowFreqClockEnable'), 1)
		m.mem[OFF['BDCR']] |= RTCEN | (1 << 8)
		e.call('SystemLowFreqClockDisable')
		check('LSE kept for the RTC', bool(e.reg('BDCR') & LSEON), True)


def test_msi_lock(e):
	# The MSI is locked to the LSE only when the core runs on the MSI
	for core, hz, freq, locked in ((OSC_RC, 48000000, 0, True), (OSC_RC, 4000000, 4000000, True), (OSC_RC, 48000000, 16000000, False),
								   (OSC_XTAL, 8000000, 0, False)):
		e.start(core, hz, OSC_XTAL, freq)
		e.quiet()
		label = f'MSI lock core {core} {hz} {freq}'
		check(label + ' Enable', e.call('SystemLowFreqClockEnable'), 1)
		check(label, bool(e.reg('CR') & MSIPLLEN), locked)
		e.call('SystemLowFreqClockDisable')
		check(label + ' off', e.reg('CR') & MSIPLLEN, 0)
	# The LSE ran before: Enable locks the MSI, Disable leaves both
	e.start(OSC_RC, 48000000, OSC_XTAL, 0)
	e.quiet()
	e.m.mem[OFF['BDCR']] = LSEON | LSERDY
	check('Enable on a running LSE', e.call('SystemLowFreqClockEnable'), 1)
	check('locked', bool(e.reg('CR') & MSIPLLEN), True)
	e.call('SystemLowFreqClockDisable')
	check('LSE kept', bool(e.reg('BDCR') & LSEON), True)
	# The LSI is not a reference
	e.start(OSC_RC, 48000000, OSC_RC, 0)
	e.quiet()
	e.call('SystemLowFreqClockEnable')
	check('LSI: not locked', e.reg('CR') & MSIPLLEN, 0)


def test_sleep(e):
	part = e.part
	for core, hz, freq in ((OSC_RC, 48000000, 0), (OSC_RC, 4000000, 0), (OSC_RC, 48000000, 16000000), (OSC_RC, 48000000, 24000000),
						   (OSC_XTAL, 8000000, 0), (OSC_XTAL, 12000000, 24000000), (OSC_TCXO, 24000000, 0)):
		e.start(core, hz, OSC_RC, freq)
		hz_before = e.call('SystemCoreClockGet')
		cfgr = e.reg('CFGR')
		cr_before = e.reg('CR')
		e.m.mem[OFF['SCR']] = SLEEPONEXIT
		e.call('SystemSleep')
		label = f'sleep core {core} {hz} {freq}'
		check(label + ' reached WFI', e.wfi is not None, True)
		scr, pwr, cr, cf = e.wfi
		check(label + ' SLEEPDEEP and no SLEEPONEXIT at WFI', scr & (SLEEPDEEP | SLEEPONEXIT), SLEEPDEEP)
		check(label + ' Stop 1', pwr & LPMS, 1)
		check(label + ' wake clock', bool(cf & STOPWUCK), (cfgr & SW) == 1)
		check(label + ' LPMS restored', e.reg('PWRCR1') & LPMS, 0)
		check(label + ' SCR restored', e.reg('SCR'), SLEEPONEXIT)
		check(label + ' SW', e.reg('CFGR') & SW, cfgr & SW)
		check(label + ' SWS', e.reg('CFGR') & SWS, cfgr & SWS)
		check(label + ' CR', e.reg('CR') & (MSION | HSION | HSEON | PLLON), cr_before & (MSION | HSION | HSEON | PLLON))
		check(label + ' clock', e.call('SystemCoreClockGet'), hz_before)
		check(label + ' model clock', e.m.hclk(), hz_before)
		check(label + ' wait state', e.reg('ACR') & LATENCY, max(0, -(-hz_before // part.ws_step) - 1))
	# Low power mode before Stop: the divider stays
	e.start(OSC_RC, 48000000, OSC_RC, 0)
	hz = e.call('SystemCoreClockGet')
	e.call('SystemPowerModeSet', LOWP)
	e.call('SystemSleep')
	check('divider after Stop', e.reg('CFGR') & HPRE, 8 << 4)
	check('clock after Stop in low power', e.call('SystemCoreClockGet'), hz // 2)
	# The crystal does not restart: the core runs on the wake up clock
	e.start(OSC_XTAL, 8000000, OSC_RC, 0)
	e.m.hse_ok = False
	e.call('SystemSleep')
	check('MSI after a failed restore', e.reg('CFGR') & SWS, 0)
	check('core clock on the MSI', e.call('SystemCoreClockGet'), e.m.msi_hz())
	check('wait state of the wake up clock', e.reg('ACR') & LATENCY, max(0, -(-e.m.hclk() // part.ws_step) - 1))
	# Sleep with the HSI16 as the clock
	e.start(OSC_RC, 1000000, OSC_RC, 16000000)
	check('HSI clock', (e.reg('CFGR') & SWS) >> 2, 1)
	e.call('SystemSleep')
	wfi = e.wfi
	check('HSI after Stop', e.call('SystemCoreClockGet'), HSI)
	check('wake clock HSI', bool(wfi[3] & STOPWUCK), True)


def test_factors(e):
	if e.part.define in ('STM32L432xx', 'STM32L476xx'):
		for hz, us, ns in ((80000000, 9994965, 26641846), (40000000, 4998230, 13320923)):
			e.start(OSC_RC, 48000000, OSC_RC, hz)
			check('calibration frequency', e.call('SystemCoreClockGet'), hz)
			check('us factor', e.var('SystemMicroSecLoopCnt'), us * 65536 // 1000000)
			check('ns factor', e.var('SystemnsDelayFactor'), ns * 65536 // 1000000000)
		return
	e.start(OSC_RC, 48000000, OSC_RC, 0)
	a = (e.call('SystemCoreClockGet'), e.var('SystemMicroSecLoopCnt'), e.var('SystemnsDelayFactor'))
	e.start(OSC_RC, 48000000, OSC_RC, 16000000)
	b = (e.call('SystemCoreClockGet'), e.var('SystemMicroSecLoopCnt'), e.var('SystemnsDelayFactor'))
	check('us factor ratio', abs(a[1] * b[0] - b[1] * a[0]) <= a[0] + b[0], True)
	check('ns factor ratio', abs(a[2] * b[0] - b[2] * a[0]) <= a[0] + b[0], True)
	check('factors set', a[1] > 0 and a[2] > 0 and b[1] > 0, True)


TESTS = [test_init, test_clock_readback, test_hse_fail, test_boot_state, test_power_mode, test_hf, test_lf_lsi, test_lf_lse, test_msi_lock, test_sleep, test_factors]


def main():
	fail = 0
	with tempfile.TemporaryDirectory() as tmp:
		for part in PARTS:
			flags = [f'-mcpu={part.mcpu}', '-mthumb', '-mfloat-abi=soft', f'-D{part.define}', '-ffunction-sections', '-fdata-sections',
					 '-I' + str(ROOT / 'include'), '-I' + str(ROOT / 'ARM/include'), '-I' + str(ROOT / 'ARM/ST/include'),
					 '-I' + str(ROOT / 'ARM/ST/STM32L4xx/include'), '-I' + str(ROOT / 'ARM/CMSIS/Core/Include')]
			for opt in ('-O0', '-Os'):
				objs = []
				for src in (HERE / 'clock_fw.c', ROOT / 'ARM/ST/STM32L4xx/src/system_stm32l4xx.c'):
					obj = Path(tmp) / (part.name + src.stem + opt + '.o')
					run(['arm-none-eabi-gcc', *flags, opt, '-c', src, '-o', obj])
					objs.append(obj)
				elf = Path(tmp) / (part.name + 'clock' + opt + '.elf')
				run(['arm-none-eabi-gcc', f'-mcpu={part.mcpu}', '-mthumb', '-mfloat-abi=soft', '-nostartfiles', '-T' + str(HERE / 'clock_fw.ld'),
					 '-Wl,--undefined=SystemHFClockGet', *objs, '-specs=nosys.specs', '-lc', '-lgcc', '-o', elf])
				e = Emu(elf, part)
				for t in TESTS:
					try:
						t(e)
					except Fail as x:
						fail += 1
						print(f'{part.name} {opt} {t.__name__}: FAIL {x}')
					except Exception as x:
						fail += 1
						print(f'{part.name} {opt} {t.__name__}: ERROR {type(x).__name__} {x}')
				print(f'{part.name} {opt}: {len(TESTS)} tests run')
	if fail:
		raise SystemExit(1)
	print('STM32L4 system file: PASS. Register model only. Hardware not tested by this script.')


if __name__ == '__main__':
	main()
