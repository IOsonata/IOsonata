#!/usr/bin/env python3
"""Build the STM32H7 system file with clock_fw.c and run it in Unicorn.

Run: python3 tests/stm32h7/run_clock.py

The production system file, ARM/ST/STM32H7xx/src/system_stm32h7xx.c, is built
at -O0 and -Os for the STM32H753 (400 MHz in voltage scale 1, HCLK 200 MHz,
APB 100 MHz). The emulator calls its functions directly against a model of the
RCC (CR, CFGR, D1CFGR, D2CFGR, D3CFGR, PLLCKSELR, PLLCFGR, PLL1DIVR, BDCR, CSR),
the FLASH ACR, the PWR (CR1, CSR1, CR3, CPUCR, D3CR) and the SCB. The model
applies:

- HSI (64 MHz divided by HSIDIV), CSI, HSE when the test says the oscillator
  starts; PLL1 ready when its source is and its settings are legal: input
  divider, input frequency in 1 to 16 MHz, the RGE field that matches the input
  range, N 4 to 512, VCO 192 to 836 MHz (wide) or 150 to 420 MHz (medium) by
  VCOSEL, an even P, output at most 400 MHz. SWS follows SW when the source is
  ready, DIVP1EN set for PLL1.
- PLL registers written only while PLL1 is off, the HSEBYP bit only while the
  HSE is off, an oscillator held while it is the system clock or the PLL source
- LSI and LSE ready after a number of reads of CSR or BDCR, BDCR written only
  with DBP set
- limits after every write: SYSCLK and the CPU clock at most 400 MHz, HCLK at
  most 200 MHz, each APB at most 100 MHz, voltage scale 1 above 200 MHz, flash
  wait states and the WRHIGHFREQ field at least the minimum of HCLK: 0 up to
  70 MHz, 1 up to 140 MHz, 2 above. The minimum is the value expected from the
  reference manual for voltage scale 1 and is not confirmed on silicon: the
  production file sets more wait states, one per 45 MHz.
- Stop at WFI: SLEEPDEEP with PDDS_D1, D2 and D3 clear stops the HSE, PLL1 and
  the CSI (unless CSIKERON), selects the HSI and sets STOPF. An optional
  switch makes the voltage scale fall back to scale 3.

Checks: the clock SystemInit selects for several declared clocks and CoreFreq
values, compared with a search of all the PLL settings by this script; the
registers of the selected clock; a crystal that does not start; the voltage
scale that does not become ready; entry with PLL1 already running; the
peripheral clocks and the power mode, where the APB frequency stays when the
CPU clock and HCLK divide by two; the HF and LF enable and disable counts and
the registers they write; the LF start time; an oscillator the RTC counts on or
that ran before the first enable is not stopped; SystemSleep registers, the wait
states, the SCR restore and the clock restore, also when the crystal does not
restart; the delay factors follow the frequency. Requires arm-none-eabi-gcc,
unicorn and pyelftools. Hardware not tested by this script.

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
HSI = 64000000
CSI = 4000000
HSE_MIN, HSE_MAX = 4000000, 48000000

# RCC CR
HSION, HSIKERON, HSIRDY, HSIDIV, HSIDIVF = 1, 2, 4, 3 << 3, 1 << 5
CSION, CSIRDY, CSIKERON = 1 << 7, 1 << 8, 1 << 9
HSEON, HSERDY, HSEBYP, CSSHSEON, PLLON, PLLRDY = 1 << 16, 1 << 17, 1 << 18, 1 << 19, 1 << 24, 1 << 25
# RCC CFGR
SW, SWS, STOPWUCK, STOPKERWUCK = 7, 7 << 3, 1 << 6, 1 << 7
# D1CFGR, D2CFGR, D3CFGR
HPRE, D1PPRE, D1CPRE, D2PPRE1, D2PPRE2, D3PPRE = 15, 7 << 4, 15 << 8, 7 << 4, 7 << 8, 7 << 4
# PLLCKSELR, PLLCFGR, PLL1DIVR
PLLSRC, DIVM1 = 3, 63 << 4
FRACEN, VCOSEL, RGE, DIVP1EN, DIVQ1EN, DIVR1EN = 1, 2, 3 << 2, 1 << 16, 1 << 17, 1 << 18
N1, P1, Q1, R1 = 0x1FF, 0x7F << 9, 0x7F << 16, 0x7F << 24
LSEON, LSERDY, LSEBYP, RTCSEL, RTCEN = 1, 2, 4, 3 << 8, 1 << 15
LSION, LSIRDY = 1, 2
LATENCY, WRHIGHFREQ = 15, 3 << 4
LPDS, DBP, ACTVOSRDY, VOS, VOSRDY = 1, 1 << 8, 1 << 13, 3 << 14, 1 << 13
PDDS_D1, PDDS_D2, PDDS_D3, STOPF, SBF, CSSF = 1, 2, 4, 1 << 5, 1 << 6, 1 << 9
BYPASS, LDOEN, SCUEN = 1, 2, 4
SLEEPONEXIT, SLEEPDEEP, CCR_IC = 2, 4, 1 << 17
OSC_RC, OSC_XTAL, OSC_TCXO = 0, 1, 2
PERF, LOWP = 0, 1
AHB_SHIFT = [0, 0, 0, 0, 0, 0, 0, 0, 1, 2, 3, 4, 6, 7, 8, 9]
APB_SHIFT = [0, 0, 0, 0, 1, 2, 3, 4]
MAX_HZ = 400000000
HCLK_MAX = 200000000
APB_MAX = 100000000
VOS1 = 3 << 14

# Bit masks in the order of g_ClkTestBit of clock_fw.c
BITS = [
	('HSION', HSION), ('HSIKERON', HSIKERON), ('HSIRDY', HSIRDY), ('HSIDIV', HSIDIV), ('HSIDIVF', HSIDIVF),
	('CSION', CSION), ('CSIRDY', CSIRDY), ('CSIKERON', CSIKERON),
	('HSEON', HSEON), ('HSERDY', HSERDY), ('HSEBYP', HSEBYP), ('CSSHSEON', CSSHSEON), ('PLL1ON', PLLON), ('PLL1RDY', PLLRDY),
	('SW', SW), ('SWS', SWS), ('STOPWUCK', STOPWUCK), ('STOPKERWUCK', STOPKERWUCK),
	('HPRE', HPRE), ('D1PPRE', D1PPRE), ('D1CPRE', D1CPRE), ('D2PPRE1', D2PPRE1), ('D2PPRE2', D2PPRE2), ('D3PPRE', D3PPRE),
	('PLLSRC', PLLSRC), ('DIVM1', DIVM1), ('PLL1FRACEN', FRACEN), ('PLL1VCOSEL', VCOSEL), ('PLL1RGE', RGE),
	('DIVP1EN', DIVP1EN), ('DIVQ1EN', DIVQ1EN), ('DIVR1EN', DIVR1EN),
	('N1', N1), ('P1', P1), ('Q1', Q1), ('R1', R1),
	('LSEON', LSEON), ('LSERDY', LSERDY), ('LSEBYP', LSEBYP), ('RTCSEL', RTCSEL), ('RTCEN', RTCEN), ('LSION', LSION), ('LSIRDY', LSIRDY),
	('LATENCY', LATENCY), ('WRHIGHFREQ', WRHIGHFREQ),
	('LPDS', LPDS), ('DBP', DBP), ('ACTVOSRDY', ACTVOSRDY), ('VOS', VOS), ('VOSRDY', VOSRDY),
	('PDDS_D1', PDDS_D1), ('PDDS_D2', PDDS_D2), ('PDDS_D3', PDDS_D3), ('STOPF', STOPF), ('SBF', SBF), ('CSSF', CSSF),
	('BYPASS', BYPASS), ('LDOEN', LDOEN), ('SCUEN', SCUEN),
	('SLEEPONEXIT', SLEEPONEXIT), ('SLEEPDEEP', SLEEPDEEP), ('CCR_IC', CCR_IC), ('unused', 0),
]

NAMES = ['CR', 'CFGR', 'D1CFGR', 'D2CFGR', 'D3CFGR', 'PLLCKSELR', 'PLLCFGR', 'PLL1DIVR', 'PLL1FRACR', 'CIER', 'BDCR', 'CSR',
		 'ACR', 'PWRCR1', 'PWRCSR1', 'PWRCR3', 'CPUCR', 'D3CR', 'SCR']
OFF = {'CR': 0x58024400, 'CFGR': 0x58024410, 'D1CFGR': 0x58024418, 'D2CFGR': 0x5802441C, 'D3CFGR': 0x58024420,
       'PLLCKSELR': 0x58024428, 'PLLCFGR': 0x5802442C, 'PLL1DIVR': 0x58024430, 'PLL1FRACR': 0x58024434, 'CIER': 0x58024460,
       'BDCR': 0x58024470, 'CSR': 0x58024474, 'ACR': 0x52002000, 'PWRCR1': 0x58024800, 'PWRCSR1': 0x58024804,
       'PWRCR3': 0x5802480C, 'CPUCR': 0x58024810, 'D3CR': 0x58024818, 'SCR': SCS + 0xD10}
CCR = SCS + 0xD14

PART_NAME, PART_DEFINE, PART_MCPU = 'STM32H753', 'STM32H753xx', 'cortex-m7'


class Fail(Exception):
	pass


def run(cmd):
	p = subprocess.run(cmd, capture_output=True, text=True)
	if p.returncode:
		raise RuntimeError(' '.join(map(str, cmd)) + '\n' + p.stdout + p.stderr)


def check(what, got, exp):
	if got != exp:
		raise Fail(f'{what}: {got}, expected {exp}')


def min_ws(hz):
	"""Least flash wait states of a HCLK in voltage scale 1 expected from the reference manual."""
	return 0 if hz <= 70000000 else (1 if hz <= 140000000 else 2)


def min_wr(hz):
	return min_ws(hz)


def prod_ws(hz):
	"""Wait states of the production file: one per 45 MHz, at most 4."""
	return min(4, max(0, -(-hz // 45000000) - 1))


def pll_range(hz):
	"""RGE field of a PLL input frequency."""
	return 0 if hz <= 2000000 else (1 if hz <= 4000000 else (2 if hz <= 8000000 else 3))


class Model:
	def __init__(self):
		self.hse_hz = 8000000
		self.hse_ok = True
		self.lse_ok = True
		self.vos_ok = True
		self.vos_loss = False
		self.lsi_reads = 3
		self.lse_reads = 5
		self.reset()

	def reset(self):
		self.mem = {a: 0 for a in OFF.values() if a}
		self.mem[OFF['CR']] = HSION | HSIRDY | HSIDIVF
		self.mem[OFF['PLLCKSELR']] = 0x02020200
		self.mem[OFF['PLLCFGR']] = 0x01FF0000
		self.mem[OFF['PLL1DIVR']] = 0x01010280
		self.mem[OFF['ACR']] = 0x37
		self.mem[OFF['PWRCR3']] = LDOEN | SCUEN
		self.mem[OFF['D3CR']] = (1 << 14) | VOSRDY
		self.log = []
		self.lsi_cnt = 0
		self.lse_cnt = 0

	def hsi_hz(self):
		return HSI >> ((self.mem[OFF['CR']] & HSIDIV) >> 3)

	def pll_cfg(self):
		ck = self.mem[OFF['PLLCKSELR']]
		src = {0: self.hsi_hz(), 1: CSI, 2: self.hse_hz}.get(ck & PLLSRC, 0)
		m = (ck & DIVM1) >> 4
		dv = self.mem[OFF['PLL1DIVR']]
		n = (dv & N1) + 1
		p = ((dv & P1) >> 9) + 1
		return src, m, n, p

	def pll_out(self):
		src, m, n, p = self.pll_cfg()
		if m == 0:
			return 0
		return (src * n // m) // p

	def sysclk(self, sws=None):
		cfgr = self.mem[OFF['CFGR']]
		sws = (cfgr & SWS) >> 3 if sws is None else sws
		if sws == 0:
			return self.hsi_hz()
		if sws == 1:
			return CSI
		if sws == 2:
			return self.hse_hz
		return self.pll_out()

	def core(self):
		return self.sysclk() >> AHB_SHIFT[(self.mem[OFF['D1CFGR']] & D1CPRE) >> 8]

	def hclk(self):
		return self.core() >> AHB_SHIFT[self.mem[OFF['D1CFGR']] & HPRE]

	def apb(self):
		h = self.hclk()
		d1, d2, d3 = self.mem[OFF['D1CFGR']], self.mem[OFF['D2CFGR']], self.mem[OFF['D3CFGR']]
		return [h >> APB_SHIFT[(d2 & D2PPRE1) >> 4], h >> APB_SHIFT[(d2 & D2PPRE2) >> 8],
				h >> APB_SHIFT[(d1 & D1PPRE) >> 4], h >> APB_SHIFT[(d3 & D3PPRE) >> 4]]

	def ok_limits(self):
		sysclk = self.sysclk()
		hz = self.hclk()
		acr = self.mem[OFF['ACR']]
		if sysclk > MAX_HZ or self.core() > MAX_HZ:
			raise Fail(f'SYSCLK {sysclk} Hz above the limit')
		if hz > HCLK_MAX:
			raise Fail(f'HCLK {hz} Hz above the limit')
		for i, a in enumerate(self.apb()):
			if a > APB_MAX:
				raise Fail(f'APB {i} at {a} Hz above the limit')
		if (acr & LATENCY) < min_ws(hz):
			raise Fail(f'HCLK {hz} Hz with {acr & LATENCY} flash wait states, {min_ws(hz)} needed')
		if ((acr & WRHIGHFREQ) >> 4) < min_wr(hz):
			raise Fail(f'HCLK {hz} Hz with WRHIGHFREQ {(acr & WRHIGHFREQ) >> 4}, {min_wr(hz)} needed')
		if sysclk > 200000000 and (self.mem[OFF['D3CR']] & VOS) != VOS1:
			raise Fail(f'SYSCLK {sysclk} Hz without voltage scale 1')

	def check_pll(self):
		src, m, n, p = self.pll_cfg()
		pc = self.mem[OFF['PLLCFGR']]
		if src == 0:
			raise Fail('PLL1 on without a source')
		if m == 0:
			raise Fail('DIVM1 is 0')
		pin = src / m
		if pin < 1000000 or pin > 16000000:
			raise Fail(f'PLL1 input {pin} Hz out of range')
		if (pc & RGE) >> 2 != pll_range(pin):
			raise Fail(f'PLL1RGE {(pc & RGE) >> 2} for an input of {pin} Hz')
		if not 4 <= n <= 512:
			raise Fail(f'DIVN1 {n} out of range')
		if p % 2:
			raise Fail(f'DIVP1 {p} is odd')
		vco = src * n / m
		lo, hi = (150000000, 420000000) if pc & VCOSEL else (192000000, 836000000)
		if vco < lo or vco > hi:
			raise Fail(f'VCO {vco} Hz out of range for VCOSEL {1 if pc & VCOSEL else 0}')
		if vco / p > MAX_HZ:
			raise Fail(f'PLL1P {vco / p} Hz above the limit')
		if pc & FRACEN:
			raise Fail('fractional mode on')

	def settle(self):
		cr = self.mem[OFF['CR']]
		cfgr = self.mem[OFF['CFGR']]
		pc = self.mem[OFF['PLLCFGR']]
		ck = self.mem[OFF['PLLCKSELR']]
		cr = (cr & ~HSIRDY) | (HSIRDY if cr & HSION else 0)
		cr = (cr & ~CSIRDY) | (CSIRDY if cr & CSION else 0)
		cr = (cr & ~HSERDY) | (HSERDY if cr & HSEON and self.hse_ok else 0)
		cr |= HSIDIVF
		src_ok = {0: cr & HSIRDY, 1: cr & CSIRDY, 2: cr & HSERDY}.get(ck & PLLSRC, 0)
		if cr & PLLON and not cr & PLLRDY:
			self.mem[OFF['CR']] = cr
			self.check_pll()
		cr = (cr & ~PLLRDY) | (PLLRDY if cr & PLLON and src_ok else 0)
		self.mem[OFF['CR']] = cr
		sw = cfgr & SW
		ready = {0: cr & HSIRDY, 1: cr & CSIRDY, 2: cr & HSERDY, 3: cr & PLLRDY and pc & DIVP1EN}.get(sw, 0)
		if ready and (cfgr & SWS) >> 3 != sw:
			cfgr = (cfgr & ~SWS) | (sw << 3)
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
		if a == OFF['PWRCSR1']:
			return ACTVOSRDY if self.vos_ok else 0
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
		ck = self.mem[OFF['PLLCKSELR']]
		sws = (cfgr & SWS) >> 3
		pll_src = ck & PLLSRC
		if a == OFF['CR']:
			ro = HSIRDY | CSIRDY | HSERDY | PLLRDY | HSIDIVF
			value = (value & ~ro) | (old & ro)
			if old & HSION and not value & HSION and (sws == 0 or (old & PLLON and pll_src == 0)):
				value |= HSION
			if old & CSION and not value & CSION and (sws == 1 or (old & PLLON and pll_src == 1)):
				value |= CSION
			if old & HSEON and not value & HSEON and (sws == 2 or (old & PLLON and pll_src == 2)):
				value |= HSEON
			if old & HSEON and (value & HSEBYP) != (old & HSEBYP):
				value = (value & ~HSEBYP) | (old & HSEBYP)
			if old & PLLON and not value & PLLON and sws == 3:
				value |= PLLON
		elif a == OFF['CFGR']:
			value = (value & ~SWS) | (old & SWS)
		elif a in (OFF['PLLCKSELR'], OFF['PLLCFGR'], OFF['PLL1DIVR'], OFF['PLL1FRACR']):
			if cr & (PLLON | PLLRDY) and value != old:
				raise Fail('PLL1 register written with PLL1 on')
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
		elif a == OFF['PWRCR3']:
			value = (value & ~SCUEN) | (old & SCUEN)
		elif a == OFF['CPUCR']:
			if value & CSSF:
				value &= ~(CSSF | STOPF | SBF)
			else:
				value = (value & ~(STOPF | SBF)) | (old & (STOPF | SBF))
		elif a == OFF['D3CR']:
			value |= VOSRDY
		elif a == OFF['PWRCSR1']:
			return
		self.mem[a] = value & 0xFFFFFFFF
		if a in (OFF['CR'], OFF['CFGR'], OFF['D1CFGR'], OFF['D2CFGR'], OFF['D3CFGR'], OFF['PLLCFGR'], OFF['PLLCKSELR'],
				 OFF['PLL1DIVR'], OFF['ACR'], OFF['D3CR']):
			self.settle()


class Emu:
	def __init__(self, path):
		self.uc = uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
		uc.ctl_set_cpu_model(arm_const.UC_CPU_ARM_CORTEX_M7)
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
		check('address count', len(got), len(NAMES))
		for n, g in zip(NAMES, got):
			check('address of ' + n, g, OFF[n])
		ta, sz = self.sym['g_ClkTestBit']
		got = struct.unpack(f'<{sz // 4}I', bytes(uc.mem_read(ta, sz)))
		check('bit count', len(got), len(BITS))
		for (n, v), g in zip(BITS, got):
			check('bit mask ' + n, g, v)
		self.m = Model()
		uc.mmio_map(0x52002000, 0x1000, self.m.read, 0x52002000, self.m.write, 0x52002000)
		uc.mmio_map(0x58024000, 0x1000, self.m.read, 0x58024000, self.m.write, 0x58024000)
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
		cpu = m.mem[OFF['CPUCR']]
		self.wfi = (scr, pwr, cpu, m.mem[OFF['CR']], m.mem[OFF['CFGR']], m.mem[OFF['ACR']])
		if scr & SLEEPDEEP:
			if cpu & (PDDS_D1 | PDDS_D2 | PDDS_D3):
				raise Fail('Standby requested')
			# Stop: the HSE, PLL1 and the CSI stop, the HSI is the system clock
			cr = m.mem[OFF['CR']]
			keep = cr & CSIKERON and cr & CSION
			cr &= ~(HSEON | HSERDY | PLLON | PLLRDY | CSION | CSIRDY)
			if keep:
				cr |= CSION | CSIRDY
			m.mem[OFF['CR']] = cr | HSION | HSIRDY
			m.mem[OFF['CFGR']] = m.mem[OFF['CFGR']] & ~(SW | SWS)
			m.mem[OFF['CPUCR']] = cpu | STOPF
			if m.vos_loss:
				m.mem[OFF['D3CR']] = (1 << 14) | VOSRDY
			m.ok_limits()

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
		self.m.vos_ok = True
		self.m.vos_loss = False
		self.m.hse_hz = hz if core != OSC_RC and HSE_MIN <= hz <= HSE_MAX else 8000000
		self.m.hse_ok = hse_ok
		self.uc.mem_write(CCR, bytes(4))
		self.m.mem[CCR] = 0
		self.call('ClkTestOsc', core, hz, low, freq)
		self.call('SystemInit')


_cache = {}


def candidates(name, f, idx):
	"""Best rank of every clock a source gives, by frequency: direct, then
	through PLL1 with every input divider, multiplier and output divider."""
	key = (name, f)
	if key in _cache:
		return _cache[key]
	best = {}

	def add(hz, pll):
		if hz > MAX_HZ or hz == 0:
			return
		rank = (name == 'HSE', not pll, idx)
		if hz not in best or rank > best[hz][0]:
			best[hz] = (rank, name, pll)
	add(f, False)
	for m in range(1, 64):
		if not 1000000 * m <= f <= 16000000 * m:
			continue
		for n in range(4, 513):
			vco = f * n // m
			if vco < 150000000 or vco > 836000000:
				continue
			for p in range(2, 129, 2):
				add(vco // p, True)
	_cache[key] = best
	return best


def plan(target, hse):
	"""The closest legal clock to target by a search of every setting: the
	HSE when hse is its frequency, the HSI and the CSI otherwise, direct or
	through PLL1. Returns (Hz, source, pll). Below every clock: the slowest."""
	if target == 0 or target > MAX_HZ:
		target = MAX_HZ
	allc = {}
	# The rank of a source: the HSE, then the HSI, then the CSI
	srcs = [('HSE', hse, 2)] if hse else [('HSI', HSI, 1), ('CSI', CSI, 0)]
	for name, f, idx in srcs:
		for hz, v in candidates(name, f, idx).items():
			if hz not in allc or v[0] > allc[hz][0]:
				allc[hz] = v
	hz = min(allc, key=lambda hz: (abs(hz - target), hz))
	return hz, allc[hz][1], allc[hz][2]


def expected(core, hz, freq, hse_ok=True):
	hse_usable = core != OSC_RC and HSE_MIN <= hz <= HSE_MAX
	if hse_usable and hse_ok:
		return plan(freq, hz)
	return plan(freq, 0)


def hpre_of(hz):
	return 8 if hz > HCLK_MAX else 0


def verify_clock(e, p, core, label, hsi_kept=False):
	hz, src, pll = p
	cfgr = e.reg('CFGR')
	cr = e.reg('CR')
	hclk = hz >> AHB_SHIFT[hpre_of(hz)]
	check(label + ' SWS', (cfgr & SWS) >> 3, 3 if pll else {'HSI': 0, 'CSI': 1, 'HSE': 2}[src])
	if pll:
		ck = e.reg('PLLCKSELR')
		pc = e.reg('PLLCFGR')
		check(label + ' PLLSRC', ck & PLLSRC, {'HSI': 0, 'CSI': 1, 'HSE': 2}[src])
		check(label + ' DIVP1EN', bool(pc & DIVP1EN), True)
		check(label + ' DIVQ1EN DIVR1EN', pc & (DIVQ1EN | DIVR1EN), 0)
		check(label + ' FRACEN', pc & FRACEN, 0)
		check(label + ' PLL1FRACR', e.reg('PLL1FRACR'), 0)
	check(label + ' PLL1ON', bool(cr & PLLON), pll)
	check(label + ' HSEON', bool(cr & HSEON), src == 'HSE')
	check(label + ' CSION', bool(cr & CSION), src == 'CSI')
	check(label + ' HSION', bool(cr & HSION), src == 'HSI' or hsi_kept)
	check(label + ' HSIDIV', cr & HSIDIV, 0)
	check(label + ' bypass', bool(cr & HSEBYP), core == OSC_TCXO and src == 'HSE')
	check(label + ' CSSHSEON', cr & CSSHSEON, 0)
	check(label + ' HPRE', e.reg('D1CFGR') & HPRE, hpre_of(hz))
	check(label + ' D1CPRE', e.reg('D1CFGR') & D1CPRE, 0)
	check(label + ' D1PPRE', (e.reg('D1CFGR') & D1PPRE) >> 4, 4)
	check(label + ' D2PPRE1', (e.reg('D2CFGR') & D2PPRE1) >> 4, 4)
	check(label + ' D2PPRE2', (e.reg('D2CFGR') & D2PPRE2) >> 8, 4)
	check(label + ' D3PPRE', (e.reg('D3CFGR') & D3PPRE) >> 4, 4)
	check(label + ' sysclk model', e.m.sysclk(), hz)
	check(label + ' HCLK model', e.m.hclk(), hclk)
	check(label + ' SystemCoreClockGet', e.call('SystemCoreClockGet'), hz)
	check(label + ' SystemHFClockGet', e.call('SystemHFClockGet'), hclk)
	check(label + ' voltage scale', e.reg('D3CR') & VOS, VOS1)
	check(label + ' wait state', e.reg('ACR') & LATENCY, prod_ws(hclk))
	check(label + ' WRHIGHFREQ', (e.reg('ACR') & WRHIGHFREQ) >> 4, min_wr(hclk))
	check(label + ' LDO', e.reg('PWRCR3') & (LDOEN | BYPASS), LDOEN)
	check(label + ' I-cache', bool(e.m.mem[CCR] & CCR_IC), True)


def cases():
	t = [0, MAX_HZ, 300000000, 200000000, 100000000, 64000000, 48000000, 32000000, 16000000, 4000000, 1000000, 1000]
	rc = [(OSC_RC, 64000000, f) for f in t] + [(OSC_RC, 0, 0), (OSC_RC, 48000000, 0)]
	xt = []
	for hz in (8000000, 12000000, 16000000, 24000000, 25000000, 32000000, 48000000, 4000000, 40000000):
		xt += [(OSC_XTAL, hz, f) for f in (0, 100000000, 250000000, 10000000)]
	xt += [(OSC_TCXO, 26000000, 0), (OSC_TCXO, 24000000, 0), (OSC_TCXO, 32000000, 48000000), (OSC_XTAL, 3000000, 0),
		   (OSC_XTAL, 60000000, 0), (OSC_XTAL, 8000000, 1000), (OSC_XTAL, 25000000, 400000000), (OSC_XTAL, 25000000, 200000000)]
	return rc + xt


def test_init(e):
	for core, hz, freq in cases():
		e.start(core, hz, OSC_RC, freq)
		label = f'core {core} {hz} Hz CoreFreq {freq}'
		p = expected(core, hz, freq)
		verify_clock(e, p, core, label)
		hclk = p[0] >> AHB_SHIFT[hpre_of(p[0])]
		check(label + ' SystemPowerModeGet', e.call('SystemPowerModeGet'), PERF)
		for i in range(4):
			check(label + f' peripheral {i}', e.call('SystemPeriphClockGet', i), hclk // 2)
		check(label + ' peripheral 4', e.call('SystemPeriphClockGet', 4), 0)


def test_default(e):
	# Default declaration, the HSI: 400 MHz is 64 / 4 x 50 / 2, no CSI
	e.start(OSC_RC, 64000000, OSC_RC, 0)
	check('default PLLSRC', e.reg('PLLCKSELR') & PLLSRC, 0)
	check('default DIVM1', (e.reg('PLLCKSELR') & DIVM1) >> 4, 4)
	check('default N', (e.reg('PLL1DIVR') & N1) + 1, 50)
	check('default P', ((e.reg('PLL1DIVR') & P1) >> 9) + 1, 2)
	check('default RGE', (e.reg('PLLCFGR') & RGE) >> 2, 3)
	check('default VCOSEL', e.reg('PLLCFGR') & VCOSEL, 0)
	check('default CSI off', e.reg('CR') & CSION, 0)
	# A crystal of 25 MHz at 400 MHz: 25 / 5 x 160 / 2
	e.start(OSC_XTAL, 25000000, OSC_RC, 0)
	check('25 MHz crystal', e.call('SystemCoreClockGet'), 400000000)
	check('25 MHz crystal HSE', bool(e.reg('CR') & HSEON), True)
	check('25 MHz crystal HSI off', e.reg('CR') & HSION, 0)


def test_hse_fail(e):
	for core in (OSC_XTAL, OSC_TCXO):
		for freq in (0, 100000000, 10000000):
			e.start(core, 8000000, OSC_RC, freq, hse_ok=False)
			p = expected(core, 8000000, freq, hse_ok=False)
			verify_clock(e, p, core, f'crystal not started core {core} {freq}')
			check('HSEON cleared', e.reg('CR') & (HSEON | HSEBYP), 0)


def test_supply(e):
	# The voltage scale does not become ready: the core stays on the HSI
	e.m.reset()
	e.m.vos_ok = False
	e.m.hse_hz = 8000000
	e.call('ClkTestOsc', OSC_XTAL, 8000000, OSC_RC, 0)
	e.call('SystemInit')
	check('HSI after a voltage scale failure', (e.reg('CFGR') & SWS) >> 3, 0)
	check('core clock', e.call('SystemCoreClockGet'), HSI)
	check('HCLK', e.call('SystemHFClockGet'), HSI)
	check('PLL1 off', e.reg('CR') & (PLLON | HSEON), 0)
	check('wait state', e.reg('ACR') & LATENCY, prod_ws(HSI))
	# Supply configuration locked: the register is left as it is
	e.start(OSC_RC, 64000000, OSC_RC, 0)
	e.m.mem[OFF['PWRCR3']] = BYPASS
	e.call('SystemInit')
	check('CR3 untouched', e.reg('PWRCR3'), BYPASS)
	e.m.mem[OFF['PWRCR3']] = BYPASS | SCUEN
	e.call('SystemInit')
	check('LDO selected', e.reg('PWRCR3') & (BYPASS | LDOEN), LDOEN)


def test_boot_state(e):
	# Entry with PLL1 running as the system clock, as left by a bootloader or
	# by an earlier call: HSE 8 MHz, M 2, N 100, P 2 gives 200 MHz, P 1 not
	# allowed so N 200 P 2 gives 400 MHz with HCLK at half
	m = e.m
	for core, hz, freq, n, hpre in ((OSC_RC, 64000000, 0, 100, 0), (OSC_XTAL, 8000000, 100000000, 100, 0),
									(OSC_RC, 64000000, 0, 200, 8), (OSC_XTAL, 8000000, 0, 200, 8),
									(OSC_RC, 64000000, 200000000, 200, 8)):
		e.start(OSC_RC, 0, OSC_RC, 0)
		m.mem[OFF['D3CR']] = VOS1 | VOSRDY
		m.mem[OFF['PLLCKSELR']] = 2 | (2 << 4)
		m.mem[OFF['PLL1DIVR']] = (n - 1) | (1 << 9) | (1 << 16) | (1 << 24)
		m.mem[OFF['PLLCFGR']] = (1 << 2) | DIVP1EN
		m.mem[OFF['CR']] |= HSEON | HSERDY | PLLON | PLLRDY
		m.mem[OFF['D1CFGR']] = hpre | (4 << 4)
		m.mem[OFF['D2CFGR']] = (4 << 4) | (4 << 8)
		m.mem[OFF['D3CFGR']] = 4 << 4
		m.mem[OFF['ACR']] = 4 | (2 << 4)
		m.mem[OFF['CFGR']] = 3 | (3 << 3)
		m.hse_hz = 8000000
		e.call('ClkTestOsc', core, hz, OSC_RC, freq)
		e.call('SystemInit')
		p = expected(core, hz, freq)
		verify_clock(e, p, core, f'boot state {core} {hz} {freq} N {n}')
	# The CSI as the system clock, the HSI divided, with the HSI kernel request set
	e.start(OSC_RC, 0, OSC_RC, 0)
	m.mem[OFF['CR']] = (m.mem[OFF['CR']] & ~HSIDIV) | (2 << 3) | CSION | CSIRDY | HSIKERON
	m.mem[OFF['CFGR']] = 1 | (1 << 3)
	e.call('ClkTestOsc', OSC_XTAL, 8000000, OSC_RC, 0)
	e.call('SystemInit')
	verify_clock(e, expected(OSC_XTAL, 8000000, 0), OSC_XTAL, 'boot on the CSI', hsi_kept=True)
	check('HSIKERON kept', bool(e.reg('CR') & HSIKERON), True)


def check_delay_rates(e, us_loops, ns_loops):
	check('usDelay factor', e.var('SystemMicroSecLoopCnt'), (us_loops << 16) // 1000000)
	check('nsDelay factor', e.var('SystemnsDelayFactor'), (ns_loops << 16) // 1000000000)


def test_power_mode(e):
	pm = 'SystemPowerModeSet'
	e.start(OSC_XTAL, 8000000, OSC_RC, 0)
	hz = e.call('SystemCoreClockGet')
	hclk = e.call('SystemHFClockGet')
	check('400 MHz', hz, 400000000)
	check_delay_rates(e, 114134446, 398284913)
	check('200 MHz', hclk, 200000000)
	check('same mode', e.call(pm, PERF), 1)
	check('log of the same mode', e.m.log, [])
	check('refuse a mode', e.call(pm, 7), 0)
	check('refuse a mode 2', e.call(pm, 2), 0)
	apb = [hclk // 2] * 4
	for index, rate in enumerate(apb):
		for request in (0, rate // 2, 0xFFFFFFFF):
			check('shared APB rate', e.call('SystemPeriphClockSet', index, request), rate)
			check('shared APB register writes', e.m.log, [])
	check('low power', e.call(pm, LOWP), 1)
	check('mode get', e.call('SystemPowerModeGet'), LOWP)
	check('core divider', e.reg('D1CFGR') & D1CPRE, 8 << 8)
	check('HCLK divider kept', e.reg('D1CFGR') & HPRE, 8)
	check('core clock', e.call('SystemCoreClockGet'), hz // 2)
	check('HCLK', e.call('SystemHFClockGet'), hclk // 2)
	check('wait state', e.reg('ACR') & LATENCY, prod_ws(hclk // 2))
	check('WRHIGHFREQ', (e.reg('ACR') & WRHIGHFREQ) >> 4, min_wr(hclk // 2))
	for index, rate in enumerate(apb):
		low_rate = min(rate, hclk // 2)
		check('APB in low power', e.call('SystemPeriphClockGet', index), low_rate)
		check('shared APB request in low power', e.call('SystemPeriphClockSet', index, low_rate // 2), low_rate)
		check('shared APB register writes in low power', e.m.log, [])
	check_delay_rates(e, 57067215, 199432374)
	check('same mode again', e.call(pm, LOWP), 1)
	check('performance', e.call(pm, PERF), 1)
	check('wait state back', e.reg('ACR') & LATENCY, prod_ws(hclk))
	check('core divider back', e.reg('D1CFGR') & D1CPRE, 0)
	check('core clock back', e.call('SystemCoreClockGet'), hz)
	check('HCLK back', e.call('SystemHFClockGet'), hclk)
	for index, rate in enumerate(apb):
		check('APB after restore', e.call('SystemPeriphClockGet', index), rate)
	check_delay_rates(e, 114134446, 398284913)
	# A divider set by other code is refused
	e.m.mem[OFF['D1CFGR']] = (e.m.mem[OFF['D1CFGR']] & ~HPRE) | 9
	check('refused after external divider', e.call(pm, LOWP), 0)
	check('mode kept', e.call('SystemPowerModeGet'), PERF)
	e.m.mem[OFF['D1CFGR']] = (e.m.mem[OFF['D1CFGR']] & ~HPRE) | 8
	# Out of range
	check('peripheral index', e.call('SystemPeriphClockSet', 4, 1000), 0)
	check('peripheral get index', e.call('SystemPeriphClockGet', 7), 0)
	e.start(OSC_RC, 64000000, OSC_RC, 64000000)
	check('64 MHz', e.call('SystemCoreClockGet'), 64000000)
	check('low power at 64 MHz', e.call(pm, LOWP), 1)
	check('32 MHz', e.call('SystemCoreClockGet'), 32000000)
	check('HCLK 32 MHz', e.call('SystemHFClockGet'), 32000000)
	check('wait state 32 MHz', e.reg('ACR') & LATENCY, 0)
	check('performance at 64 MHz', e.call(pm, PERF), 1)
	check('64 MHz again', e.call('SystemCoreClockGet'), 64000000)
	# A new SystemInit leaves the performance mode
	e.start(OSC_XTAL, 8000000, OSC_RC, 0)
	e.call(pm, LOWP)
	e.call('SystemInit')
	check('SystemInit leaves low power', e.call('SystemPowerModeGet'), PERF)
	check('SystemInit core divider', e.reg('D1CFGR') & D1CPRE, 0)
	check('SystemInit clock', e.call('SystemCoreClockGet'), 400000000)
	check('low power after SystemInit', e.call(pm, LOWP), 1)


def test_hf(e):
	e.start(OSC_RC, 64000000, OSC_RC, 0)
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
	e.start(OSC_RC, 64000000, OSC_RC, 0)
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
	check('second Enable on the running LSI has no wait', e.call('SystemLowFreqClockStartTime'), 0)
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
	# Counted on by the RTC (RTCSEL 2 is the LSI): not stopped
	m.mem[OFF['CSR']] = 0
	m.lsi_cnt = 0
	check('Enable', e.call('SystemLowFreqClockEnable'), 1)
	m.mem[OFF['BDCR']] = RTCEN | (2 << 8)
	e.call('SystemLowFreqClockDisable')
	check('LSI kept for the RTC', bool(e.reg('CSR') & LSION), True)
	# RTC on the LSE does not hold the LSI
	m.mem[OFF['BDCR']] = RTCEN | (1 << 8)
	m.mem[OFF['CSR']] = 0
	m.lsi_cnt = 0
	e.call('SystemLowFreqClockEnable')
	e.call('SystemLowFreqClockDisable')
	check('LSI stopped, the RTC uses the LSE', e.reg('CSR') & LSION, 0)


def test_lf_lse(e):
	for kind in (OSC_XTAL, OSC_TCXO):
		e.start(OSC_RC, 64000000, kind, 0)
		e.quiet()
		m = e.m
		check('Enable', e.call('SystemLowFreqClockEnable'), 1)
		check('DBP', bool(e.reg('PWRCR1') & DBP), True)
		check('LSEON', bool(e.reg('BDCR') & LSEON), True)
		check('LSEBYP', bool(e.reg('BDCR') & LSEBYP), kind == OSC_TCXO)
		check('LSI untouched', e.reg('CSR') & LSION, 0)
		check('start time', e.call('SystemLowFreqClockStartTime') > 0, True)
		check('second LSE Enable', e.call('SystemLowFreqClockEnable'), 1)
		check('running LSE has no wait', e.call('SystemLowFreqClockStartTime'), 0)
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
		# RTC counts on the LSE (RTCSEL 1)
		check('Enable', e.call('SystemLowFreqClockEnable'), 1)
		m.mem[OFF['BDCR']] |= RTCEN | (1 << 8)
		e.call('SystemLowFreqClockDisable')
		check('LSE kept for the RTC', bool(e.reg('BDCR') & LSEON), True)


def test_sleep(e):
	for core, hz, freq in ((OSC_RC, 64000000, 0), (OSC_RC, 64000000, 4000000), (OSC_RC, 64000000, 64000000), (OSC_RC, 64000000, 100000000),
						   (OSC_XTAL, 8000000, 0), (OSC_XTAL, 12000000, 24000000), (OSC_TCXO, 24000000, 0), (OSC_XTAL, 25000000, 200000000),
						   (OSC_XTAL, 24000000, 48000000)):
		for loss in (False, True):
			e.start(core, hz, OSC_RC, freq)
			e.m.vos_loss = loss
			hz_before = e.call('SystemCoreClockGet')
			hclk_before = e.call('SystemHFClockGet')
			cfgr = e.reg('CFGR')
			cr_before = e.reg('CR')
			e.m.mem[OFF['SCR']] = SLEEPONEXIT
			e.call('SystemSleep')
			label = f'sleep core {core} {hz} {freq} vos loss {loss}'
			check(label + ' reached WFI', e.wfi is not None, True)
			scr, pwr, cpu, cr, cf, acr = e.wfi
			check(label + ' SLEEPDEEP and no SLEEPONEXIT at WFI', scr & (SLEEPDEEP | SLEEPONEXIT), SLEEPDEEP)
			check(label + ' LPDS', pwr & LPDS, LPDS)
			check(label + ' no Standby', cpu & (PDDS_D1 | PDDS_D2 | PDDS_D3), 0)
			check(label + ' wake on the HSI', cf & (STOPWUCK | STOPKERWUCK), 0)
			check(label + ' wait states cover the wake clock', (acr & LATENCY) >= min_ws(HSI >> AHB_SHIFT[hpre_of(HSI)]), True)
			check(label + ' wait states cover the clock', (acr & LATENCY) >= prod_ws(hclk_before), True)
			check(label + ' LPDS restored', e.reg('PWRCR1') & LPDS, 0)
			check(label + ' flags cleared', e.reg('CPUCR') & (STOPF | SBF), 0)
			check(label + ' SCR restored', e.reg('SCR'), SLEEPONEXIT)
			check(label + ' SW', e.reg('CFGR') & SW, cfgr & SW)
			check(label + ' SWS', e.reg('CFGR') & SWS, cfgr & SWS)
			check(label + ' CR', e.reg('CR') & (HSION | CSION | HSEON | PLLON), cr_before & (HSION | CSION | HSEON | PLLON))
			check(label + ' voltage scale', e.reg('D3CR') & VOS, VOS1)
			check(label + ' clock', e.call('SystemCoreClockGet'), hz_before)
			check(label + ' HCLK', e.call('SystemHFClockGet'), hclk_before)
			check(label + ' model clock', e.m.hclk(), hclk_before)
			check(label + ' wait state', e.reg('ACR') & LATENCY, prod_ws(hclk_before))
	# The HSI was running next to the HSE: it stays
	e.start(OSC_XTAL, 8000000, OSC_RC, 0)
	e.m.mem[OFF['CR']] |= HSION | HSIRDY
	e.call('SystemSleep')
	check('HSI kept on', bool(e.reg('CR') & HSION), True)
	# The HSI kernel request keeps the HSI on after Stop
	e.start(OSC_XTAL, 8000000, OSC_RC, 0)
	e.m.mem[OFF['CR']] |= HSIKERON
	e.call('SystemSleep')
	check('HSI stopped after Stop but for the kernel request', bool(e.reg('CR') & HSIKERON), True)
	# The HSI stops after the wake up when it was off before
	e.start(OSC_XTAL, 8000000, OSC_RC, 0)
	check('HSI off before Stop', e.reg('CR') & HSION, 0)
	e.call('SystemSleep')
	check('HSI off after Stop', e.reg('CR') & HSION, 0)
	# Low power mode before Stop: the divider stays
	e.start(OSC_XTAL, 8000000, OSC_RC, 0)
	hz = e.call('SystemCoreClockGet')
	e.call('SystemPowerModeSet', LOWP)
	e.call('SystemSleep')
	check('divider after Stop', e.reg('D1CFGR') & D1CPRE, 8 << 8)
	check('clock after Stop in low power', e.call('SystemCoreClockGet'), hz // 2)
	check('HCLK after Stop in low power', e.call('SystemHFClockGet'), hz // 4)
	# The crystal does not restart: the core runs on the wake up clock
	e.start(OSC_XTAL, 8000000, OSC_RC, 0)
	e.m.hse_ok = False
	e.call('SystemSleep')
	check('HSI after a failed restore', (e.reg('CFGR') & SWS) >> 3, 0)
	check('core clock on the HSI', e.call('SystemCoreClockGet'), HSI)
	# The divider of the 400 MHz clock stays
	check('HCLK on the HSI', e.call('SystemHFClockGet'), HSI >> AHB_SHIFT[8])
	check('wait state of the wake up clock', e.reg('ACR') & LATENCY, prod_ws(e.m.hclk()))
	# Sleep with the HSI as the clock
	e.start(OSC_RC, 64000000, OSC_RC, 64000000)
	check('HSI clock', (e.reg('CFGR') & SWS) >> 3, 0)
	e.call('SystemSleep')
	check('HSI after Stop', e.call('SystemCoreClockGet'), HSI)
	check('HSI still on', bool(e.reg('CR') & HSION), True)


def test_factors(e):
	# Between measured frequencies, interpolate each loop rate independently.
	e.start(OSC_RC, 64000000, OSC_RC, 300000000)
	check('intermediate CPU clock', e.call('SystemCoreClockGet'), 300000000)
	check_delay_rates(e, (57067215 + 114134446 + 1) // 2, (199432374 + 398284913 + 1) // 2)
	# Below the measured range, scale from the 200 MHz point.
	e.start(OSC_RC, 64000000, OSC_RC, 64000000)
	check('HSI CPU clock', e.call('SystemCoreClockGet'), 64000000)
	check_delay_rates(e, (57067215 * 64 + 100) // 200, (199432374 * 64 + 100) // 200)


def test_register_readback(e):
	e.m.reset()
	e.uc.mem_write(e.sym['SystemCoreClock'][0], (123).to_bytes(4, 'little'))
	# HSI /4, PLL1 M=4, N=100.5, P=2, CPU /2, AHB /2, APB1 /4.
	e.m.mem[OFF['CR']] |= 2 << 3
	e.m.mem[OFF['PLLCKSELR']] = 4 << 4
	e.m.mem[OFF['PLLCFGR']] |= 1
	e.m.mem[OFF['PLL1DIVR']] = 99 | (1 << 9)
	e.m.mem[OFF['PLL1FRACR']] = 4096 << 3
	e.m.mem[OFF['CFGR']] = 3 << 3
	e.m.mem[OFF['D1CFGR']] = (8 << 8) | 8
	e.m.mem[OFF['D2CFGR']] = 5 << 4
	check('live CPU clock', e.call('SystemCoreClockGet'), 100_500_000)
	check('live HCLK', e.call('SystemHFClockGet'), 50_250_000)
	check('live APB clock', e.call('SystemPeriphClockGet', 0), 12_562_500)
	check('getter preserves CMSIS clock', e.var('SystemCoreClock'), 123)
	e.call('SystemCoreClockUpdate')
	check('CMSIS clock after update', e.var('SystemCoreClock'), 100_500_000)


TESTS = [test_register_readback, test_init, test_default, test_hse_fail, test_supply, test_boot_state, test_power_mode, test_hf, test_lf_lsi, test_lf_lse, test_sleep,
		 test_factors]


def main():
	fail = 0
	with tempfile.TemporaryDirectory() as tmp:
		flags = [f'-mcpu={PART_MCPU}', '-mthumb', '-mfloat-abi=soft', f'-D{PART_DEFINE}', '-ffunction-sections', '-fdata-sections',
				 '-I' + str(ROOT / 'include'), '-I' + str(ROOT / 'ARM/include'), '-I' + str(ROOT / 'ARM/ST/include'),
				 '-I' + str(ROOT / 'ARM/ST/STM32H7xx/include'), '-I' + str(ROOT / 'ARM/CMSIS/Core/Include')]
		for opt in ('-O0', '-Os'):
			objs = []
			for src in (HERE / 'clock_fw.c', ROOT / 'ARM/ST/STM32H7xx/src/system_stm32h7xx.c'):
				obj = Path(tmp) / (PART_NAME + src.stem + opt + '.o')
				run(['arm-none-eabi-gcc', *flags, opt, '-c', src, '-o', obj])
				objs.append(obj)
			elf = Path(tmp) / (PART_NAME + 'clock' + opt + '.elf')
			run(['arm-none-eabi-gcc', f'-mcpu={PART_MCPU}', '-mthumb', '-mfloat-abi=soft', '-nostartfiles', '-T' + str(HERE / 'clock_fw.ld'),
				 '-Wl,--undefined=SystemHFClockGet', *objs, '-specs=nosys.specs', '-lc', '-lgcc', '-o', elf])
			e = Emu(elf)
			for t in TESTS:
				try:
					t(e)
				except Fail as x:
					fail += 1
					print(f'{PART_NAME} {opt} {t.__name__}: FAIL {x}')
				except Exception as x:
					fail += 1
					print(f'{PART_NAME} {opt} {t.__name__}: ERROR {type(x).__name__} {x}')
			print(f'{PART_NAME} {opt}: {len(TESTS)} tests run')
	if fail:
		raise SystemExit(1)
	print('STM32H7 system file: PASS. Register model only. Hardware not tested by this script.')


if __name__ == '__main__':
	main()
