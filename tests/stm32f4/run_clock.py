#!/usr/bin/env python3
"""Build the STM32F4 system file with clock_fw.c and run it in Unicorn.

Run: python3 tests/stm32f4/run_clock.py

The production system file, ARM/ST/STM32F4xx/src/system_stm32f4xx.c, is built
at -O0 and -Os for four parts: the STM32F401xC (84 MHz), the F411xE (100 MHz),
the F407xx (168 MHz) and the F429xx (180 MHz with over-drive). The emulator
calls its functions directly against a model of the RCC, FLASH ACR, PWR CR and
CSR and SCB SCR. The model applies:

- HSI always able to start, HSE when the test says the oscillator starts, the
  PLL ready when its source is and its settings are legal: input divider,
  input frequency 1 to 2 MHz, multiplier, VCO range, 48 MHz clock at or below
  48 MHz. SWS follows SW when the source is ready.
- PLLCFGR written only while the PLL is off, the HSEBYP bit only while the HSE
  is off, an oscillator held while it is the system clock or the PLL source
- LSI and LSE ready after a number of reads of CSR or BDCR, BDCR written only
  with DBP set, PWR registers only with the PWR clock
- flash wait states: HCLK above 30 MHz per wait state fails, whatever register
  write leads to it. SYSCLK above the limit of the part fails, so do PCLK1 and
  PCLK2 above the limit of their bus, and SYSCLK above 168 MHz without
  over-drive. Over-drive switching needs over-drive enabled first and cannot
  be left while the clock is above 168 MHz.
- Stop mode at WFI: SLEEPDEEP with PDDS clear stops the HSE and the PLL and
  selects the HSI. Stop with over-drive on fails.

Checks: the clock SystemInit selects for several declared clocks and CoreFreq
values, compared with a search of all the PLL settings by this script; the
registers of the selected clock; the APB dividers; a crystal that does not
start; entry with the PLL already running, also with over-drive left on; the
peripheral clock and the power mode, where the APB frequency stays when the AHB
divides by two; the HF and LF enable and disable counts and the registers they
write; the LF start time; an oscillator the RTC counts on or that ran before
the first enable is not stopped; SystemSleep registers, the wait states, the
over-drive and the clock restore, also when the crystal does not restart; the
delay factors follow the frequency. Requires arm-none-eabi-gcc, unicorn and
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
RET = 0x0801F000
SCS = 0xE000E000
HSI = 16000000
HSE_MIN, HSE_MAX = 4000000, 50000000
OD_ABOVE = 168000000
FLASH_STEP = 30000000

# RCC CR
HSION, HSIRDY = 1, 2
HSEON, HSERDY, HSEBYP, CSSON, PLLON, PLLRDY = 1 << 16, 1 << 17, 1 << 18, 1 << 19, 1 << 24, 1 << 25
# RCC CFGR
SW, SWS, HPRE, PPRE1, PPRE2 = 3, 3 << 2, 15 << 4, 7 << 10, 7 << 13
# RCC PLLCFGR
PLLM, PLLN, PLLP, PLLSRC, PLLQ = 63, 511 << 6, 3 << 16, 1 << 22, 15 << 24
LSION, LSIRDY = 1, 2
LSEON, LSERDY, LSEBYP, RTCSEL, RTCEN = 1, 2, 4, 3 << 8, 1 << 15
PWREN = 1 << 28
LATENCY = 15
PRFTEN, ICEN, DCEN = 1 << 8, 1 << 9, 1 << 10
LPDS, PDDS, DBP, VOS = 1, 2, 1 << 8, 3 << 14
ODEN, ODSWEN = 1 << 16, 1 << 17
VOSRDY, ODRDY, ODSWRDY = 1 << 14, 1 << 16, 1 << 17
SLEEPONEXIT, SLEEPDEEP = 2, 4
OSC_RC, OSC_XTAL, OSC_TCXO = 0, 1, 2
PERF, LOWP = 0, 1
AHB_SHIFT = [0, 0, 0, 0, 0, 0, 0, 0, 1, 2, 3, 4, 6, 7, 8, 9]

NAMES = ['CR', 'CFGR', 'PLLCFGR', 'CIR', 'APB1ENR', 'BDCR', 'CSR', 'ACR', 'PWRCR', 'PWRCSR', 'SCR']
OFF = {'CR': 0x40023800, 'PLLCFGR': 0x40023804, 'CFGR': 0x40023808, 'CIR': 0x4002380C, 'APB1ENR': 0x40023840,
       'BDCR': 0x40023870, 'CSR': 0x40023874, 'ACR': 0x40023C00, 'PWRCR': 0x40007000, 'PWRCSR': 0x40007004,
       'SCR': SCS + 0xD10}


class Part:
	def __init__(self, name, define, mhz, apb1, apb2, od):
		self.name, self.define = name, define
		self.max = mhz * 1000000
		self.apb1, self.apb2 = apb1 * 1000000, apb2 * 1000000
		self.od = od


PARTS = [Part('STM32F401', 'STM32F401xC', 84, 42, 84, False),
		 Part('STM32F411', 'STM32F411xE', 100, 50, 100, False),
		 Part('STM32F407', 'STM32F407xx', 168, 42, 84, False),
		 Part('STM32F429', 'STM32F429xx', 180, 45, 90, True)]
P = PARTS[0]


class Fail(Exception):
	pass


def run(cmd):
	p = subprocess.run(cmd, capture_output=True, text=True)
	if p.returncode:
		raise RuntimeError(' '.join(map(str, cmd)) + '\n' + p.stdout + p.stderr)


def check(what, got, exp):
	if got != exp:
		raise Fail(f'{what}: {got}, expected {exp}')


def need_ws(hz):
	"""Wait states of a HCLK at a supply of 2.7 V to 3.6 V."""
	return min(7, max(0, -(-hz // FLASH_STEP) - 1))


def apb_div(hz, lim):
	d = 1
	while hz // d > lim:
		d *= 2
	return d


def apb_field(hz, lim):
	return {1: 0, 2: 4, 4: 5, 8: 6, 16: 7}[apb_div(hz, lim)]


class Model:
	def __init__(self):
		self.hse_hz = 8000000
		self.hse_ok = True
		self.lse_ok = True
		self.lsi_reads = 3
		self.lse_reads = 5
		self.reset()

	def reset(self):
		self.mem = {a: 0 for a in OFF.values() if a}
		self.mem[OFF['CR']] = HSION | HSIRDY
		self.mem[OFF['CFGR']] = 0
		self.mem[OFF['PLLCFGR']] = 0x24003010
		self.mem[OFF['ACR']] = 0
		self.mem[OFF['PWRCR']] = VOS
		self.mem[OFF['PWRCSR']] = VOSRDY
		self.log = []
		self.lsi_cnt = 0
		self.lse_cnt = 0

	def pll_hz(self):
		p = self.mem[OFF['PLLCFGR']]
		src = self.hse_hz if p & PLLSRC else HSI
		m = p & PLLM
		n = (p & PLLN) >> 6
		pp = (((p & PLLP) >> 16) + 1) * 2
		q = (p & PLLQ) >> 24
		return src, m, n, pp, q

	def sysclk(self, sws=None):
		cfgr = self.mem[OFF['CFGR']]
		sws = (cfgr & SWS) >> 2 if sws is None else sws
		if sws == 0:
			return HSI
		if sws == 1:
			return self.hse_hz
		if sws == 2:
			src, m, n, pp, q = self.pll_hz()
			return (src * n // m) // pp if m else 0
		return 0

	def hclk(self):
		return self.sysclk() >> AHB_SHIFT[(self.mem[OFF['CFGR']] & HPRE) >> 4]

	def od_on(self):
		cr = self.mem[OFF['PWRCR']]
		return bool(cr & ODEN and cr & ODSWEN)

	def ok_limits(self):
		hz = self.hclk()
		acr = self.mem[OFF['ACR']]
		need = need_ws(hz)
		if (acr & LATENCY) < need:
			raise Fail(f'HCLK {hz} Hz with {acr & LATENCY} flash wait states, {need} needed')
		sysclk = self.sysclk()
		if sysclk > P.max or hz > P.max:
			raise Fail(f'SYSCLK {sysclk} Hz above the limit')
		if sysclk > OD_ABOVE and not self.od_on():
			raise Fail(f'SYSCLK {sysclk} Hz without over-drive')
		cfgr = self.mem[OFF['CFGR']]
		p1 = hz >> ({0: 0, 4: 1, 5: 2, 6: 3, 7: 4}[(cfgr & PPRE1) >> 10] if (cfgr & PPRE1) >> 10 in (0, 4, 5, 6, 7) else 0)
		p2 = hz >> ({0: 0, 4: 1, 5: 2, 6: 3, 7: 4}[(cfgr & PPRE2) >> 13] if (cfgr & PPRE2) >> 13 in (0, 4, 5, 6, 7) else 0)
		if p1 > P.apb1:
			raise Fail(f'PCLK1 {p1} Hz above the limit')
		if p2 > P.apb2:
			raise Fail(f'PCLK2 {p2} Hz above the limit')

	def check_pll(self):
		src, m, n, pp, q = self.pll_hz()
		if not 2 <= m <= 63:
			raise Fail(f'PLLM {m} out of range')
		pin = src / m
		if pin < 1000000 or pin > 2000000:
			raise Fail(f'PLL input {pin} Hz out of range')
		if not 50 <= n <= 432:
			raise Fail(f'PLLN {n} out of range')
		vco = src * n / m
		if vco < 192000000 or vco > 432000000:
			raise Fail(f'VCO {vco} Hz out of range')
		if not 2 <= q <= 15:
			raise Fail(f'PLLQ {q} out of range')
		if vco / q > 48000000:
			raise Fail(f'48 MHz clock {vco / q} Hz above 48 MHz')

	def settle(self):
		cr = self.mem[OFF['CR']]
		cfgr = self.mem[OFF['CFGR']]
		pc = self.mem[OFF['PLLCFGR']]
		cr = (cr & ~HSIRDY) | (HSIRDY if cr & HSION else 0)
		cr = (cr & ~HSERDY) | (HSERDY if cr & HSEON and self.hse_ok else 0)
		src_ok = cr & HSERDY if pc & PLLSRC else cr & HSIRDY
		if cr & PLLON and not cr & PLLRDY:
			self.mem[OFF['CR']] = cr
			self.check_pll()
		cr = (cr & ~PLLRDY) | (PLLRDY if cr & PLLON and src_ok else 0)
		self.mem[OFF['CR']] = cr
		sw = cfgr & SW
		ready = {0: cr & HSIRDY, 1: cr & HSERDY, 2: cr & PLLRDY}.get(sw, 0)
		if ready and (cfgr & SWS) >> 2 != sw:
			cfgr = (cfgr & ~SWS) | (sw << 2)
			self.mem[OFF['CFGR']] = cfgr
		pw = self.mem[OFF['PWRCR']]
		csr = VOSRDY | (ODRDY if pw & ODEN else 0) | (ODSWRDY if pw & ODSWEN and pw & ODEN else 0)
		self.mem[OFF['PWRCSR']] = csr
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
		if a == OFF['CR']:
			ro = HSIRDY | HSERDY | PLLRDY
			value = (value & ~ro) | (old & ro)
			if old & HSION and not value & HSION and (sws == 0 or (old & PLLON and not pc & PLLSRC)):
				value |= HSION
			if old & HSEON and not value & HSEON and (sws == 1 or (old & PLLON and pc & PLLSRC)):
				value |= HSEON
			if old & HSEON and (value & HSEBYP) != (old & HSEBYP):
				value = (value & ~HSEBYP) | (old & HSEBYP)
			if old & PLLON and not value & PLLON and sws == 2:
				value |= PLLON
		elif a == OFF['CFGR']:
			value = (value & ~SWS) | (old & SWS)
		elif a == OFF['PLLCFGR']:
			if cr & (PLLON | PLLRDY) and value != old:
				raise Fail('PLLCFGR written with the PLL on')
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
		elif a == OFF['PWRCR']:
			if not self.mem[OFF['APB1ENR']] & PWREN:
				raise Fail('PWR register written without the PWR clock')
			if not P.od and value & (ODEN | ODSWEN):
				raise Fail('over-drive on a part without it')
			if value & ODSWEN and not value & ODEN:
				raise Fail('ODSWEN set without ODEN')
			if old & ODEN and not value & ODEN and value & ODSWEN:
				raise Fail('ODEN cleared with ODSWEN set')
			if old & ODSWEN and not value & ODSWEN and self.sysclk() > OD_ABOVE:
				raise Fail('over-drive left above 168 MHz')
			value &= ~4
		elif a == OFF['PWRCSR']:
			return
		self.mem[a] = value & 0xFFFFFFFF
		if a in (OFF['CR'], OFF['CFGR'], OFF['PLLCFGR'], OFF['ACR'], OFF['PWRCR']):
			self.settle()


class Emu:
	def __init__(self, path):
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
			check('address of ' + n, g, OFF[n])
		self.m = Model()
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
		pwr = m.mem[OFF['PWRCR']]
		scr = m.mem[OFF['SCR']]
		self.wfi = (scr, pwr, m.mem[OFF['CR']], m.mem[OFF['CFGR']], m.mem[OFF['ACR']])
		if scr & SLEEPDEEP and not pwr & PDDS:
			if pwr & (ODEN | ODSWEN):
				raise Fail('Stop with over-drive on')
			# Stop: the HSE and the PLL stop, the HSI is the system clock
			cr = m.mem[OFF['CR']] & ~(HSEON | HSERDY | PLLON | PLLRDY)
			m.mem[OFF['CR']] = cr | HSION | HSIRDY
			m.mem[OFF['CFGR']] = m.mem[OFF['CFGR']] & ~(SW | SWS)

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


def plan(target, hse):
	"""The fastest clock at or below target by a search of every setting:
	the HSE when hse is its frequency, the HSI otherwise, direct or through
	the PLL. Returns (Hz, source, pll, M, vco)."""
	if target == 0 or target > P.max:
		target = P.max
	name, f = ('HSE', hse) if hse else ('HSI', HSI)
	cands = [(f, name, False, 0, 0)]
	for m in range(2, 64):
		if not 1000000 * m <= f <= 2000000 * m:
			continue
		for n in range(50, 433):
			vco = f * n // m
			if vco < 192000000 or vco > 432000000:
				continue
			for p in (2, 4, 6, 8):
				cands.append((vco // p, name, True, m, vco))
	cands = [c for c in cands if c[0] <= P.max]

	def rank(c):
		usb = c[2] and c[4] % 48000000 == 0
		return (c[1] == 'HSE', not c[2], usb, -c[3])
	below = [c for c in cands if c[0] <= target]
	if below:
		best = max(below, key=lambda c: (c[0], rank(c)))
	else:
		best = min(cands, key=lambda c: (c[0], tuple(-int(x) for x in rank(c))))
	return best


def expected(core, hz, freq, hse_ok=True):
	hse_usable = core != OSC_RC and HSE_MIN <= hz <= HSE_MAX
	if hse_usable and hse_ok:
		return plan(freq, hz)
	return plan(freq, 0)


def verify_clock(e, p, core, label, hsi_kept=False):
	hz, src, pll, m, vco = p
	cfgr = e.reg('CFGR')
	cr = e.reg('CR')
	sws = (cfgr & SWS) >> 2
	check(label + ' SWS', sws, 2 if pll else {'HSI': 0, 'HSE': 1}[src])
	if pll:
		pc = e.reg('PLLCFGR')
		check(label + ' PLLSRC', bool(pc & PLLSRC), src == 'HSE')
		check(label + ' PLLM', pc & PLLM, m)
		check(label + ' VCO', e.m.pll_hz()[0] * e.m.pll_hz()[2] // e.m.pll_hz()[1], vco)
	check(label + ' PLLON', bool(cr & PLLON), pll)
	check(label + ' HSEON', bool(cr & HSEON), src == 'HSE')
	check(label + ' HSION', bool(cr & HSION), src == 'HSI')
	check(label + ' bypass', bool(cr & HSEBYP), core == OSC_TCXO and src == 'HSE')
	check(label + ' CSSON', cr & CSSON, 0)
	check(label + ' HPRE', cfgr & HPRE, 0)
	check(label + ' PPRE1', (cfgr & PPRE1) >> 10, apb_field(hz, P.apb1))
	check(label + ' PPRE2', (cfgr & PPRE2) >> 13, apb_field(hz, P.apb2))
	check(label + ' HCLK model', e.m.hclk(), hz)
	check(label + ' SystemCoreClockGet', e.call('SystemCoreClockGet'), hz)
	check(label + ' SystemHFClockGet', e.call('SystemHFClockGet'), hz)
	check(label + ' peripheral 0', e.call('SystemPeriphClockGet', 0), hz // apb_div(hz, P.apb1))
	check(label + ' peripheral 1', e.call('SystemPeriphClockGet', 1), hz // apb_div(hz, P.apb2))
	check(label + ' over-drive', e.m.od_on(), hz > OD_ABOVE)
	check(label + ' ODEN', bool(e.reg('PWRCR') & (ODEN | ODSWEN)), hz > OD_ABOVE)
	check(label + ' VOS', e.reg('PWRCR') & VOS, VOS)
	check(label + ' wait state', e.reg('ACR') & LATENCY, need_ws(hz))
	check(label + ' caches', e.reg('ACR') & (PRFTEN | ICEN | DCEN), PRFTEN | ICEN | DCEN)
	check(label + ' CIR', e.reg('CIR'), 0)


def cases():
	mx = P.max
	t = [0, mx, 150000000, 100000000, 84000000, 48000000, 24000000, 16000000, 10000000, 4000000, 1000000, 1000]
	rc = [(OSC_RC, 16000000, f) for f in t] + [(OSC_RC, 0, 0), (OSC_RC, 48000000, 0)]
	xt = []
	for hz in (8000000, 12000000, 16000000, 24000000, 25000000, 26000000, 4000000, 40000000, 50000000):
		xt += [(OSC_XTAL, hz, f) for f in (0, 24000000, 120000000, 10000000)]
	xt += [(OSC_TCXO, 26000000, 0), (OSC_TCXO, 24000000, 0), (OSC_TCXO, 32000000, 48000000), (OSC_XTAL, 3000000, 0),
		   (OSC_XTAL, 60000000, 0), (OSC_XTAL, 8000000, 1000), (OSC_XTAL, 8000000, 168000000), (OSC_XTAL, 8000000, 180000000),
		   (OSC_XTAL, 25000000, 84000000), (OSC_XTAL, 8000000, 100000000)]
	return rc + xt


def test_init(e):
	for core, hz, freq in cases():
		e.start(core, hz, OSC_RC, freq)
		label = f'core {core} {hz} Hz CoreFreq {freq}'
		p = expected(core, hz, freq)
		verify_clock(e, p, core, label)
		check(label + ' SystemPowerModeGet', e.call('SystemPowerModeGet'), PERF)
		check(label + ' peripheral 2', e.call('SystemPeriphClockGet', 2), 0)
		# The vector table of the image, not the start of the flash
		check(label + ' VTOR', e.m.mem[SCS + 0xD08], e.sym['__Vectors'][0])


def test_hse_fail(e):
	for core in (OSC_XTAL, OSC_TCXO):
		for freq in (0, 24000000, 10000000):
			e.start(core, 8000000, OSC_RC, freq, hse_ok=False)
			p = expected(core, 8000000, freq, hse_ok=False)
			verify_clock(e, p, core, f'crystal not started core {core} {freq}')
			check('HSEON cleared', e.reg('CR') & (HSEON | HSEBYP), 0)


def inject_pll(e, n, p_field, ppre1, ppre2, od):
	"""A PLL on the HSE of 8 MHz running as the system clock, as left by a bootloader."""
	m = e.m
	m.mem[OFF['PLLCFGR']] = PLLSRC | 4 | (n << 6) | (p_field << 16) | (8 << 24)
	m.mem[OFF['CR']] |= HSEON | HSERDY | PLLON | PLLRDY | HSION | HSIRDY
	m.mem[OFF['CFGR']] = 2 | (2 << 2) | (ppre1 << 10) | (ppre2 << 13)
	if od:
		m.mem[OFF['PWRCR']] |= ODEN | ODSWEN
		m.mem[OFF['PWRCSR']] |= ODRDY | ODSWRDY
	m.mem[OFF['ACR']] = need_ws(m.sysclk(2)) | ICEN


def test_boot_state(e):
	# Entry with the PLL running as the system clock: 8 MHz / 4 x 96 / 4 is 48 MHz
	m = e.m
	for core, hz, freq in ((OSC_RC, 16000000, 0), (OSC_XTAL, 8000000, 24000000), (OSC_XTAL, 8000000, 0), (OSC_RC, 16000000, 16000000)):
		e.start(OSC_RC, 0, OSC_RC, 0)
		inject_pll(e, 96, 1, 4, 0, False)
		m.hse_hz = 8000000
		e.call('ClkTestOsc', core, hz, OSC_RC, freq)
		e.call('SystemInit')
		verify_clock(e, expected(core, hz, freq), core, f'boot state {core} {hz} {freq}')
	if P.od:
		# Over-drive left on by the code before: 8 MHz / 4 x 180 / 2 is 180 MHz
		for core, hz, freq in ((OSC_RC, 16000000, 24000000), (OSC_XTAL, 8000000, 0), (OSC_XTAL, 8000000, 160000000)):
			e.start(OSC_RC, 0, OSC_RC, 0)
			inject_pll(e, 180, 0, 5, 4, True)
			e.call('ClkTestOsc', core, hz, OSC_RC, freq)
			e.call('SystemInit')
			verify_clock(e, expected(core, hz, freq), core, f'over-drive left on {core} {hz} {freq}')


def test_power_mode(e):
	pm = 'SystemPowerModeSet'
	e.start(OSC_RC, 16000000, OSC_RC, 0)
	hz = e.call('SystemCoreClockGet')
	check('same mode', e.call(pm, PERF), 1)
	check('log of the same mode', e.m.log, [])
	check('refuse a mode', e.call(pm, 7), 0)
	check('refuse a mode 2', e.call(pm, 2), 0)
	apb = [hz // apb_div(hz, P.apb1), hz // apb_div(hz, P.apb2)]
	for index, rate in enumerate(apb):
		for request in (0, rate // 2, 0xFFFFFFFF):
			check('shared APB rate', e.call('SystemPeriphClockSet', index, request), rate)
			check('shared APB register writes', e.m.log, [])
	check('low power', e.call(pm, LOWP), 1)
	check('mode get', e.call('SystemPowerModeGet'), LOWP)
	check('AHB divider', e.reg('CFGR') & HPRE, 8 << 4)
	check('core clock', e.call('SystemCoreClockGet'), hz // 2)
	check('wait state', e.reg('ACR') & LATENCY, need_ws(hz // 2))
	for index, rate in enumerate(apb):
		low_rate = min(rate, hz // 2)
		check('APB in low power', e.call('SystemPeriphClockGet', index), low_rate)
		check('shared APB request in low power', e.call('SystemPeriphClockSet', index, low_rate // 2), low_rate)
		check('shared APB register writes in low power', e.m.log, [])
	f_low = e.var('SystemMicroSecLoopCnt')
	check('same mode again', e.call(pm, LOWP), 1)
	check('performance', e.call(pm, PERF), 1)
	check('wait state back', e.reg('ACR') & LATENCY, need_ws(hz))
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
	e.start(OSC_RC, 16000000, OSC_RC, 16000000)
	check('low power at 16 MHz', e.call(pm, LOWP), 1)
	check('8 MHz', e.call('SystemCoreClockGet'), 8000000)
	check('wait state 8 MHz', e.reg('ACR') & LATENCY, 0)
	check('performance at 16 MHz', e.call(pm, PERF), 1)
	check('16 MHz', e.call('SystemCoreClockGet'), 16000000)
	# A new SystemInit leaves the performance mode
	e.start(OSC_RC, 16000000, OSC_RC, 0)
	e.call(pm, LOWP)
	e.call('SystemInit')
	check('SystemInit leaves low power', e.call('SystemPowerModeGet'), PERF)
	check('SystemInit AHB divider', e.reg('CFGR') & HPRE, 0)
	check('performance after SystemInit', e.call(pm, LOWP), 1)


def test_hf(e):
	e.start(OSC_RC, 16000000, OSC_RC, 0)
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
	e.start(OSC_RC, 16000000, OSC_RC, 0)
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
		e.start(OSC_RC, 16000000, kind, 0)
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
	for core, hz, freq in ((OSC_RC, 16000000, 0), (OSC_RC, 16000000, 4000000), (OSC_RC, 16000000, 16000000), (OSC_RC, 16000000, 100000000),
						   (OSC_XTAL, 8000000, 0), (OSC_XTAL, 12000000, 24000000), (OSC_TCXO, 24000000, 0), (OSC_XTAL, 8000000, 168000000),
						   (OSC_XTAL, 24000000, 48000000)):
		e.start(core, hz, OSC_RC, freq)
		hz_before = e.call('SystemCoreClockGet')
		cfgr = e.reg('CFGR')
		cr_before = e.reg('CR')
		pwr_before = e.reg('PWRCR')
		e.m.mem[OFF['SCR']] = SLEEPONEXIT
		e.call('SystemSleep')
		label = f'sleep core {core} {hz} {freq}'
		check(label + ' reached WFI', e.wfi is not None, True)
		scr, pwr, cr, cf, acr = e.wfi
		check(label + ' SLEEPDEEP and no SLEEPONEXIT at WFI', scr & (SLEEPDEEP | SLEEPONEXIT), SLEEPDEEP)
		check(label + ' Stop, regulator in low power', pwr & (LPDS | PDDS), LPDS)
		check(label + ' over-drive off in Stop', pwr & (ODEN | ODSWEN), 0)
		check(label + ' wait states cover the wake clock', (acr & LATENCY) >= need_ws(HSI), True)
		check(label + ' wait states cover the clock', (acr & LATENCY) >= need_ws(hz_before), True)
		check(label + ' PWR CR restored', e.reg('PWRCR') & (LPDS | PDDS | DBP), pwr_before & (LPDS | PDDS | DBP))
		check(label + ' SCR restored', e.reg('SCR'), SLEEPONEXIT)
		check(label + ' SW', e.reg('CFGR') & SW, cfgr & SW)
		check(label + ' SWS', e.reg('CFGR') & SWS, cfgr & SWS)
		check(label + ' CR', e.reg('CR') & (HSION | HSEON | PLLON), cr_before & (HSION | HSEON | PLLON))
		check(label + ' over-drive restored', e.reg('PWRCR') & (ODEN | ODSWEN), pwr_before & (ODEN | ODSWEN))
		check(label + ' clock', e.call('SystemCoreClockGet'), hz_before)
		check(label + ' model clock', e.m.hclk(), hz_before)
		check(label + ' wait state', e.reg('ACR') & LATENCY, need_ws(hz_before))
	# The HSI was running next to the HSE: it stays
	e.start(OSC_XTAL, 8000000, OSC_RC, 0)
	e.m.mem[OFF['CR']] |= HSION
	e.call('SystemSleep')
	check('HSI kept on', bool(e.reg('CR') & HSION), True)
	# Low power mode before Stop: the divider stays
	e.start(OSC_RC, 16000000, OSC_RC, 0)
	hz = e.call('SystemCoreClockGet')
	e.call('SystemPowerModeSet', LOWP)
	e.call('SystemSleep')
	check('divider after Stop', e.reg('CFGR') & HPRE, 8 << 4)
	check('clock after Stop in low power', e.call('SystemCoreClockGet'), hz // 2)
	# The crystal does not restart: the core runs on the wake up clock
	e.start(OSC_XTAL, 8000000, OSC_RC, 0)
	e.m.hse_ok = False
	e.call('SystemSleep')
	check('HSI after a failed restore', (e.reg('CFGR') & SWS) >> 2, 0)
	check('core clock on the HSI', e.call('SystemCoreClockGet'), HSI)
	check('wait state of the wake up clock', e.reg('ACR') & LATENCY, need_ws(e.m.hclk()))
	check('over-drive off after a failed restore', e.reg('PWRCR') & (ODEN | ODSWEN), 0)
	# Sleep with the HSI as the clock
	e.start(OSC_RC, 16000000, OSC_RC, 16000000)
	check('HSI clock', (e.reg('CFGR') & SWS) >> 2, 0)
	e.call('SystemSleep')
	check('HSI after Stop', e.call('SystemCoreClockGet'), HSI)
	check('HSI still on', bool(e.reg('CR') & HSION), True)


def test_factors(e):
	e.start(OSC_RC, 16000000, OSC_RC, 0)
	a = (e.call('SystemCoreClockGet'), e.var('SystemMicroSecLoopCnt'), e.var('SystemnsDelayFactor'))
	e.start(OSC_RC, 16000000, OSC_RC, 16000000)
	b = (e.call('SystemCoreClockGet'), e.var('SystemMicroSecLoopCnt'), e.var('SystemnsDelayFactor'))
	check('us factor ratio', abs(a[1] * b[0] - b[1] * a[0]) <= a[0] + b[0], True)
	check('ns factor ratio', abs(a[2] * b[0] - b[2] * a[0]) <= a[0] + b[0], True)
	check('factors set', a[1] > 0 and a[2] > 0 and b[1] > 0, True)


def test_register_readback(e):
	e.m.reset()
	e.uc.mem_write(e.sym['SystemCoreClock'][0], (123).to_bytes(4, 'little'))
	# PLL from HSI /8 x96 /4, AHB /4, APB1 /4. SW still requests HSI.
	e.m.mem[OFF['PLLCFGR']] = 8 | (96 << 6) | (1 << 16)
	e.m.mem[OFF['CFGR']] = (2 << 2) | (9 << 4) | (5 << 10)
	check('live CPU clock', e.call('SystemCoreClockGet'), 12_000_000)
	check('live HCLK', e.call('SystemHFClockGet'), 12_000_000)
	check('live APB clock', e.call('SystemPeriphClockGet', 0), 3_000_000)
	check('getter preserves CMSIS clock', e.var('SystemCoreClock'), 123)
	e.call('SystemCoreClockUpdate')
	check('CMSIS clock after update', e.var('SystemCoreClock'), 12_000_000)


TESTS = [test_register_readback, test_init, test_hse_fail, test_boot_state, test_power_mode, test_hf, test_lf_lsi, test_lf_lse, test_sleep, test_factors]


def main():
	global P
	fail = 0
	with tempfile.TemporaryDirectory() as tmp:
		for P in PARTS:
			flags = ['-mcpu=cortex-m4', '-mthumb', '-mfloat-abi=soft', f'-D{P.define}', '-ffunction-sections', '-fdata-sections',
					 '-I' + str(ROOT / 'include'), '-I' + str(ROOT / 'ARM/include'), '-I' + str(ROOT / 'ARM/ST/include'),
					 '-I' + str(ROOT / 'ARM/ST/STM32F4xx/include'), '-I' + str(ROOT / 'ARM/CMSIS/Core/Include')]
			for opt in ('-O0', '-Os'):
				objs = []
				for src in (HERE / 'clock_fw.c', ROOT / 'ARM/ST/STM32F4xx/src/system_stm32f4xx.c'):
					obj = Path(tmp) / (P.name + src.stem + opt + '.o')
					run(['arm-none-eabi-gcc', *flags, opt, '-c', src, '-o', obj])
					objs.append(obj)
				elf = Path(tmp) / (P.name + 'clock' + opt + '.elf')
				run(['arm-none-eabi-gcc', '-mcpu=cortex-m4', '-mthumb', '-mfloat-abi=soft', '-nostartfiles', '-T' + str(HERE / 'clock_fw.ld'),
					 '-Wl,--undefined=SystemHFClockGet', *objs, '-specs=nosys.specs', '-lc', '-lgcc', '-o', elf])
				e = Emu(elf)
				for t in TESTS:
					try:
						t(e)
					except Fail as x:
						fail += 1
						print(f'{P.name} {opt} {t.__name__}: FAIL {x}')
					except Exception as x:
						fail += 1
						print(f'{P.name} {opt} {t.__name__}: ERROR {type(x).__name__} {x}')
				print(f'{P.name} {opt}: {len(TESTS)} tests run')
	if fail:
		raise SystemExit(1)
	print('STM32F4 system file: PASS. Register model only. Hardware not tested by this script.')


if __name__ == '__main__':
	main()
