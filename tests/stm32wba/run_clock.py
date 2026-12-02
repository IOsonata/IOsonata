#!/usr/bin/env python3
"""STM32WBA65 core clock setup test on an instruction set emulator.

Run: python3 tests/stm32wba/run_clock.py

Needs arm-none-eabi-g++, and the python packages unicorn and pyelftools.
Without them the test prints NOT RUN.

clock_fw.cpp is built for the Cortex-M33 with
ARM/ST/STM32WBAxx/src/system_stm32wbaxx.c and run in unicorn. The RCC, PWR
and flash access control registers are a model that follows the clock switch
sequence of the reference manual and of the ST HAL (HAL_RCC_OscConfig and
HAL_RCC_ClockConfig):

- HSION, HSEON and PLL1ON set the ready flags (HSE can be made to fail)
- PLL1 settings checked at PLL1ON: input 4 to 16 MHz, VCO 128 to 544 MHz, the
  input range bits, nothing written while PLL1 runs
- SW only accepted for a ready source, SWS follows; the PLL1R pre divider
  (RCLKPRE) must be set when PLL1R is selected and is released after
- flash wait states and voltage scaling range 1 checked at every clock
  change against the frequency, the HCLK frequency never above what the
  wait states and the scaling allow
- HCLK5, the 2.4 GHz RADIO bus clock, never above 32 MHz in range 1 or
  12 MHz in range 2: HPRE5 divides PLL1, HDIV5 divides HSI16 and HSE32
- the order of the register writes is recorded and checked
- BDCR1: LSI1 and LSE ready flags follow the enable bits, LSEBYP, LSEDRV and
  LSI1PREDIV change only while their oscillator is off, the LSE can be made
  to fail
- Stop: WFI with SLEEPDEEP and PWR CR1 LPMS Stop 1 stops HSE32 and PLL1 and
  selects HSI16, the clock setup restarts them

Not hardware validation: no PLL lock time, no electrical behavior.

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
import collections
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
HDR = ROOT / 'ARM/ST/STM32WBAxx/include/stm32wba65xx.h'
HDRTXT = HDR.read_text()

_defs = {}
for line in HDRTXT.splitlines():
    m = re.match(r'#define\s+(\w+)\s+\(?(.*?)\)?\s*(?:/\*.*)?$', line)
    if m and m.group(1) not in _defs:
        _defs[m.group(1)] = m.group(2)


def hdr(name):
    """Value of a numeric #define of the device header."""
    expr = _defs[name]
    expr = re.sub(r'\b(0x[0-9A-Fa-f]+|\d+)U?L?L?\b', r'\1', expr)
    expr = re.sub(r'\(\(?uint32_t\)?\s*', '(', expr)

    def sub(m):
        return str(hdr(m.group(0))) if m.group(0) in _defs else m.group(0)
    expr = re.sub(r'\b[A-Za-z_]\w*\b', sub, expr)
    return eval(expr)


def reg_off(struct, field):
    """Offset of a register from its comment in the device header."""
    end = re.search(r'\}\s*%s;' % struct, HDRTXT).start()
    blk = HDRTXT[HDRTXT.rindex('typedef struct', 0, end):end]
    m = re.search(r'__IO uint32_t %s;[^\n]*?Address offset: (0x[0-9A-Fa-f]+)' % field, blk)
    return int(m.group(1), 16)


def run(args, **kw):
    p = subprocess.run([str(a) for a in args], cwd=ROOT, text=True,
                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT, **kw)
    if p.returncode != 0:
        raise SystemExit(f'FAIL ({p.returncode}): {" ".join(map(str, args))}\n{p.stdout}')
    return p.stdout


def build(tmp):
    cpu = ['-mcpu=cortex-m33', '-mthumb', '-mfloat-abi=soft', '-Os', '-DSTM32WBA65xx',
           '-ffunction-sections', '-fdata-sections', '-g']
    inc = ['-I' + str(ROOT / 'include'), '-I' + str(ROOT / 'ARM/include'),
           '-I' + str(ROOT / 'ARM/CMSIS/Core/Include'), '-I' + str(ROOT / 'ARM/ST/include'),
           '-I' + str(ROOT / 'ARM/ST/STM32WBAxx/include')]
    objs = []
    obj = tmp / 'clock_fw.o'
    run(['arm-none-eabi-g++', *cpu, '-std=gnu++23', '-Wall', '-Werror', '-fno-exceptions', '-fno-rtti', *inc,
         '-c', HERE / 'clock_fw.cpp', '-o', obj])
    objs.append(obj)
    obj = tmp / 'system_stm32wbaxx.o'
    # Shorter waits for a clock that does not start: the model reads are slow
    run(['arm-none-eabi-gcc', *cpu, '-std=gnu17', '-Wall', '-Werror', *inc,
         '-DSYSTEM_CLOCK_POLLS=1000UL', '-DSYSTEM_LF_START_MAX_US=20000UL', '-c',
         ROOT / 'ARM/ST/STM32WBAxx/src/system_stm32wbaxx.c', '-o', obj])
    objs.append(obj)
    elf = tmp / 'clock_fw.elf'
    run(['arm-none-eabi-g++', *cpu, '-nostartfiles', '-Wl,--gc-sections', '-Wl,-T,' + str(HERE / 'clock_fw.ld'),
         '--specs=nosys.specs', '--specs=nano.specs', *objs, '-o', elf])
    return elf


HSI = 16_000_000
HSE = 32_000_000


class Log:
    def __init__(self):
        self.ev = []
        self.mark = -1

    def add(self, e):
        self.ev.append((self.mark, *e))

    def of(self, mark):
        return [e[1:] for e in self.ev if e[0] == mark]


class Clocks:
    """RCC, PWR and flash registers of the clock setup."""

    def __init__(self, log, violations):
        self.log = log
        self.viol = violations
        self.hse_works = True
        self.lse_works = True
        self.bdcr = 0
        self.reg = collections.defaultdict(int)
        self.cr = (1 << hdr('RCC_CR_HSION_Pos')) | (1 << hdr('RCC_CR_HSIRDY_Pos'))
        self.sw = 0
        self.vosr = 0
        self.vosrdy = 0
        self.actvosrdy = 0
        # The range in effect. A write the regulator does not acknowledge leaves it.
        self.range1 = False
        # Reset state: 16 MHz runs in voltage range 2 with one wait state
        self.acr = 1
        self.icache_cr = hdr('ICACHE_CR_WAYSEL')
        self.reg[('PWR', reg_off('PWR_TypeDef', 'CR2'))] = hdr('PWR_CR2_ICRAMPDS')
        self.pll_cfg = None
        self.pll_up = False
        self.max_freq = 0
        self.o = {n: reg_off('RCC_TypeDef', n) for n in ('CR', 'CFGR1', 'CFGR2', 'CFGR3', 'CFGR4', 'PLL1CFGR',
                                                         'PLL1DIVR', 'BDCR1')}
        # Reset value: HPRE5 PLL1 not divided, HDIV5 HSI16 or HSE32 divided by 2
        self.reg[self.o['CFGR4']] = self.bit('RCC_CFGR4_HDIV5_Pos')
        self.max_hclk5 = 0
        self.po = {n: reg_off('PWR_TypeDef', n) for n in ('VOSR', 'SVMSR', 'CR1', 'SR', 'DBPR')}
        self.fo = reg_off('FLASH_TypeDef', 'ACR')

    def v(self, what):
        self.viol.append(f'{what} (mark {self.log.mark})')

    def bit(self, name):
        return 1 << hdr(name)

    # ---- frequency ---------------------------------------------------------
    def pll_out(self):
        cfg = self.reg[self.o['PLL1CFGR']]
        div = self.reg[self.o['PLL1DIVR']]
        src = HSE if (cfg & 3) == 3 else HSI
        if self.cr & self.bit('RCC_CR_HSEPRE_Pos'):
            src = src // 2 if (cfg & 3) == 3 else src
        m = ((cfg >> 8) & 7) + 1
        n = (div & 0x1FF) + 1
        r = ((div >> 24) & 0x7F) + 1
        return src // m * n // r

    def sysclk(self):
        if self.sw == 0:
            return HSI
        if self.sw == 2:
            return HSE >> ((self.cr >> hdr('RCC_CR_HSEPRE_Pos')) & 1)
        f = self.pll_out()
        if self.reg[self.o['PLL1CFGR']] & self.bit('RCC_PLL1CFGR_PLL1RCLKPRE_Pos'):
            f //= 2
        return f

    def hclk(self):
        h = (self.reg[self.o['CFGR2']] & 7)
        shift = {0: 0, 1: 0, 2: 0, 3: 0, 4: 1, 5: 2, 6: 3, 7: 4}[h]
        return self.sysclk() >> shift

    def hclk5(self):
        cfgr4 = self.reg[self.o['CFGR4']]
        if self.sw == 3:
            return self.sysclk() // [1, 1, 1, 1, 2, 3, 4, 6][cfgr4 & 7]
        return self.sysclk() >> (1 if cfgr4 & self.bit('RCC_CFGR4_HDIV5_Pos') else 0)

    def allowed(self):
        """Highest HCLK the wait states and the voltage scaling allow."""
        ws = self.acr & 0xF
        if self.range1:
            return {0: 32_000_000, 1: 64_000_000, 2: 96_000_000}.get(ws, 100_000_000)
        return {0: 8_000_000}.get(ws, 16_000_000)

    def check_speed(self, what):
        h = self.hclk()
        self.max_freq = max(self.max_freq, h)
        if h > self.allowed():
            self.v(f'{what}: HCLK {h} above {self.allowed()} allowed by wait states {self.acr & 0xF} and voltage scaling')
        h5 = self.hclk5()
        self.max_hclk5 = max(self.max_hclk5, h5)
        limit5 = 32_000_000 if self.range1 else 12_000_000
        if h5 > limit5:
            self.v(f'{what}: HCLK5 {h5} above {limit5}')

    # ---- register access ---------------------------------------------------
    def rd(self, off, base):
        if base == 'ICACHE':
            return self.icache_cr if off == 0 else 0
        if base == 'RCC':
            if off == self.o['CR']:
                return self.cr
            if off == self.o['CFGR1']:
                return (self.reg[off] & ~0xC) | (self.sw << hdr('RCC_CFGR1_SWS_Pos'))
            if off == self.o['BDCR1']:
                return self.bdcr_read()
            if off == self.o['PLL1CFGR']:
                v = self.reg[off]
                if not v & self.bit('RCC_PLL1CFGR_PLL1RCLKPRE_Pos') and self.pll_up:
                    v |= self.bit('RCC_PLL1CFGR_PLL1RCLKPRERDY_Pos')
                return v
        elif base == 'PWR':
            if off == self.po['VOSR']:
                return self.vosr | (self.bit('PWR_VOSR_VOSRDY_Pos') if self.vosrdy else 0)
            if off == self.po['SVMSR']:
                return (self.bit('PWR_SVMSR_ACTVOSRDY_Pos') if self.actvosrdy else 0) | \
                       (self.bit('PWR_SVMSR_ACTVOS_Pos') if self.vosr & self.bit('PWR_VOSR_VOS_Pos') else 0)
        elif base == 'FLASH':
            if off == self.fo:
                return self.acr
        return self.reg[(base, off)] if base != 'RCC' else self.reg[off]

    def wr(self, off, base, val):
        if base == 'ICACHE':
            if off != 0:
                self.v('unexpected ICACHE register write')
            if self.icache_cr & hdr('ICACHE_CR_EN'):
                self.v('reconfigured an already enabled cache')
            self.icache_cr = val
            self.log.add(('ICACHE', val))
        elif base == 'RCC':
            self.wr_rcc(off, val)
        elif base == 'PWR':
            if off == self.po['VOSR']:
                self.vosr = val & ~self.bit('PWR_VOSR_VOSRDY_Pos')
                self.vosrdy = self.log.mark != 16
                self.actvosrdy = self.log.mark != 17
                if self.vosrdy and self.actvosrdy:
                    self.range1 = bool(val & self.bit('PWR_VOSR_VOS_Pos'))
                self.log.add(('VOS', (val >> hdr('PWR_VOSR_VOS_Pos')) & 1))
            else:
                self.reg[(base, off)] = val
        elif base == 'FLASH':
            if off == self.fo:
                self.acr = val
                self.log.add(('WS', val & 0xF))
                self.check_speed('flash latency')
            else:
                self.reg[(base, off)] = val

    def bdcr_read(self):
        b = self.bdcr
        v = b
        if b & self.bit('RCC_BDCR1_LSI1ON_Pos'):
            v |= self.bit('RCC_BDCR1_LSI1RDY_Pos')
        if b & self.bit('RCC_BDCR1_LSEON_Pos') and self.lse_works:
            v |= self.bit('RCC_BDCR1_LSERDY_Pos')
            if b & self.bit('RCC_BDCR1_LSESYSEN_Pos'):
                v |= self.bit('RCC_BDCR1_LSESYSRDY_Pos')
        return v

    def bdcr_write(self, val):
        ro = (self.bit('RCC_BDCR1_LSI1RDY_Pos') | self.bit('RCC_BDCR1_LSERDY_Pos') |
              self.bit('RCC_BDCR1_LSESYSRDY_Pos'))
        new = val & ~ro
        old = self.bdcr
        lse = self.bit('RCC_BDCR1_LSEON_Pos')
        if old & lse and (old ^ new) & (self.bit('RCC_BDCR1_LSEBYP_Pos') | hdr('RCC_BDCR1_LSEDRV')):
            self.v('LSEBYP or LSEDRV changed while the LSE is on')
        if old & self.bit('RCC_BDCR1_LSI1ON_Pos') and (old ^ new) & hdr('RCC_BDCR1_LSI1PREDIV'):
            self.v('LSI1PREDIV changed while the LSI1 is on')
        if new & self.bit('RCC_BDCR1_LSESYSEN_Pos') and not new & lse:
            self.v('LSESYSEN without LSEON')
        if not self.reg[('PWR', self.po['DBPR'])] & hdr('PWR_DBPR_DBP'):
            self.v('BDCR1 written with the backup domain write protected')
        self.bdcr = new
        self.log.add(('BDCR', new))

    def wr_rcc(self, off, val):
        o = self.o
        if off == o['BDCR1']:
            self.bdcr_write(val)
        elif off == o['CR']:
            old = self.cr
            on = lambda n: bool(val & self.bit(f'RCC_CR_{n}ON_Pos'))
            if on('HSE'):
                if not old & self.bit('RCC_CR_HSEON_Pos'):
                    self.log.add(('HSEON',))
                self.cr |= self.bit('RCC_CR_HSEON_Pos')
                if self.hse_works:
                    self.cr |= self.bit('RCC_CR_HSERDY_Pos')
            else:
                if self.sw == 2 or (self.sw == 3 and (self.reg[o['PLL1CFGR']] & 3) == 3):
                    self.v('HSE switched off while it is the system clock source')
                if old & self.bit('RCC_CR_HSEON_Pos'):
                    self.log.add(('HSEOFF',))
                self.cr &= ~(self.bit('RCC_CR_HSEON_Pos') | self.bit('RCC_CR_HSERDY_Pos'))
            if on('HSI'):
                self.cr |= self.bit('RCC_CR_HSION_Pos') | self.bit('RCC_CR_HSIRDY_Pos')
            if val & self.bit('RCC_CR_HSEPRE_Pos'):
                self.cr |= self.bit('RCC_CR_HSEPRE_Pos')
            else:
                self.cr &= ~self.bit('RCC_CR_HSEPRE_Pos')
            pllon = bool(val & self.bit('RCC_CR_PLL1ON_Pos'))
            if pllon and not self.pll_up:
                self.pll_start()
            elif not pllon and self.pll_up:
                if self.log.mark == 20:
                    return
                if self.sw == 3:
                    self.v('PLL1 switched off while it is the system clock')
                self.pll_up = False
                self.cr &= ~(self.bit('RCC_CR_PLL1ON_Pos') | self.bit('RCC_CR_PLL1RDY_Pos'))
                self.log.add(('PLLOFF',))
            if old & self.bit('RCC_CR_HSION_Pos') and not on('HSI') and self.sw == 0:
                self.v('HSI switched off while it is the system clock')
        elif off == o['CFGR1']:
            sw = val & 3
            if self.log.mark == 19 and sw == 0:
                self.reg[off] = val
                return
            if sw != self.sw:
                if sw == 3 and not self.pll_up:
                    self.v('SW to PLL1R with PLL1 not ready')
                if sw == 3 and not self.reg[o['PLL1CFGR']] & self.bit('RCC_PLL1CFGR_PLL1RCLKPRE_Pos'):
                    self.v('SW to PLL1R without the PLL1R pre divider set')
                if sw == 2 and not self.cr & self.bit('RCC_CR_HSERDY_Pos'):
                    self.v('SW to HSE with HSE not ready')
                if sw == 1:
                    self.v('SW reserved value')
                self.sw = sw
                self.log.add(('SW', sw))
                self.check_speed('clock switch')
            self.reg[off] = val
        elif off == o['PLL1CFGR']:
            old = self.reg[off]
            self.reg[off] = val
            if self.pll_up and (val ^ old) & ~(self.bit('RCC_PLL1CFGR_PLL1RCLKPRE_Pos') |
                                               self.bit('RCC_PLL1CFGR_PLL1RCLKPRESTEP_Pos') |
                                               self.bit('RCC_PLL1CFGR_PLL1RCLKPRERDY_Pos')):
                self.v('PLL1CFGR configuration changed while PLL1 runs')
            if (val ^ old) & self.bit('RCC_PLL1CFGR_PLL1RCLKPRE_Pos'):
                self.log.add(('PRE', 1 if val & self.bit('RCC_PLL1CFGR_PLL1RCLKPRE_Pos') else 0))
                self.check_speed('PLL1R pre divider')
        elif off == o['PLL1DIVR']:
            if self.pll_up:
                self.v('PLL1DIVR written while PLL1 runs')
            self.reg[off] = val
        else:
            self.reg[off] = val
            if off in (o['CFGR2'], o['CFGR3'], o['CFGR4']):
                self.log.add(('CFG', off, val))
                self.check_speed('bus divider')

    def pll_start(self):
        cfg = self.reg[self.o['PLL1CFGR']]
        div = self.reg[self.o['PLL1DIVR']]
        src = HSE if (cfg & 3) == 3 else HSI if (cfg & 3) == 2 else None
        m = ((cfg >> 8) & 7) + 1
        n = (div & 0x1FF) + 1
        r = ((div >> 24) & 0x7F) + 1
        if src is None:
            self.v('PLL1 started with no source selected')
            return
        if (cfg & 3) == 3 and not self.cr & self.bit('RCC_CR_HSERDY_Pos'):
            self.v('PLL1 started from HSE with HSE not ready')
            return
        vin = src // m
        vco = vin * n
        if not 4_000_000 <= vin <= 16_000_000:
            self.v(f'PLL1 input {vin} out of range')
        if not 128_000_000 <= vco <= 544_000_000:
            self.v(f'PLL1 VCO {vco} out of range')
        rge = (cfg >> 2) & 3
        if rge != (3 if vin > 8_000_000 else 0):
            self.v(f'PLL1 input range bits {rge} for input {vin}')
        if not cfg & self.bit('RCC_PLL1CFGR_PLL1REN_Pos'):
            self.v('PLL1R output not enabled')
        self.pll_up = True
        self.cr |= self.bit('RCC_CR_PLL1ON_Pos') | self.bit('RCC_CR_PLL1RDY_Pos')
        self.log.add(('PLL', 'HSE' if src == HSE else 'HSI', m, n, r, vin, vco))


def main():
    arm = shutil.which('arm-none-eabi-g++')
    try:
        from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_CODE
        from unicorn.arm_const import UC_CPU_ARM_CORTEX_M33
        from unicorn.arm_const import UC_ARM_REG_R0, UC_ARM_REG_SP, UC_ARM_REG_PC
        from elftools.elf.elffile import ELFFile
    except ImportError as e:
        print(f'NOT RUN: {e}. pip install unicorn pyelftools')
        return
    if not arm:
        print('NOT RUN: arm-none-eabi-g++ not found')
        return

    with tempfile.TemporaryDirectory(prefix='wba-clock-') as tmp:
        elf_path = build(Path(tmp))
        elf = ELFFile(open(elf_path, 'rb'))
        symtab = list(elf.get_section_by_name('.symtab').iter_symbols())
        syms = {s.name: s['st_value'] for s in symtab}
        sizes = {s.name: s['st_size'] for s in symtab}

        uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        uc.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M33)
        uc.mem_map(0x08000000, 0x200000)
        uc.mem_map(0x20000000, 0x80000)
        uc.mem_map(0xE0000000, 0x100000)
        for seg in elf.iter_segments():
            if seg['p_type'] == 'PT_LOAD' and seg['p_filesz']:
                uc.mem_write(seg['p_paddr'], seg.data())

        log = Log()
        viol = []
        clk = Clocks(log, viol)
        rcc = hdr('RCC_BASE_NS')
        pwr = hdr('PWR_BASE_NS')
        fla = hdr('FLASH_R_BASE_NS')
        plain = collections.defaultdict(int)

        def where(a):
            for name, base, size in (('RCC', rcc, 0x400), ('PWR', pwr, 0x400), ('FLASH', fla, 0x400),
                                     ('ICACHE', hdr('ICACHE_BASE_NS'), 0x400)):
                if base <= a < base + size:
                    return name, a - base
            return None, 0

        def rd(uc, off, size, base):
            a = base + off
            name, o = where(a)
            if name:
                return clk.rd(o, name)
            return plain[a]

        def wr(uc, off, size, val, base):
            a = base + off
            name, o = where(a)
            if name:
                clk.wr(o, name, val)
                return
            plain[a] = val

        for b, s in ((0x40000000, 0x40000), (0x42020000, 0x10000), (0x46000000, 0x30000)):
            uc.mmio_map(b, s, rd, b, wr, b)

        def on_mark(uc, addr, size, user):
            log.mark = uc.reg_read(UC_ARM_REG_R0)
            clk.hse_works = log.mark != 7
            clk.lse_works = log.mark != 14
            if log.mark == 29:
                clk.reg[clk.o['PLL1CFGR']] |= clk.bit('RCC_PLL1CFGR_PLL1RCLKPRE_Pos')
            if log.mark == 28:
                # HSE32 /2, PLL1 M=2, N=25.5, R=4, HCLK /2, APB1 /4.
                clk.sw = 3
                clk.cr |= clk.bit('RCC_CR_HSEPRE_Pos')
                clk.reg[clk.o['PLL1CFGR']] = 3 | (1 << 8) | (1 << 4) | (1 << 18)
                clk.reg[clk.o['PLL1DIVR']] = 24 | (3 << 24)
                clk.reg[reg_off('RCC_TypeDef', 'PLL1FRACR')] = 4096 << 3
                clk.reg[clk.o['CFGR2']] = 4 | (5 << 4)
                clk.reg[clk.o['CFGR3']] = 0
                uc.mem_write(syms['SystemCoreClock'], (123).to_bytes(4, 'little'))
            if log.mark == 14:
                # The wait of a crystal that does not start polls with usDelay: no loops
                uc.mem_write(syms['SystemMicroSecLoopCnt'], bytes(4))
            if log.mark == 1:
                # A boot loader/application's enabled two-way mode is retained.
                clk.icache_cr |= hdr('ICACHE_CR_WAYSEL')

        state = {'done': False}

        # Stop: the WFI of SystemSleep, replaced by a nop with a hook on it
        fn = syms['SystemSleep'] & ~1
        code = bytes(uc.mem_read(fn, sizes['SystemSleep']))
        wfi_at = None
        for i in range(0, len(code) - 1, 2):
            if code[i:i + 2] == b'\x30\xbf':
                wfi_at = fn + i
                uc.mem_write(wfi_at, b'\x00\xbf')
        if wfi_at is None:
            raise SystemExit('FAIL no WFI in SystemSleep')
        wfi = []

        def on_wfi(uc, addr, size, user):
            scr = int.from_bytes(uc.mem_read(0xE000ED10, 4), 'little')
            cr1 = clk.reg[('PWR', clk.po['CR1'])]
            wfi.append((log.mark, scr, cr1, clk.sysclk(), clk.acr & 0xF, clk.reg[('PWR', clk.po['SR'])]))
            if scr & 4 and cr1 & 7 == 1:
                # Stop 1: HSE32 and PLL1 stop, HSI16 is the system clock
                clk.cr &= ~(clk.bit('RCC_CR_HSEON_Pos') | clk.bit('RCC_CR_HSERDY_Pos') |
                            clk.bit('RCC_CR_PLL1ON_Pos') | clk.bit('RCC_CR_PLL1RDY_Pos'))
                clk.cr |= clk.bit('RCC_CR_HSION_Pos') | clk.bit('RCC_CR_HSIRDY_Pos')
                clk.pll_up = False
                clk.sw = 0
                clk.check_speed('wake from Stop')
                clk.hse_works = log.mark != 25

        def on_done(uc, addr, size, user):
            state['done'] = True
            uc.emu_stop()

        uc.hook_add(UC_HOOK_CODE, on_mark, begin=syms['ClkTestMark'] & ~1, end=syms['ClkTestMark'] & ~1)
        uc.hook_add(UC_HOOK_CODE, on_wfi, begin=wfi_at, end=wfi_at + 1)
        uc.hook_add(UC_HOOK_CODE, on_done, begin=syms['ClkTestDoneHook'] & ~1, end=syms['ClkTestDoneHook'] & ~1)

        vec = bytes(uc.mem_read(0x08000000, 8))
        uc.reg_write(UC_ARM_REG_SP, int.from_bytes(vec[0:4], 'little'))
        pc = int.from_bytes(vec[4:8], 'little')
        try:
            uc.emu_start(pc, 0xFFFFFFFF, count=50_000_000)
        except Exception as ex:
            raise SystemExit(f'FAIL emulator stopped at {uc.reg_read(UC_ARM_REG_PC):#x}: {ex}')
        if not state['done']:
            raise SystemExit(f'FAIL firmware did not finish, mark {log.mark}, pc {uc.reg_read(UC_ARM_REG_PC):#x}')

        res_addr = syms['g_ClkTestResult']
        n = int.from_bytes(uc.mem_read(res_addr + 4 * 191, 4), 'little', signed=True)
        res = [int.from_bytes(uc.mem_read(res_addr + 4 * i, 4), 'little', signed=True) for i in range(n)]

    errors = []
    checks = 0

    def expect(cond, msg):
        nonlocal checks
        checks += 1
        if not cond:
            errors.append(msg)

    P = log.of
    f100 = 100_000_000
    it = iter(res)

    def take(n):
        return [next(it) for _ in range(n)]

    def kinds(mark):
        return [x[0] for x in P(mark)]

    def has(mark, ev):
        return ev in P(mark)

    def writes(mark):
        return [x[1] for x in P(mark) if x[0] == 'BDCR']

    def plls(mark):
        return [x for x in P(mark) if x[0] == 'PLL']

    def hclk5_before_switch(mark):
        e = P(mark)
        h5 = [i for i, x in enumerate(e) if x[0] == 'CFG' and x[1] == clk.o['CFGR4']]
        sw = [i for i, x in enumerate(e) if x == ('SW', 3)]
        return bool(h5 and sw and h5[-1] < sw[0])

    LSI1ON = 1 << hdr('RCC_BDCR1_LSI1ON_Pos')
    LSEON = 1 << hdr('RCC_BDCR1_LSEON_Pos')
    LSESYSEN = 1 << hdr('RCC_BDCR1_LSESYSEN_Pos')
    LSEBYP = 1 << hdr('RCC_BDCR1_LSEBYP_Pos')
    LSEDRV0 = hdr('RCC_BDCR1_LSEDRV_0')
    RC, XTAL = 0, 1

    # 0 default: HSI16 into PLL1, 100 MHz, buses undivided
    r = take(6)
    expect(r == [f100] * 4 + [RC, 0], f'default {r}')
    e = P(0)
    pll = plls(0)
    expect(len(pll) == 1 and pll[0][1] == 'HSI', f'PLL setup from HSI {pll}')
    if pll:
        _, src, m, nn, rr, vin, vco = pll[0]
        expect(HSI // m * nn // rr == f100 and vco == 200_000_000, f'PLL1 settings {pll[0]}')
    k = kinds(0)
    lastws = len(k) - 1 - k[::-1].index('WS')
    expect(k.index('VOS') < lastws < k.index('PLL') < k.index('SW'), f'order of the steps {k}')
    expect(('VOS', 1) in e and ('WS', 3) in e, 'range 1 and 3 wait states for 100 MHz')
    expect(('SW', 3) in e, 'no switch to PLL1R')
    pre = [x[1] for x in e if x[0] == 'PRE']
    expect(pre and pre[-1] == 0 and 1 in pre, f'PLL1R pre divider sequence {pre}')
    expect(e[-1] == ('PRE', 0), 'pre divider not released after the switch')
    expect([x[1] for x in e if x[0] == 'ICACHE'] == [0, hdr('ICACHE_CR_EN')],
           'cold start must select direct-mapped mode before enabling ICACHE')
    expect(clk.reg[('PWR', reg_off('PWR_TypeDef', 'CR2'))] & hdr('PWR_CR2_ICRAMPDS') == 0,
           'ICACHE RAM retention not enabled')
    expect(clk.icache_cr == hdr('ICACHE_CR_EN') | hdr('ICACHE_CR_WAYSEL'),
           'enabled cache mode was not preserved across clock changes')
    expect(not any(x[0] == 'ICACHE' for mark in range(1, 28) for x in P(mark)),
           'clock changes or fallback reconfigured an enabled cache')

    # 1 crystal: HSE32 into PLL1
    r = take(6)
    expect(r == [f100] * 4 + [XTAL, HSE], f'HSE clocks {r}')
    pll = plls(1)
    expect(len(pll) == 1 and pll[0][1] == 'HSE', f'PLL setup from HSE {pll}')
    if pll:
        _, src, m, nn, rr, vin, vco = pll[0]
        expect(HSE // m * nn // rr == f100 and vco == 200_000_000 and (m, nn, rr) == (4, 25, 2),
               f'PLL1 HSE settings {pll[0]}')
    k = kinds(1)
    expect(k.index('HSEON') < k.index('PLL'), 'HSE started before PLL1')
    expect(('SW', 0) in P(1) and k.index('SW') < k.index('PLLOFF'), 'back to HSI16 before PLL1 is turned off')
    expect(hclk5_before_switch(1), 'HCLK5 divider set before the switch to PLL1R')

    # 2 CoreFreq 32 MHz with the crystal: HSE32 direct
    r = take(6)
    expect(r == [HSE] * 4 + [XTAL, HSE], f'HSE direct {r}')
    expect(not plls(2) and ('SW', 2) in P(2) and ('SW', 3) not in P(2), f'HSE direct switch {P(2)}')
    expect(('VOS', 1) in P(2) and ('WS', 0) in P(2), 'range 1 and no wait state for 32 MHz')

    # 3 CoreFreq 16 MHz: HSI16 direct, range 2
    r = take(6)
    expect(r == [HSI] * 4 + [RC, 0], f'HSI direct {r}')
    k = kinds(3)
    expect(not plls(3) and 'HSEOFF' in k and 'HSEON' not in k, f'HSI direct sequence {k}')
    e = P(3)
    expect(('VOS', 0) in e and ('WS', 1) in e and e.index(('WS', 1)) < e.index(('VOS', 0)),
           f'wait states before the lower range {e}')

    # 4 CoreFreq 50 MHz: PLL1 from HSI16
    r = take(6)
    expect(r == [50_000_000] * 4 + [RC, 0], f'50 MHz {r}')
    pll = plls(4)
    expect(len(pll) == 1 and pll[0][1] == 'HSI' and HSI // pll[0][2] * pll[0][3] // pll[0][4] == 50_000_000,
           f'50 MHz PLL {pll}')
    expect(('VOS', 1) in P(4) and ('WS', 1) in P(4), 'range 1 and 1 wait state for 50 MHz')
    expect(hclk5_before_switch(4), 'HCLK5 divider set before the switch to PLL1R')

    # 5 CoreFreq below every clock: the slowest, PLL1 at 1 MHz
    r = take(6)
    expect(r == [1_000_000] * 4 + [RC, 0], f'slowest {r}')
    pll = plls(5)
    expect(len(pll) == 1 and pll[0][3:5] == (8, 128), f'slowest PLL {pll}')
    expect(('VOS', 0) in P(5) and P(5)[-1] != ('PRE', 1) and [x for x in P(5) if x[0] == 'WS'][-1] == ('WS', 0),
           'range 2 and no wait state for 1 MHz')

    # 6 a crystal frequency the part does not take: HSI16, recorded as RC
    r = take(6)
    expect(r == [f100] * 4 + [RC, HSI], f'24 MHz crystal {r}')
    expect('HSEON' not in kinds(6), 'HSE started for a frequency the part does not take')

    # 7 crystal that does not start
    r = take(6)
    expect(r == [f100] * 4 + [RC, HSI], f'failed crystal {r}')
    k = kinds(7)
    expect('HSEON' in k and k.index('HSEON') < k.index('HSEOFF'), f'HSE stopped after the failure {k}')
    pll = plls(7)
    expect(len(pll) == 1 and pll[0][1] == 'HSI', f'fallback PLL source {pll}')

    # 8 bus prescalers at 100 MHz
    r = take(14)
    expect(r[:6] == [f100] * 4 + [XTAL, HSE], f'before the prescalers {r[:6]}')
    expect(r[6:10] == [f100, f100, f100, 0], f'prescaler results {r[6:10]}')
    expect(r[10:] == [f100] * 4, f'clocks after the prescalers {r[10:]}')

    # 9 Low power halves HCLK and each undivided APB follows it.
    r = take(13)
    expect(r == [1, 1] + [f100 // 2] * 4 + [1, 0] + [f100] * 4 + [0],
           f'power modes {r}')
    expect(kinds(9) == ['CFG', 'CFG', 'WS', 'WS', 'CFG', 'CFG'] and [x[1] for x in P(9) if x[0] == 'WS'] == [1, 3],
           f'wait states follow the AHB divider {P(9)}')

    # 10 HF clock users
    r = take(4)
    expect(r == [1, 1, f100, 0] and not P(10), f'HF clock {r} {P(10)}')

    # 11 LF RC users: started once, stopped with the last user
    r = take(4)
    expect(r == [1, 1, 0, 0], f'LF RC {r}')
    w = writes(11)
    expect(len(w) == 2 and w[-1] & LSI1ON and not w[0] & LSI1ON, f'LSI1 start {w}')
    expect(writes(111) and not writes(111)[-1] & LSI1ON and not P(112), f'LSI1 stop {writes(111)} {P(112)}')

    # 12 LF crystal
    r = take(2)
    expect(r == [1, 0], f'LF crystal {r}')
    w = writes(12)
    on = [x for x in w if x & LSEON]
    expect(on and on[0] & LSESYSEN and on[0] & LSEDRV0 and not on[0] & LSEBYP, f'LSE start {w}')
    expect(not w[-1] & (LSEON | LSESYSEN | LSEBYP), f'LSE stop {w}')

    # 13 LF external clock: bypass while the LSE is off
    r = take(1)
    expect(r == [1], f'LF clock {r}')
    w = writes(13)
    byp = [i for i, x in enumerate(w) if x & LSEBYP]
    on = [i for i, x in enumerate(w) if x & LSEON]
    expect(byp and on and byp[0] < on[0], f'bypass before the LSE start {w}')
    expect(w[-2] & LSEBYP and not w[-2] & LSEON and not w[-1] & LSEBYP, f'bypass released after the LSE stop {w}')

    # 14 LF crystal that does not start
    r = take(1)
    expect(r == [0], f'LF crystal failure {r}')
    w = writes(14)
    expect(w and not w[-1] & (LSEON | LSESYSEN | LSEBYP), f'LSE left on after the failure {w}')

    # 15 the RTC counts on the LSI1: the last Disable keeps it
    r = take(1)
    expect(r == [1], f'LF RC with RTC {r}')
    w = writes(15)
    expect(w and w[-1] & LSI1ON and writes(115)[-1] & LSI1ON, f'LSI1 stopped under the RTC {w}')

    # 16, 17 the regulator does not acknowledge the range: PLL1 not started
    for mark in (16, 17):
        r = take(6)
        expect(r == [HSI] * 4 + [RC, 0], f'range failure {mark} {r}')
        expect(not plls(mark), f'PLL started without the voltage acknowledgement at mark {mark}')
    # 18 recovery, 19 HSI switch refused, 20 PLL stop refused, 21 recovery
    r = take(6)
    expect(r == [f100] * 4 + [RC, 0], f'voltage recovery {r}')
    r = take(6)
    expect(r == [f100] * 4 + [RC, 0], f'HSI switch failure {r}')
    expect('PLLOFF' not in kinds(19), 'PLL stopped after the switch to HSI failed')
    r = take(6)
    expect(r == [HSI] * 4 + [RC, 0], f'PLL stop failure {r}')
    r = take(6)
    expect(r == [f100] * 4 + [RC, 0], f'recovery after the PLL stop failure {r}')

    # 22, 23 Stop from PLL1 on HSE32: back to the same clock
    r = take(6)
    expect(r == [f100] * 4 + [XTAL, HSE], f'before Stop {r}')
    r = take(4)
    expect(r == [f100] * 4, f'after Stop {r}')
    k = kinds(23)
    expect(k.index('HSEON') < k.index('PLL') < k.index('SW') and ('SW', 3) in P(23) and P(23)[-3:] == [('SW', 3), ('PRE', 0), ('WS', 3)],
           f'Stop restore sequence {k}')
    # 24, 25 Stop, HSE32 does not restart: HSI16
    r = take(6)
    expect(r == [f100] * 4 + [XTAL, HSE], f'before Stop with a failing HSE {r}')
    r = take(4)
    expect(r == [HSI] * 4, f'after Stop with a failing HSE {r}')
    expect('PLL' not in kinds(25) and ('SW', 3) not in P(25), f'PLL1 started without the HSE {P(25)}')
    # 26, 27 Stop in low power mode
    r = take(7)
    expect(r == [f100] * 4 + [RC, 0, 1], f'before Stop in low power {r}')
    r = take(4)
    expect(r == [50_000_000] * 4, f'after Stop in low power {r}')
    expect(len(plls(27)) == 1 and plls(27)[0][1] == 'HSI', f'Stop restore of HSI16 PLL1 {plls(27)}')

    r = take(6)
    expect(r == [25_500_000, 123, 6_375_000, 25_500_000, 25_500_000, 25_500_000],
           f'live fractional PLL1 clocks and CMSIS update {r}')

    expect(take(1) == [0], 'PLL1R switch in progress')

    # WFI: Stop 1, SLEEPDEEP, no SLEEPONEXIT, the clock before Stop, wait states, flags cleared
    expect(len(wfi) == 3, f'WFI count {len(wfi)}')
    for (mk, scr, cr1, sysclk, ws, sr), clk_hz, ws_exp in zip(wfi, (f100, f100, f100), (3, 3, 1)):
        expect(scr & 6 == 4 and cr1 & 7 == 1, f'Stop 1 at WFI of mark {mk}: SCR {scr:#x} CR1 {cr1:#x}')
        expect(sysclk == clk_hz and ws == ws_exp, f'clock {sysclk} and wait states {ws} at WFI of mark {mk}')
        expect(sr & 1 == 1, f'Stop flags not cleared before WFI of mark {mk}')

    expect(clk.max_freq <= f100, f'peak HCLK {clk.max_freq}')
    expect(0 < clk.max_hclk5 <= 32_000_000, f'peak HCLK5 {clk.max_hclk5}')
    expect(not viol, f'model violations: {viol[:6]}')
    try:
        next(it)
        expect(False, 'results not all checked')
    except StopIteration:
        pass

    for m in errors:
        print('FAIL:', m)
    if errors:
        raise SystemExit(f'STM32WBA65 clock: {len(errors)} of {checks} checks failed')
    print(f'STM32WBA65 core clock on the emulator: {checks} checks, 0 failures')
    print('Hardware not tested.')


if __name__ == '__main__':
    main()
