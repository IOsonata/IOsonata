#!/usr/bin/env python3
"""Check the time sDelay programs on the timer and the timer it takes.

The compiled src/sdelay.cpp runs in the Arm emulator with a timer driver
fixture. The time programmed must be the delay less the start time of the
clock of the timer and less the setup time of the timer, TimerDev_t nsSetup,
in parts of 60 s at most. sDelay takes the last low power timer, the next one
down when it is held, then the high frequency timers from the first one up,
and uses the start time of the clock of the timer it takes. When it takes a
high frequency timer, the start of the low frequency clock it requested to
try the low power timers is part of the call too. TimerTest relies on that
order to measure the setup time of each timer.
"""
from pathlib import Path
import struct
import subprocess
import tempfile

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_MCLASS, UC_MODE_THUMB
from unicorn.arm_const import (UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_R0,
                              UC_ARM_REG_R1, UC_ARM_REG_SP)

ROOT = Path(__file__).resolve().parents[2]
RETURN = 0x8000

# Timer driver and clock functions: 2 low power timers, DevNo 0 and 1, and 3
# high frequency timers, DevNo 2 to 4. The trigger fires at once.
FIXTURE = r'''
#include <stdint.h>
#include "coredev/timer.h"
#include "coredev/system_core_clock.h"

extern "C" {
volatile int32_t g_Setup;
volatile uint32_t g_LfStartUs;
volatile uint32_t g_HfStartUs;
volatile uint32_t g_ProgrammedLo;
volatile uint32_t g_ProgrammedHi;
volatile uint32_t g_Parts;
volatile int32_t g_DevNo;
volatile uint32_t g_Held;
}

static uint64_t s_Programmed;

static uint64_t FixtureTrigger(TimerDev_t * const pTimer, int TrigNo, uint64_t nsPeriod,
	TIMER_TRIG_TYPE Type, TimerTrigEvtHandler_t const Handler, void * const pContext)
{
	(void)Type;

	s_Programmed += nsPeriod;
	g_ProgrammedLo = (uint32_t)s_Programmed;
	g_ProgrammedHi = (uint32_t)(s_Programmed >> 32);
	g_Parts = g_Parts + 1U;
	Handler(pTimer, TrigNo, pContext);

	return nsPeriod;
}

static void FixtureTriggerOff(TimerDev_t * const pTimer, int TrigNo)
{
	(void)pTimer;
	(void)TrigNo;
}

static bool FixturePowerOff(TimerDev_t * const pTimer)
{
	(void)pTimer;

	return true;
}

bool TimerInit(TimerDev_t * const pTimer, const TimerCfg_t * const pCfg)
{
	// A timer held by another Timer object is refused
	if (((g_Held >> pCfg->DevNo) & 1U) != 0U)
	{
		return false;
	}
	s_Programmed = 0U;
	g_DevNo = pCfg->DevNo;
	pTimer->DevNo = pCfg->DevNo;
	pTimer->Freq = 32768U;
	pTimer->nsPeriod = 30518U;
	pTimer->nsSetup = g_Setup;
	pTimer->EnableTrigger = FixtureTrigger;
	pTimer->DisableTrigger = FixtureTriggerOff;
	pTimer->PowerOff = FixturePowerOff;

	return true;
}

int TimerGetLowFreqDevCount(void) { return 2; }
int TimerGetHighFreqDevCount(void) { return 3; }
int TimerGetHighFreqDevNo(void) { return 2; }
bool SystemLowFreqClockEnable(void) { return true; }
void SystemLowFreqClockDisable(void) {}
uint32_t SystemLowFreqClockStartTime(void) { return g_LfStartUs; }
bool SystemHighFreqClockEnable(void) { return true; }
void SystemHighFreqClockDisable(void) {}
uint32_t SystemHighFreqClockStartTime(void) { return g_HfStartUs; }
'''

# Entry, arguments, nsSetup, LF and HF start time in us, the DevNo held by
# other Timer objects as a bit mask, then the result, the DevNo taken, the
# time programmed in ns and the number of parts
CASES = [
    ('sDelay', (1,), 0, 0, 0, 0, 1, 1, 1000000000, 1),
    ('sDelay', (1,), 250000, 0, 0, 0, 1, 1, 999750000, 1),
    ('sDelay', (1,), 250000, 3000, 7000, 0, 1, 1, 996750000, 1),
    ('sDelay', (1,), -40000, 0, 0, 0, 1, 1, 1000040000, 1),
    ('sDelay', (1,), 2000000000, 0, 0, 0, 1, 1, 0, 0),
    ('sDelay', (130,), 120000, 0, 0, 0, 1, 1, 129999880000, 3),
    ('sDelay', (1,), 90000, 3000, 7000, 0b00010, 1, 0, 996910000, 1),
    ('sDelay', (1,), 90000, 3000, 7000, 0b00011, 1, 2, 989910000, 1),
    ('sDelay', (1,), 90000, 3000, 7000, 0b00111, 1, 3, 989910000, 1),
    ('sDelay', (1,), 90000, 3000, 7000, 0b01011, 1, 2, 989910000, 1),
    ('sDelay', (1,), 90000, 0, 0, 0b11111, 0, -1, 0, 0),
]


def build(cpu, directory):
    image = directory / (cpu + '.elf')
    fixture = directory / 'fixture.cpp'
    fixture.write_text(FIXTURE)
    subprocess.run([
        'arm-none-eabi-g++', '-mcpu=' + cpu, '-mthumb', '-Os', '-nostdlib', '-fno-exceptions',
        '-fno-rtti', '-Iinclude', '-IARM/include', '-IARM/CMSIS/Core/Include',
        'src/sdelay.cpp', fixture, '-Wl,-e,sDelay,-Ttext=0x1000,-Tdata=0x7000',
        '-lc', '-lgcc', '-o', image], cwd=ROOT, check=True)
    return image


def check(cpu, directory):
    image = build(cpu, directory)
    with image.open('rb') as stream:
        elf = ELFFile(stream)
        segments = [(s['p_paddr'], s.data()) for s in elf.iter_segments()
                    if s['p_type'] == 'PT_LOAD' and s['p_filesz']]
        symbols = {s.name: s['st_value'] for s in elf.get_section_by_name('.symtab').iter_symbols()
                   if s.name}

    for entry, args, setup, lf, hf, held, result, devno, programmed, parts in CASES:
        arm = Uc(UC_ARCH_ARM, UC_MODE_MCLASS | UC_MODE_THUMB)
        arm.mem_map(0, 0xA000)
        # System Control Register
        arm.mem_map(0xE000E000, 0x1000)
        for address, data in segments:
            arm.mem_write(address, data)
        arm.mem_write(symbols['g_Setup'], struct.pack('<i', setup))
        arm.mem_write(symbols['g_LfStartUs'], struct.pack('<I', lf))
        arm.mem_write(symbols['g_HfStartUs'], struct.pack('<I', hf))
        arm.mem_write(symbols['g_DevNo'], struct.pack('<i', -1))
        arm.mem_write(symbols['g_Held'], struct.pack('<I', held))
        arm.reg_write(UC_ARM_REG_SP, 0x9F00)
        arm.reg_write(UC_ARM_REG_LR, RETURN | 1)
        for register, value in zip((UC_ARM_REG_R0, UC_ARM_REG_R1), args):
            arm.reg_write(register, value & 0xFFFFFFFF)
        arm.emu_start(symbols[entry] | 1, RETURN, count=20000)
        name = '%s%s nsSetup %d held 0x%x' % (entry, args, setup, held)
        assert arm.reg_read(UC_ARM_REG_PC) == RETURN, name

        def word(symbol, fmt='<I'):
            return struct.unpack(fmt, arm.mem_read(symbols[symbol], 4))[0]

        got = word('g_ProgrammedLo') | word('g_ProgrammedHi') << 32
        assert arm.reg_read(UC_ARM_REG_R0) & 0xFF == result, (name, 'result')
        assert word('g_DevNo', '<i') == devno, (name, 'DevNo', word('g_DevNo', '<i'))
        assert got == programmed, (name, 'programmed', got)
        assert word('g_Parts') == parts, (name, 'parts', word('g_Parts'))
    print(cpu, 'PASS')


if __name__ == '__main__':
    with tempfile.TemporaryDirectory() as folder:
        for core in ('cortex-m0plus', 'cortex-m4', 'cortex-m33'):
            check(core, Path(folder))
