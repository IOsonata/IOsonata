#!/usr/bin/env python3
"""Exercise the managed nRF7120x AdcDemo images in Debug and Release.

Requires Unicorn 2 and pyelftools. Supply signed samples to EasyDMA and
simulate events. Real voltages, acquisition times and interrupt latency
require a board.
"""
import math
import struct

from unicorn import UC_HOOK_CODE, UC_HOOK_MEM_WRITE
from unicorn.arm_const import (UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_R0,
                               UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_SP)

from run_nrf71_core import Board, RAM, RAM_SIZE, RETURN

ADC = 0x500D5000
STARTED, END, CALIBRATED, STOPPED = ADC + 0x100, ADC + 0x104, ADC + 0x110, ADC + 0x114
INTEN, ENABLE, CH = ADC + 0x300, ADC + 0x500, ADC + 0x510
BURST, RESOLUTION, OVERSAMPLE, SAMPLERATE = ADC + 0x5E8, ADC + 0x5F0, ADC + 0x5F4, ADC + 0x5F8
PTR, MAXCNT, AMOUNT = ADC + 0x62C, ADC + 0x630, ADC + 0x634
REF, CFG, CHANNELS, OUT, FIFO, EVENT = (RAM + offset for offset in range(0x40000, 0x40600, 256))


def channel(index, pos, neg=-1, gain=2, ref=0, acq=10, fifo=0):
    return struct.pack('<12i', index, ref, int(neg >= 0), gain, acq, 0,
                       pos, 0, neg, 0, 128 if fifo else 0, fifo)


class AdcBoard(Board):
    def __init__(self, mode):
        super().__init__(mode, 'AdcDemo')
        self.boot()
        assert self.read((16 + 213) * 4) == self.sym['SAADC_IRQHandler']
        self.adc = self.sym['_ZL5s_Adc']
        self.calls = []
        self.tasks = []
        self.fault = None
        self.samples = None
        self.cpu.hook_add(UC_HOOK_MEM_WRITE, self.task, begin=ADC, end=ADC + 0x308)
        self.cpu.mem_write(EVENT, b'\x70\x47')      # return from DevEvtHandler
        self.cpu.hook_add(UC_HOOK_CODE, self.notify, begin=EVENT, end=EVENT)

    def notify(self, cpu, addr, size, user):
        self.calls.append((cpu.reg_read(UC_ARM_REG_R0), cpu.reg_read(UC_ARM_REG_R1)))

    def task(self, cpu, access, addr, size, value, user):
        if addr == INTEN + 4:
            self.write(INTEN, self.read(INTEN) | value)
        elif addr == INTEN + 8:
            self.write(INTEN, self.read(INTEN) & ~value)
        if addr > ADC + 12 or value != 1:
            return
        assert self.read(ENABLE) == 1
        self.tasks.append(addr - ADC)
        if addr == ADC + 12:
            if self.fault != 'calibrate':
                self.write(CALIBRATED, 1)
        elif addr == ADC + 8:
            if self.fault != 'stop':
                self.write(STOPPED, 1)
        elif addr == ADC:
            ptr, length = self.read(PTR), self.read(MAXCNT)
            assert RAM <= ptr <= RAM + RAM_SIZE - length and ptr % 4 == 0
            assert length > 0 and length % 2 == 0
            if self.fault != 'start':
                self.write(STARTED, 1)
        elif addr == ADC + 4 and self.samples is not None:
            self.complete(*self.samples)

    def complete(self, *samples):
        data = struct.pack('<%dh' % len(samples), *samples)
        assert len(data) <= self.read(MAXCNT)
        self.cpu.mem_write(self.read(PTR), data)
        self.write(AMOUNT, len(data))
        self.write(END, 1)

    def method(self, name, *args):
        # The firmware has bounded polling loops on missing hardware events.
        # Allow those paths to finish before checking their return values.
        entry = self.sym['_ZN8AdcnRF71' + name]
        self.cpu.reg_write(UC_ARM_REG_SP, self.read(0) - 32)
        self.cpu.reg_write(UC_ARM_REG_LR, RETURN | 1)
        for i, arg in enumerate((self.adc,) + args):
            self.cpu.reg_write(UC_ARM_REG_R0 + i, arg)
        self.cpu.emu_start(entry | 1, RETURN, count=25000000)
        assert self.cpu.reg_read(UC_ARM_REG_PC) == RETURN, name
        return self.cpu.reg_read(UC_ARM_REG_R0)

    def init(self, continuous=0, rate=0, oversample=0, interrupt=0, bits=12):
        self.cpu.mem_write(REF, struct.pack('<ifiifi', 0, 1.024, -1, 2, 1.25, -1))
        self.cpu.mem_write(CFG, struct.pack('<10I', continuous, REF, 2, 0, bits, rate,
                                            oversample, interrupt, 5, EVENT | 1))
        return self.method('4InitERK12__ADC_ConfigP5TimerP11DeviceIntrf', CFG, 0, 0)

    def open(self, *channels):
        self.cpu.mem_write(CHANNELS, b''.join(channels))
        return self.method('11OpenChannelEPK20__ADC_Channel_Configi', CHANNELS, len(channels))

    def result(self, index, chan, volts, stamp):
        ts, n, v = struct.unpack('<Iif', self.cpu.mem_read(OUT + 12 * index, 12))
        assert (ts, n) == (stamp, chan) and math.isclose(v, volts, abs_tol=1e-6), (ts, n, v)


def demo(mode):
    board = AdcBoard(mode)
    board.samples = (1024, 3072)
    out = bytearray()

    def console(cpu, addr, size, user):
        length = cpu.reg_read(UC_ARM_REG_R2)
        out.extend(cpu.mem_read(cpu.reg_read(UC_ARM_REG_R1), length))
        cpu.reg_write(UC_ARM_REG_R0, length)
        cpu.reg_write(UC_ARM_REG_PC, cpu.reg_read(UC_ARM_REG_LR))
        if b'input 4 ' in out and out.endswith(b'\n'):
            cpu.emu_stop()

    write = board.sym['_write'] & ~1
    board.cpu.hook_add(UC_HOOK_CODE, console, begin=write, end=write)
    board.cpu.emu_start(board.sym['main'] | 1, RETURN, count=10000000)
    assert b'input 3 0.512 V, input 4 1.536 V' in out, out
    assert board.tasks == [12, 0, 8, 0, 4], board.tasks
    assert board.read(CH) == 0x40000003 and board.read(CH + 16) == 0x40000004
    assert board.read(CH + 8) == 0x704F0400
    assert board.read(BURST) == 1 and board.read(OVERSAMPLE) == 2
    assert board.read(0x500C6524) == 0x10000000
    print(mode, 'AdcDemo calibration, AIN3 and AIN4 PASS')


def scan(mode):
    b = AdcBoard(mode)
    assert b.init(oversample=8) and not b.method('15StartConversionEv')
    assert b.open(channel(7, 13, 8, 0x100), channel(1, 5, ref=1))
    assert b.read(CH + 16) == 0x40000006             # AIN5 skips P0.05
    assert b.read(CH + 112) == 0x40000405            # AIN13 on P4.05
    assert b.read(CH + 116) == 0x40000400
    assert b.read(0x5010A080 + 6 * 4) == 2 and b.read(0x500D8880 + 5 * 4) == 2
    assert b.read(OVERSAMPLE) == 3 and b.read(BURST) == 1
    for invalid in (channel(8, 0), channel(1, 16), channel(2, 13, 13),
                    channel(2, 6, gain=6), channel(2, 6, ref=2), channel(2, 6, acq=41)):
        assert not b.open(channel(6, 0), invalid) and b.read(CH + 96) == 0
    assert not b.open(channel(1, 2), channel(1, 0))
    assert not b.method('10UpdateDataEv')
    assert b.method('15StartConversionEv') and b.read(MAXCNT) == 4
    assert not b.method('15StartConversionEv') and not b.method('9CalibrateEv')
    assert not b.open(channel(2, 0))
    b.complete(2048, -1024)
    assert b.method('10UpdateDataEv')
    assert b.method('4ReadEP17__ADC_Data_Packeti', OUT, 2) == 2
    b.result(0, 1, 1.25, 1)
    b.result(1, 7, -0.512, 1)
    assert not b.method('10UpdateDataEv') and not b.method('4ReadEiP17__ADC_Data_Packet', 7, OUT)
    b.method('12CloseChannelEi', 1)
    assert b.read(CH + 16) == 0
    assert b.method('10ResolutionEt', 14) == 14 and b.read(RESOLUTION) == 3
    assert b.method('15StartConversionEv') and b.read(MAXCNT) == 2
    b.complete(4096)
    assert b.method('4ReadEiP17__ADC_Data_Packet', 7, OUT)
    b.result(0, 7, 0.512, 2)
    b.method('7DisableEv')
    assert not b.read(ENABLE) and not b.read(CH + 112) and not b.method('15StartConversionEv')
    assert b.method('6EnableEv') and b.read(CH + 112) == 0x40000405
    assert b.method('9CalibrateEv')
    assert b.open(channel(7, 14, 15))
    assert b.read(CH + 112) == 0xc0020000 and b.read(CH + 116) == 0x80002000
    b.method('8PowerOffEv')
    assert not b.read(ENABLE) and not b.method('6EnableEv')
    print(mode, 'SAADC scan, scaling, sparse channels and disable/enable PASS')


def inputs(mode):
    b = AdcBoard(mode)
    assert b.init()
    for ain, pin in enumerate((0, 1, 2, 3, 4, 6, 7, 8, 0x400, 0x401, 0x402, 0x403, 0x404, 0x405)):
        assert b.open(channel(0, ain))
        assert b.read(CH) == 0x40000000 | pin
    for gain, code, volts in ((0x203, 0, 0.768), (0x100, 1, 0.512), (0x200, 2, 0.256),
                              (0x400, 3, 0.128), (2, 4, 1.024)):
        assert b.open(channel(0, 0, gain=gain))
        assert (b.read(CH + 8) >> 8) & 7 == code
        assert b.method('15StartConversionEv')
        b.complete(2048)
        assert b.method('4ReadEiP17__ADC_Data_Packet', 0, OUT)
        assert math.isclose(struct.unpack('<f', b.cpu.mem_read(OUT + 8, 4))[0], volts, abs_tol=1e-6)
    print(mode, 'SAADC 14 external inputs and five gains PASS')


def continuous(mode):
    b = AdcBoard(mode)
    assert b.init(continuous=1, rate=10000000, interrupt=1)
    assert b.open(channel(4, 9, fifo=FIFO))
    assert b.method('15StartConversionEv')
    assert b.read(SAMPLERATE) == 0x1000 | 1600 and b.read(INTEN) == 2
    addresses = []
    for sample in (512, 1024, 1536):
        addresses.append(b.read(PTR))
        b.complete(sample)
        b.call('SAADC_IRQHandler')
    assert addresses[0] == addresses[2] != addresses[1]
    assert b.calls == [(b.adc, 0)] * 3
    b.method('14StopConversionEv')
    assert not b.read(INTEN) and not b.read(PTR) and not b.read(MAXCNT)
    for i in range(1, 4):
        assert b.method('4ReadEiP17__ADC_Data_Packet', 4, OUT)
        b.result(0, 4, 0.256 * i, i)
    assert not b.method('10UpdateDataEv')
    assert b.open(channel(6, 1))
    assert not b.method('15StartConversionEv')  # internal timer cannot scan
    assert b.method('4RateEm', 0) == 0
    assert b.method('15StartConversionEv') and b.read(MAXCNT) == 4
    b.complete(1024, 2048)
    b.call('SAADC_IRQHandler')
    assert b.read(STARTED) and b.read(INTEN) == 3
    b.call('SAADC_IRQHandler')
    assert b.tasks[-2:] == [0, 4] and b.read(INTEN) == 2
    assert b.method('4ReadEP17__ADC_Data_Packeti', OUT, 2) == 2
    b.result(0, 4, 0.512, 4)
    b.result(1, 6, 1.024, 4)
    b.method('14StopConversionEv')
    b.call('SAADC_IRQHandler')
    assert len(b.calls) == 4
    print(mode, 'SAADC timer, scan restart, IRQ, FIFO and alternating buffers PASS')


def errors(mode):
    b = AdcBoard(mode)
    assert not b.init(oversample=3) and not b.init(bits=9)
    b.fault = 'calibrate'
    assert not b.init() and not b.read(ENABLE)
    b.fault = None
    assert b.init() and b.open(channel(2, 0), channel(3, 2))
    b.fault = 'start'
    assert not b.method('15StartConversionEv') and not b.read(PTR)
    b.fault = None
    assert b.method('15StartConversionEv')
    b.complete(1234)                            # short EasyDMA transfer
    assert not b.method('10UpdateDataEv') and not b.read(PTR)
    assert b.method('15StartConversionEv')
    assert not b.method('4ReadEP17__ADC_Data_Packeti', OUT, 2) and not b.read(PTR)
    assert b.method('15StartConversionEv')
    b.fault = 'stop'
    b.method('14StopConversionEv')
    assert not b.read(ENABLE) and not b.read(MAXCNT)
    b.fault = None
    assert b.init(interrupt=1) and b.open(channel(0, 3))
    assert b.method('15StartConversionEv')
    b.complete(2048)
    b.call('SAADC_IRQHandler')
    assert b.calls == [(b.adc, 0)] and b.method('4ReadEiP17__ADC_Data_Packet', 0, OUT)
    b.result(0, 0, 1.024, 1)
    print(mode, 'SAADC timeouts, short transfers and recovery PASS')


if __name__ == '__main__':
    for config in ('Debug', 'Release'):
        demo(config)
        scan(config)
        inputs(config)
        continuous(config)
        errors(config)
