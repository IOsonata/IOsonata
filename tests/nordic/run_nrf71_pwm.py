#!/usr/bin/env python3
"""Check the managed PwmDemo images on the nRF7120 application core model.

Requires pyelftools and Unicorn 2. Inspect EasyDMA data at START and simulate
STOPPED. This does not measure output frequency or pin voltage.
"""
import struct

from unicorn import UC_HOOK_CODE, UC_HOOK_MEM_WRITE
from unicorn.arm_const import UC_ARM_REG_R0, UC_ARM_REG_R1

from run_nrf71_core import Board, RAM, RAM_SIZE, RETURN

PWM = (0x500D2000, 0x500D3000, 0x500D4000)
STOP, START0, START1 = 0x004, 0x010, 0x018
STOPPED, SEQSTARTED, PERIOD, LOOPSDONE = 0x104, 0x108, 0x118, 0x11C
SHORTS, INTEN = 0x200, 0x300
ENABLE, MODE, TOP, PRESCALER, DECODER, LOOP, IDLE = range(0x500, 0x51C, 4)
PSEL, PTR, MAXCNT = 0x560, 0x704, 0x708
DISCONNECTED = 1 << 31
P4 = 0x500D8800
DEV, CFG, CHANNELS, CALLBACK = (RAM + offset for offset in range(0x40000, 0x40400, 256))


class PwmBoard(Board):
    def __init__(self, mode):
        super().__init__(mode, 'PwmDemo')
        self.boot()
        # Observe only tasks and interrupt enables after startup. In Unicorn
        # 2.1.4 a write hook on an event clear can skip a Thumb IT instruction.
        self.cpu.hook_del(self.peripheral_hook)
        self.starts = []
        self.stops = []
        self.calls = []
        self.limit = None
        for base in PWM:
            self.cpu.hook_add(UC_HOOK_MEM_WRITE, self.task, begin=base, end=base + START1)
            self.cpu.hook_add(UC_HOOK_MEM_WRITE, self.interrupt_enable,
                              begin=base + INTEN + 4, end=base + INTEN + 8)
        self.cpu.mem_write(CALLBACK, b'\x70\x47')  # bx lr
        self.cpu.hook_add(UC_HOOK_CODE, self.notify, begin=CALLBACK, end=CALLBACK)

    def notify(self, cpu, addr, size, user):
        self.calls.append((cpu.reg_read(UC_ARM_REG_R0), cpu.reg_read(UC_ARM_REG_R1)))

    def interrupt_enable(self, cpu, access, addr, size, value, user):
        reg = (addr & ~0xFFF) + INTEN
        if addr == reg + 4:
            self.write(reg, self.read(reg) | value)
        else:
            self.write(reg, self.read(reg) & ~value)

    def sequence(self, base, index):
        dma = base + index * 0x24
        ptr = self.read(dma + PTR)
        assert RAM <= ptr <= RAM + RAM_SIZE - 8 and ptr % 4 == 0
        assert self.read(dma + MAXCNT) == 8
        return struct.unpack('<4H', self.cpu.mem_read(ptr, 8))

    def task(self, cpu, access, addr, size, value, user):
        base, offset = addr & ~0xFFF, addr & 0xFFF
        assert value == 1 and self.read(base + ENABLE) == 1
        if offset == STOP:
            self.stops.append(base)
            self.write(base + STOPPED, 1)
            return
        assert offset in (START0, START1)
        assert self.read(base + DECODER) == 2  # Individual
        seq = int(offset == START1)
        self.starts.append((base, seq, self.sequence(base, seq)))
        if len(self.starts) == self.limit:
            cpu.emu_stop()

    def pins(self, base):
        return tuple(self.read(base + PSEL + 4 * i) for i in range(4))


def demo(mode):
    b = PwmBoard(mode)
    base = PWM[0]
    # Two starts, then updates to channel 0 and 1 for a full sweep and wrap.
    b.limit = 2 + 2 * 102
    b.cpu.emu_start(b.sym['main'] | 1, RETURN, timeout=10000000)
    assert len(b.starts) == b.limit and b.stops == [base]
    assert b.pins(base) == (0x8A, 0x8B, DISCONNECTED, DISCONNECTED)
    assert all(b.read(P4 + 0x80 + 4 * pin) & 1 for pin in (10, 11))
    assert b.read(base + TOP) == 16000 and b.read(base + PRESCALER) == 0
    assert b.read(base + MODE) == b.read(base + LOOP) == b.read(base + SHORTS) == 0
    assert b.read(base + INTEN) == 0
    assert b.starts[:2] == [(base, 0, (0x8000 | 8000, 0x8000 | 4000, 0, 0))] * 2
    for i in range(102):
        duty = i % 101
        assert b.starts[3 + 2 * i] == (base, 0, (0x8000 | (160 * duty),
                                                0x8000 | (160 * (100 - duty)), 0, 0))


def device(mode, index):
    b = PwmBoard(mode)
    base = PWM[index]
    irq = 210 + index
    handler = 'PWM%d_IRQHandler' % (20 + index)
    assert b.read(4 * (16 + irq)) == b.sym[handler]
    # PwmCfg_t in the managed Arm build uses a byte enum and a byte bool.
    b.cpu.mem_write(CFG, struct.pack('<IIB?2xII', index, 1000, 1, True, 6, CALLBACK | 1))
    assert b.call('PWMInit', DEV, CFG)
    assert b.read(base + INTEN) == 0x42
    assert b.read(0xE000E100 + 4 * (irq // 32)) & (1 << (irq % 32))
    assert b.cpu.mem_read(0xE000E400 + irq, 1)[0] == 6 << 5
    assert b.read(base + MODE) == 1 and b.read(base + TOP) == 8000
    assert b.read(base + PTR) != b.read(base + PTR + 0x24)
    assert b.pins(base) == (DISCONNECTED,) * 4
    for port, pin in ((0, 0), (2, 0), (1, 16), (3, 12), (4, 12)):
        b.cpu.mem_write(CHANNELS, struct.pack('<5I', 0, 1, port, pin, 0))
        assert not b.call('PWMOpenChannel', DEV, CHANNELS, 1)
    assert b.pins(base) == (DISCONNECTED,) * 4
    for i, (port, pin) in enumerate(((1, 7), (3, 1), (4, 8), (4, 9))):
        b.cpu.mem_write(CHANNELS + 20 * i, struct.pack('<5I', i, 1 - i % 2, port, pin, 0))
    assert b.call('PWMOpenChannel', DEV, CHANNELS, 4)
    pins = (0x27, 0x61, 0x88, 0x89)
    assert b.pins(base) == pins and b.read(base + IDLE) == 0xA
    for i, duty in enumerate((50, 25, 100, 0)):
        assert b.call('PWMSetDutyCycle', DEV, i, duty)
    data = (0x8000 | 4000, 2000, 0x8000 | 8000, 0)
    assert b.sequence(base, 0) == b.sequence(base, 1) == data
    for ms, loops, seq in ((1, 1, 1), (5, 3, 1), (10, 5, 0), (131070, 65535, 0)):
        assert b.call('PWMStart', DEV, ms)
        assert b.starts[-1] == (base, seq, data)
        assert b.read(base + LOOP) == loops and b.read(base + SHORTS) == 0x10
        assert b.read(base + INTEN) & (4 << seq)
        assert not b.read(base + SEQSTARTED) and not b.read(base + SEQSTARTED + 4)
        b.write(base + SEQSTARTED + 4 * seq, 1)
        b.call(handler)
        assert b.calls == [(DEV, 1)] and b.read(base + INTEN) == 0x42
        b.calls.clear()
        if loops > 1:
            b.write(base + SEQSTARTED + 4 * (1 - seq), 1)
        for event, code in ((PERIOD, 2), (STOPPED, 0)):
            if event == STOPPED:
                b.write(base + LOOPSDONE, 1)
            b.write(base + event, 1)
            b.call(handler)
            assert b.read(base + event) == 0 and b.calls == [(DEV, code)]
            b.calls.clear()
    assert not b.call('PWMStart', DEV, 131071)
    assert b.call('PWMStart', DEV, 0)
    assert b.read(base + LOOP) == b.read(base + SHORTS) == 0
    assert b.call('PWMSetFrequency', DEV, 2000)
    assert b.starts[-1] == (base, 0, (0x8000 | 2000, 1000, 0x8000 | 4000, 0))
    b.call('PWMStop', DEV)
    assert b.read(base + ENABLE) == 0 and b.pins(base) == (DISCONNECTED,) * 4
    assert b.read(P4 + 4) == 1 << 9 and b.read(P4 + 8) == 1 << 8
    b.call('PWMCloseChannel', DEV, 2)
    assert b.call('PWMStart', DEV, 0)
    assert b.pins(base) == (pins[0], pins[1], DISCONNECTED, pins[3])
    b.call('PWMDisable', DEV)
    assert b.read(base + ENABLE) == 0
    assert not b.call('PWMSetFrequency', DEV, 0)
    # At 2.3 MHz, 8 MHz / 4 is closer than 8 MHz / 3.
    for hz, div, top in ((1, 7, 32767), (100, 2, 20000), (2300000, 0, 4), (0xFFFFFFFF, 0, 3)):
        assert b.call('PWMSetFrequency', DEV, hz)
        assert b.read(base + PRESCALER) == div and b.read(base + TOP) == top
        assert b.read(DEV + 4) == round((8000000 >> div) / top)


if __name__ == '__main__':
    for build in ('Debug', 'Release'):
        demo(build)
        for number in range(3):
            device(build, number)
        print(build, 'PASS PwmDemo, PWM20-22 pins, EasyDMA, rates, duty, timed start, stop and IRQ')
