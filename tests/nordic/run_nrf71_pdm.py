#!/usr/bin/env python3
"""Exercise PdmMicLevel in the managed nRF7120x Debug and Release images.

Uses Unicorn 2 and pyelftools. Supply signed PCM to the addresses latched by
EasyDMA and inject PDM events. Clock timing and microphone signals need a DK.
"""
import struct

from unicorn import UC_HOOK_CODE, UC_HOOK_MEM_WRITE
from unicorn.arm_const import (UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_R0,
                               UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_SP)

from run_nrf71_core import Board, RAM, RAM_SIZE, RETURN, XO_START, XO_STOP

PDM = (0x500D0000, 0x500D1000)
STARTED, STOPPED, END, BUSERROR = 0x100, 0x104, 0x108, 0x110
INTEN, ENABLE, MODE, GAINL, GAINR, RATIO = 0x300, 0x500, 0x508, 0x518, 0x51C, 0x520
CLK, DIN, SRC, PTR, MAXCNT, DIV = 0x540, 0x544, 0x54C, 0x560, 0x564, 0x580
DEV = (RAM + 0x40000, RAM + 0x40100, RAM + 0x40200)
CFG, CALLBACK = RAM + 0x40300, RAM + 0x40400
FIFO = (RAM + 0x50000, RAM + 0x51000, RAM + 0x52000)
RX_DATA, FULL, STATE = 1, 2, 6


class PdmBoard(Board):
    def __init__(self, mode):
        super().__init__(mode, 'PdmMicLevel')
        self.boot()
        self.calls = []
        self.active = {}
        self.starts = []
        self.drain = False
        for i, base in enumerate(PDM):
            handler = self.sym['PDM%d_IRQHandler' % (20 + i)]
            assert self.read((16 + 208 + i) * 4) == handler
            assert handler != self.sym['DEF_IRQHandler']
            self.cpu.hook_add(UC_HOOK_MEM_WRITE, self.task, begin=base, end=base + 4)
        self.cpu.mem_write(CALLBACK, b'\x70\x47')  # bx lr
        self.cpu.hook_add(UC_HOOK_CODE, self.notify, begin=CALLBACK, end=CALLBACK)

    def notify(self, cpu, addr, size, user):
        self.calls.append((cpu.reg_read(UC_ARM_REG_R0), cpu.reg_read(UC_ARM_REG_R1)))
        if self.drain and self.calls[-1][1] == RX_DATA:
            # Call PdmGetSamples(pDev) directly from the RX callback.
            cpu.reg_write(UC_ARM_REG_PC, self.sym['PdmGetSamples'])

    def task(self, cpu, access, addr, size, value, user):
        base = addr & ~0xFFF
        assert value == 1 and self.read(base + ENABLE) == 1
        if addr == base:
            self.starts.append(base)
            self.latch(base)
        else:
            self.active.pop(base, None)
            self.write(base + END, 1)       # STOP may end a partial block
            self.write(base + STOPPED, 1)

    def latch(self, base):
        ptr, size = self.read(base + PTR), self.read(base + MAXCNT)
        assert RAM <= ptr <= RAM + RAM_SIZE - size and ptr % 4 == 0
        assert 0 < size <= 0x7FFF and size % 4 == 0
        self.active[base] = ptr
        self.write(base + STARTED, 1)

    def complete(self, base, value):
        ptr = self.active[base]
        size = self.read(base + MAXCNT)
        assert ptr != self.read(base + PTR)
        self.cpu.mem_write(ptr, struct.pack('<h', value) * (size // 2))
        self.write(base + END, 1)
        self.latch(base)
        return ptr

    def irq(self, base):
        # Run the vector on a separate stack, then resume the interrupted code.
        ctx = self.cpu.context_save()
        self.cpu.reg_write(UC_ARM_REG_SP, RAM + 0x60000)
        self.run(self.read((16 + 208 + PDM.index(base)) * 4))
        self.cpu.context_restore(ctx)

    def init(self, i, freq=1000000, edge=0, op=0, irq=True, block=64, count=4,
             mem=None, clk=None, din=None, gain=40, priority=6):
        pins = CFG + 64 * (i + 1)
        port = 1 if i != 1 else 3
        clk = clk or (port, 4 + 2 * i)
        din = din or (port, 5 + 2 * i)
        mem = FIFO[i] if mem is None else mem
        self.cpu.mem_write(pins, struct.pack('<iiiBBBxiiiBBBx', *clk, 0, 1, 0, 0,
                                             *din, 0, 0, 0, 0))
        # PdmCfg_t is packed, with byte enums in the Arm managed projects.
        cfg = struct.pack('<IiIBBbb?iIIII', pins, 2, freq, edge, op, gain, 48, irq,
                          priority, CALLBACK | 1, mem, 32 + count * block, block)
        self.cpu.mem_write(CFG, cfg)
        return self.call('PdmInit', DEV[i], CFG)


def demo(mode):
    b = PdmBoard(mode)
    base = PDM[0]
    out = bytearray()

    def console(cpu, addr, size, user):
        n = cpu.reg_read(UC_ARM_REG_R2)
        out.extend(cpu.mem_read(cpu.reg_read(UC_ARM_REG_R1), n))
        cpu.reg_write(UC_ARM_REG_R0, n)
        cpu.reg_write(UC_ARM_REG_PC, cpu.reg_read(UC_ARM_REG_LR))

    # Stop at the example's WFE and resume after each microphone interrupt.
    main = b.sym['main'] & ~1
    wait = main + b.cpu.mem_read(main, 512).index(b'\x20\xbf')
    write = b.sym['_write'] & ~1
    b.cpu.hook_add(UC_HOOK_CODE, console, begin=write, end=write)
    b.run(main, wait)
    assert out == b'PDM microphone, clock 1000000 Hz\r\n', out
    assert b.read(0x500C6524) == 0x10000000
    assert b.starts == [base] and b.read(base + MAXCNT) == 256
    assert (b.read(base + CLK), b.read(base + DIN)) == (36, 37)
    assert b.read(0x500D8280 + 4 * 4) & 1 and not b.read(0x500D8280 + 4 * 5) & 1
    assert b.read(base + DIV) == 32 and b.read(base + RATIO) == 2
    start = b.active[base]
    b.irq(base)
    for i in range(64):
        peak = -32768 if i == 17 else i
        assert b.complete(base, peak) == start + (i % 8) * 256
        b.irq(base)
        b.run(wait + 2, wait)
    assert out.endswith(b'PCM peak 32768 / 32768\r\nPCM peak 63 / 32768\r\n'), out


def dual(mode):
    b = PdmBoard(mode)
    a, c = PDM
    assert b.init(0, freq=1032000, op=2, edge=1)
    assert not b.init(1, clk=(1, 5)) and not b.init(1, din=(1, 4))
    assert not b.init(1, mem=FIFO[0] + 64)
    assert b.init(1, freq=1280000, op=1)
    assert not b.init(2) and not b.init(0)
    assert b.events.count(XO_START) == 1
    for i, base in enumerate(PDM):
        irq = 208 + i
        assert b.read(base + MODE) == 2 + i
        assert b.read(base + GAINL) == (40, 48)[i] and b.read(base + GAINR) == 48
        assert b.read(base + CLK) == (36, 102)[i] and b.read(base + DIN) == (37, 103)[i]
        div = (31, 25)[i]
        assert b.read(base + DIV) == div and b.read(base + SRC) == 0
        assert b.read(DEV[i] + 8) == 32000000 // div
        assert b.read(DEV[i] + 41) == 32
        assert b.call('PdmStart', DEV[i]) and b.call('PdmStart', DEV[i])
        assert b.read(base + INTEN) == 0x17
        assert b.read(0xE000E100 + 4 * (irq // 32)) & (1 << (irq % 32))
        assert b.cpu.mem_read(0xE000E400 + irq, 1)[0] == 6 << 5
        assert b.read(base + MAXCNT) == 64 and b.active[base] == FIFO[i] + 32
        b.irq(base)
        assert not b.call('PdmGetSamples', DEV[i])
    assert b.starts == [a, c] and not b.calls

    # A completed block stays valid until the caller asks for another.
    first = b.complete(a, -123)
    b.irq(a)
    assert b.call('PdmGetSamples', DEV[0]) == first
    assert not b.call('PdmGetSamples', DEV[1])
    other = b.complete(c, 456)
    b.irq(c)
    assert b.call('PdmGetSamples', DEV[1]) == other
    assert b.calls == [(DEV[0], RX_DATA), (DEV[1], RX_DATA)]
    for i in range(2):
        b.complete(a, i)
        b.irq(a)
    assert b.calls[-1] == (DEV[0], FULL) and a not in b.active
    assert b.read(first) == 0xFF85FF85 and b.read(other) == 0x01C801C8
    assert b.read(a + INTEN) == 0 and b.read(c + INTEN) == 0x17
    assert not b.call('PdmGetSamples', DEV[0]) and b.call('PdmStart', DEV[0])
    b.irq(a)
    b.write(a + END, 1)
    b.write(a + BUSERROR, 1)
    b.irq(a)
    assert b.calls[-1] == (DEV[0], STATE) and a not in b.active
    assert b.call('PdmStart', DEV[0])
    b.call('PdmPowerOff', DEV[0])
    assert b.read(a + ENABLE) == 0 and b.read(a + PTR) == 0
    assert b.read(a + CLK) == b.read(a + DIN) == 0xFFFFFFFF
    assert XO_STOP not in b.events and not b.call('PdmStart', DEV[0])
    assert not b.init(2, mem=FIFO[1])  # Check PDM21 even when PDM20 is free.
    assert b.init(2) and b.call('PdmStart', DEV[2]) and b.starts[-1] == a
    b.call('PdmPowerOff', DEV[2])
    assert XO_STOP not in b.events
    b.call('PdmDisable', DEV[1])
    assert b.events.count(XO_STOP) == 1 and not b.call('PdmStart', DEV[1])
    b.call('PdmPowerOff', DEV[1])
    assert b.events.count(XO_STOP) == 1 and not b.active


def interrupts(mode):
    b = PdmBoard(mode)
    base = PDM[0]
    assert b.init(0, count=3) and b.call('PdmStart', DEV[0])
    b.irq(base)
    b.drain = True
    for i in range(15):
        # Service END and the next STARTED together or in either order.
        ptr = b.complete(base, i)
        assert ptr == FIFO[0] + 32 + (i % 3) * 64
        if i % 3:
            later = END if i % 3 == 1 else STARTED
            b.write(base + later, 0)
            b.irq(base)
            b.write(base + later, 1)
        b.irq(base)
        assert b.read(base + PTR) != b.active[base]
    assert b.calls == [(DEV[0], RX_DATA)] * 15
    b.call('PdmStop', DEV[0])
    b.irq(base)
    assert len(b.calls) == 15 and not b.call('PdmGetSamples', DEV[0])
    # An unserviced first STARTED can let DMA reuse the same block.
    assert b.call('PdmStart', DEV[0])
    b.write(base + END, 1)
    b.irq(base)
    assert b.calls[-1] == (DEV[0], FULL) and not b.call('PdmGetSamples', DEV[0])
    b.call('PdmPowerOff', DEV[0])


def polling(mode):
    b = PdmBoard(mode)
    a = PDM[0]
    for bad in ({'count': 2}, {'block': 0}, {'block': 6}, {'block': 32768},
                {'mem': 0x1000}, {'mem': RAM + RAM_SIZE - 32}, {'mem': FIFO[0] + 2},
                {'clk': (1, 16)}, {'clk': (0, 1)}, {'din': (1, 4)},
                {'din': (3, 12)}, {'edge': 2}, {'op': 3}, {'priority': 8}, {'gain': 81}):
        assert not b.init(0, **bad), bad
    assert XO_START not in b.events
    for freq, div in [(1, 126), (0xFFFFFFFF, 4), (0, 32)]:
        assert b.init(0, freq=freq, irq=False, count=3, op=1, edge=1)
        assert b.read(a + DIV) == div and b.read(a + MODE) == 1
        assert b.call('PdmStart', DEV[0]) and b.read(a + INTEN) == 0
        assert not b.call('PdmGetSamples', DEV[0])
        for i in range(12):
            ptr = b.complete(a, i)
            assert b.call('PdmGetSamples', DEV[0]) == ptr == FIFO[0] + 32 + (i % 3) * 64
        b.call('PdmStop', DEV[0])
        assert not b.call('PdmGetSamples', DEV[0]) and not b.calls
        b.call('PdmPowerOff', DEV[0])


if __name__ == '__main__':
    for config in ('Debug', 'Release'):
        demo(config)
        dual(config)
        interrupts(config)
        polling(config)
        print(config, 'PASS PdmMicLevel peaks, PDM20/21, EasyDMA, polling and fault recovery')
