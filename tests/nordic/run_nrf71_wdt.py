#!/usr/bin/env python3
"""Run the managed nRF7120 WdtDemo images using Unicorn 2 and pyelftools.

Observe the SysLog records before UART transmission. Model the watchdog start
and reload requests and inject timeout events. Reset timing requires hardware.
"""
import struct

from unicorn import UC_HOOK_CODE, UC_HOOK_MEM_WRITE
from unicorn.arm_const import (UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_R0,
                               UC_ARM_REG_R2, UC_ARM_REG_R3)

from run_nrf71_core import Board, RAM, RETURN

WDT = (0x50108000, 0x50109000)
TIMEOUT, INTENSET, INTENCLR = 0x100, 0x304, 0x308
RUNSTATUS, REQSTATUS, CRV, RREN, CONFIG, RR = 0x400, 0x404, 0x504, 0x508, 0x50C, 0x600
DEV = (RAM + 0x40000, RAM + 0x40100)
CFG, CALLBACK = RAM + 0x40200, RAM + 0x40300
UART = 0x500C6000


class WdtBoard(Board):
    def __init__(self, mode):
        super().__init__(mode, 'WdtDemo')
        self.starts = []
        self.reloads = []
        self.calls = []
        for i, base in enumerate(WDT):
            self.write(base + CRV, 0xFFFFFFFF)
            self.write(base + RREN, 1)
            self.write(base + CONFIG, 1)
            self.cpu.hook_add(UC_HOOK_MEM_WRITE, self.watchdog, begin=base, end=base + 0xFFF)
            assert self.read(4 * (16 + 264 + i)) == self.sym['WDT%d_IRQHandler' % (30 + i)]
        self.cpu.mem_write(CALLBACK, b'\x70\x47' * 2)  # bx lr
        self.cpu.hook_add(UC_HOOK_CODE, self.notify, begin=CALLBACK, end=CALLBACK + 2)
        self.boot()
        assert not any(WDT[0] <= addr < WDT[1] + 0x1000 for addr in self.events)

    def watchdog(self, cpu, access, addr, size, value, user):
        base, offset = addr & ~0xFFF, addr & 0xFFF
        if offset == 0:
            assert value == 1
            self.starts.append(base)
            self.write(base + RUNSTATUS, 1)
            self.write(base + REQSTATUS, self.read(base + RREN))
        elif offset in (CRV, RREN, CONFIG):
            assert self.read(base + RUNSTATUS) == 0
        elif RR <= offset < RR + 32:
            channel = (offset - RR) // 4
            assert value == 0x6E524635 and self.read(base + RUNSTATUS)
            enabled = self.read(base + RREN)
            assert enabled & (1 << channel)
            pending = self.read(base + REQSTATUS) & ~(1 << channel)
            self.write(base + REQSTATUS, pending or enabled)
            self.reloads.append((base, channel))
        else:
            assert offset in (TIMEOUT, INTENSET, INTENCLR)

    def notify(self, cpu, addr, size, user):
        self.calls.append(((addr - CALLBACK) // 2, cpu.reg_read(UC_ARM_REG_R0)))

    def init(self, index, ms, channels, sleep=False, halt=False, window=0, irq=False):
        cb = CALLBACK + 2 * index + 1 if irq else 0
        self.cpu.mem_write(CFG, struct.pack('<iIIi??2xiI', index, ms, window, channels,
                                            sleep, halt, 6, cb))
        dev = DEV[index] if index in (0, 1) else DEV[0]
        return self.call('WdtInit', dev, CFG)


def demo(mode):
    board = WdtBoard(mode)
    output = []

    def console(cpu, addr, size, user):
        length = cpu.reg_read(UC_ARM_REG_R3)
        output.append(bytes(cpu.mem_read(cpu.reg_read(UC_ARM_REG_R2), length)))
        cpu.reg_write(UC_ARM_REG_R0, length)
        cpu.reg_write(UC_ARM_REG_PC, cpu.reg_read(UC_ARM_REG_LR))
        if output[-1].startswith(b'No more reloads'):
            cpu.emu_stop()

    tx = board.sym['DeviceIntrfTx'] & ~1
    board.cpu.hook_add(UC_HOOK_CODE, console, begin=tx, end=tx)
    board.cpu.emu_start(board.sym['main'] | 1, RETURN, timeout=15000000)
    assert board.read(UART + 0x500) == 8 and board.read(UART + 0x524) == 0x10000000
    assert (board.read(UART + 0x604), board.read(UART + 0x60C)) == (32, 33)
    assert output[:2] == [b'WdtDemo\r\n', b'Watchdog timeout 2000 ms\r\n']
    assert output[2:-1] == [b'Reload %d\r\n' % i for i in range(1, 11)]
    assert output[-1] == b'No more reloads, reset in 2000 ms\r\n'
    assert board.starts == [WDT[0]] and board.reloads == [(WDT[0], 0)] * 10
    assert [board.read(WDT[0] + reg) for reg in (CRV, RREN, CONFIG)] == [65535, 1, 1]
    assert not any(WDT[1] <= addr < WDT[1] + 0x1000 for addr in board.events)
    flag = board.sym['_ZL17s_bWdtDemoTimeout']
    assert board.cpu.mem_read(flag, 1) == b'\x00'
    board.write(WDT[0] + TIMEOUT, 1)
    board.call('WDT30_IRQHandler')
    assert board.cpu.mem_read(flag, 1) == b'\x01'


def instances(mode):
    b = WdtBoard(mode)
    for i, base in enumerate(WDT):
        assert b.init(i, 1000 * (i + 1), 2 + i, sleep=i == 0, halt=i == 1, irq=True)
        assert b.read(DEV[i]) == i and b.read(DEV[i] + 8) == 2 + i
        assert b.read(base + CRV) == 32768 * (i + 1) - 1
        assert b.read(base + RREN) == (3, 7)[i] and b.read(base + CONFIG) == (1, 8)[i]
        assert not b.call('WdtRunning', DEV[i])
        assert b.read(base + INTENSET) == 1
        assert b.read(0xE000E120) & (1 << (8 + i))
        assert b.cpu.mem_read(0xE000E508 + i, 1)[0] == 6 << 5
    assert not b.starts
    for i in (1, 0):
        assert b.call('WdtStart', DEV[i]) and b.call('WdtRunning', DEV[i])
        assert b.call('WdtStart', DEV[i])
        if i == 1:
            assert not b.call('WdtRunning', DEV[0])
    assert b.starts == [WDT[1], WDT[0]]
    feeds = [(1, 2), (0, 1), (1, 0), (1, 0), (0, 0)]
    for i, channel in feeds:
        b.call('WdtReload', DEV[i], channel)
    assert b.reloads == [(WDT[i], ch) for i, ch in feeds]
    assert [b.read(base + REQSTATUS) for base in WDT] == [3, 2]
    b.call('WdtReload', DEV[1], 1)
    assert b.read(WDT[1] + REQSTATUS) == 7
    for base in WDT:
        b.write(base + TIMEOUT, 1)
    for i, base in enumerate(WDT):
        handler = 'WDT%d_IRQHandler' % (30 + i)
        b.call(handler)
        b.call(handler)
        assert not b.read(base + TIMEOUT)
        assert b.calls == [(i, DEV[i])]
        b.calls.clear()


def configuration(mode):
    b = WdtBoard(mode)
    for args in ((-1, 1, 1), (2, 1, 1), (0, 0, 1), (1, 1, -1), (1, 1, 9)):
        assert not b.init(*args)
    assert not b.init(0, 500, 1, window=100)
    assert not b.call('WdtStart', DEV[0])
    assert b.init(0, 1, 0)
    assert b.read(WDT[0] + RREN) == 1 and b.read(DEV[0] + 4) == 1
    assert b.init(0, 0xFFFFFFFF, 8)
    assert b.read(WDT[0] + RREN) == 255 and b.read(WDT[0] + CRV) == 0xFFFFFFFF
    assert b.read(DEV[0] + 4) == 131072000
    assert WDT[0] + INTENSET not in b.events
    assert b.call('WdtStart', DEV[0])
    for channel in range(8):
        b.call('WdtReload', DEV[0], channel)
    assert b.reloads == [(WDT[0], ch) for ch in range(8)]

    # A previous image enabled RR1 and RR6. The two logical channels must
    # feed those registers without reprogramming or starting the watchdog.
    base, dev = WDT[1], DEV[1]
    for offset, value in ((CRV, 16383), (RREN, 0x42), (REQSTATUS, 0x42), (CONFIG, 9), (RUNSTATUS, 1)):
        b.write(base + offset, value)
    assert b.init(1, 2000, 1) and b.call('WdtRunning', dev)
    assert b.read(dev + 4) == 500 and b.read(dev + 8) == 2
    assert b.call('WdtStart', dev) and b.starts == [WDT[0]]
    for channel in (0, 1, 2, -1):
        b.call('WdtReload', dev, channel)
    assert b.reloads[8:] == [(base, 1), (base, 6)]


if __name__ == '__main__':
    for build in ('Debug', 'Release'):
        instances(build)
        configuration(build)
        demo(build)
        print(build, 'PASS WDT30/31, reload channels, running configuration, timeout IRQ and WdtDemo')
