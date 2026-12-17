#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Execute C6 Wi-Fi timers with production Timer, IRQ and foreground queue code.

The Timer Group counter, alarm and clock registers are modeled; this does not
measure interrupt latency or radio timing on hardware. The existing event test
builder supplies the pinned pp archive for the synchronous wait integration.
"""
import argparse
from pathlib import Path
import struct
import tempfile

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_RISCV, UC_MODE_RISCV32, UC_HOOK_CODE, UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE
from unicorn.riscv_const import (UC_RISCV_REG_A0, UC_RISCV_REG_A1, UC_RISCV_REG_PC,
                                UC_RISCV_REG_RA, UC_RISCV_REG_SP, UC_RISCV_REG_MSTATUS,
                                UC_RISCV_REG_MCAUSE, UC_RISCV_REG_MEPC)
import run_wifi_events as events

ROOT = Path(__file__).resolve().parents[2]
STOP = 0x10f000
TIMG = (0x60008000, 0x60009000)
MATRIX = 0x60010000
PLIC = 0x20001000
SUPPORT = r'''
#include "coredev/timer.h"
#include "coredev/interrupt.h"
#include "net/wifi.h"
extern "C" {
uint32_t timer_objects[ESP32_WIFI_TIMER_COUNT + 1][5];
uint32_t timer_hits[ESP32_WIFI_TIMER_COUNT + 1];
uint32_t timer_trace[256];
uint32_t timer_calls;
uint32_t timer_other_calls;
uint32_t timer_callback_mask;
uint32_t timer_action;
uint32_t timer_isr;
uint32_t timer_clock_users;
void *timer_completion;
TimerDev_t timer_other;
bool timer_from_isr(void) { return timer_isr != 0; }
bool SystemHighFreqClockEnable(void) { timer_clock_users++; return true; }
void SystemHighFreqClockDisable(void) { timer_clock_users--; }
void timer_callback(void *p)
{
    uint32_t id = (uintptr_t)p;
    uint32_t action = timer_action;
    timer_hits[id]++;
    timer_trace[timer_calls++ % 256] = id;
    __asm volatile("csrr %0, mstatus" : "=r"(timer_callback_mask));
    timer_action = 0;
    if (action == 1) test_ops._timer_disarm(timer_objects[id]);
    if (action == 2) test_ops._timer_arm_us(timer_objects[id], 100, false);
    if (action == 3) {
        test_ops._timer_done(timer_objects[id]);
        test_ops._timer_setfn(timer_objects[id], (void *)timer_callback, p);
        test_ops._timer_arm_us(timer_objects[id], 200, false);
    }
    if (action == 4) test_ops._semphr_give(timer_completion);
}
void timer_other_callback(void *) { timer_other_calls++; }
int timer_start(int dev)
{
    TimerCfg_t cfg = { dev, TIMER_CLKSRC_DEFAULT, 1000000, 1, nullptr, false };
    test_ops._is_from_isr = timer_from_isr;
    return Esp32WifiTimerInit(&test_ops, &cfg);
}
int timer_occupy(int dev)
{
    TimerCfg_t cfg = { dev, TIMER_CLKSRC_DEFAULT, 1000000, 1, nullptr, false };
    return TimerInit(&timer_other, &cfg);
}
int timer_stop(void) { return Esp32WifiTimerShutdown(); }
int timer_status(void) { return Esp32WifiTimerStatus(); }
void timer_set(uint32_t id, uint32_t arg) {
    test_ops._timer_setfn(timer_objects[id], (void *)timer_callback, (void *)arg);
}
void timer_replace(uint32_t id) {
    test_ops._timer_setfn(timer_objects[id], (void *)timer_other_callback, nullptr);
}
void timer_arm(uint32_t id, uint32_t us, bool repeat) {
    test_ops._timer_arm_us(timer_objects[id], us, repeat);
}
void timer_arm_ms(uint32_t id, uint32_t ms, bool repeat) {
    test_ops._timer_arm(timer_objects[id], ms, repeat);
}
void timer_disarm(uint32_t id) { test_ops._timer_disarm(timer_objects[id]); }
void timer_done(uint32_t id) { test_ops._timer_done(timer_objects[id]); }
int64_t timer_time(void) { return test_ops._esp_timer_get_time(); }
void timer_process(void) { Esp32WifiTimerProcess(); }
}
'''
ROOTS = ('timer_start', 'timer_occupy', 'timer_stop', 'timer_status', 'timer_set',
         'timer_replace', 'timer_arm', 'timer_arm_ms', 'timer_disarm', 'timer_done',
         'timer_time', 'timer_process', 'RISCV_TrapHandler')


class Machine:
    def __init__(self, path, start=True):
        self.cpu = Uc(UC_ARCH_RISCV, UC_MODE_RISCV32)
        self.cpu.mem_map(0x1000, 0x110000)
        self.cpu.mem_map(0x60000000, 0xa0000)
        self.cpu.mem_map(PLIC, 0x1000)
        self.now = 0
        self.origin = [0, 0]
        self.inject = None
        self.interrupted = None
        with path.open('rb') as stream:
            elf = ELFFile(stream)
            for segment in elf.iter_segments():
                if segment['p_type'] == 'PT_LOAD':
                    self.cpu.mem_write(segment['p_vaddr'], segment.data())
            self.symbols = {s.name: s['st_value'] for s in elf.get_section_by_name('.symtab')
                            .iter_symbols() if s.name and s['st_shndx'] != 'SHN_UNDEF'}
        self.arm_entry = next(value for name, value in self.symbols.items() if 'Esp32EnableTrigger' in name)
        self.cpu.hook_add(UC_HOOK_CODE, self.code)
        self.cpu.hook_add(UC_HOOK_MEM_READ, self.read)
        self.cpu.hook_add(UC_HOOK_MEM_WRITE, self.write)
        self.cpu.reg_write(UC_RISCV_REG_MSTATUS, 8)
        assert self.call('test_bridge_init') == 1
        if start:
            before = bytes(self.cpu.mem_read(self.symbols['test_ops'], 480))
            assert self.call('timer_start', 0) == 1
            after = bytes(self.cpu.mem_read(self.symbols['test_ops'], 480))
            changed = {offset + i for offset in (28, 224, 228, 232, 236, 240, 264) for i in range(4)}
            assert all(x == y for i, (x, y) in enumerate(zip(before, after)) if i not in changed)
            assert self.call('timer_start', 0) == 0

    def code(self, cpu, address, size, _):
        assert address != 0, 'executed unresolved radio dependency'
        if self.inject and address == self.arm_entry and cpu.reg_read(UC_RISCV_REG_MSTATUS) & 8:
            self.interrupted, self.inject = self.inject, None
            cpu.emu_stop()

    def read(self, cpu, access, address, size, value, _):
        if address == events.SYSTIMER + 4:
            cpu.mem_write(address, struct.pack('<I', 1 << 29))
        for i, base in enumerate(TIMG):
            if address == base + 0xc:
                config = self.word(base)
                divider = (config >> 13) & 0xffff or 65536
                ticks = (self.now - self.origin[i]) * 80 // divider
                cpu.mem_write(base + 4, struct.pack('<II', ticks & 0xffffffff, ticks >> 32))
                cpu.mem_write(address, bytes(4))

    def write(self, cpu, access, address, size, value, _):
        if address == events.SYSTIMER + 4:
            assert value == 1 << 30
            ticks = self.now * 16
            cpu.mem_write(events.SYSTIMER + 0x40,
                          struct.pack('<II', ticks >> 32, ticks & 0xffffffff))
        for i, base in enumerate(TIMG):
            if address == base + 0x20:
                self.origin[i] = self.now
            if address == base + 0x7c:
                cpu.mem_write(base + 0x78, bytes(4))

    def word(self, address, offset=0):
        if isinstance(address, str):
            address = self.symbols[address]
        return struct.unpack('<I', self.cpu.mem_read(address + offset, 4))[0]

    def put(self, address, value):
        if isinstance(address, str):
            address = self.symbols[address]
        self.cpu.mem_write(address, struct.pack('<I', value))

    def call(self, function, *args, wide=False, stack=0x100000):
        self.cpu.reg_write(UC_RISCV_REG_SP, stack)
        self.cpu.reg_write(UC_RISCV_REG_RA, STOP)
        for i, arg in enumerate(args):
            self.cpu.reg_write(UC_RISCV_REG_A0 + i, arg & 0xffffffff)
        address = self.symbols[function]
        while True:
            self.cpu.emu_start(address, STOP, count=1500000)
            if not self.interrupted:
                break
            request, self.interrupted = self.interrupted, None
            context = self.cpu.context_save()
            self.cpu.reg_write(UC_RISCV_REG_MSTATUS, 0)
            self.put('timer_isr', 1)
            self.call('timer_arm', *request, stack=0xf0000)
            self.put('timer_isr', 0)
            self.cpu.context_restore(context)
            address = self.cpu.reg_read(UC_RISCV_REG_PC)
        assert self.cpu.reg_read(UC_RISCV_REG_PC) == STOP, function + ' did not return'
        low = self.cpu.reg_read(UC_RISCV_REG_A0)
        return low | (self.cpu.reg_read(UC_RISCV_REG_A1) << 32) if wide else low

    def drain(self):
        for _ in range(20):
            if not self.call('test_app_pending'):
                return
            self.call('test_app_exec')
        raise AssertionError('foreground queue did not drain')

    def alarm(self, dev=0):
        base = TIMG[dev]
        return self.word(base + 0x10) | self.word(base + 0x14) << 32

    def advance(self, us, dev=0):
        self.now += us
        base = TIMG[dev]
        config = self.word(base)
        divider = (config >> 13) & 0xffff or 65536
        ticks = (self.now - self.origin[dev]) * 80 // divider
        if config & (1 << 10) and ticks >= self.alarm(dev):
            self.put(base, config & ~(1 << 10))  # single-shot alarm clears in hardware
            self.put(base + 0x78, 1)
            self.cpu.reg_write(UC_RISCV_REG_MCAUSE, 0x80000000 | (10 + dev))
            self.cpu.reg_write(UC_RISCV_REG_MEPC, STOP)
            self.cpu.reg_write(UC_RISCV_REG_MSTATUS, 0x1880)
            self.call('RISCV_TrapHandler')
            assert self.cpu.reg_read(UC_RISCV_REG_MSTATUS) & 8

    def set(self, id):
        self.call('timer_set', id, id)

    def hits(self, id):
        return self.word('timer_hits', id * 4)


def check(elf):
    m = Machine(elf)
    m.set(0)
    m.call('timer_set', 0, 17)
    m.call('timer_replace', 0)
    m.call('timer_arm', 0, 1000, 0)
    m.drain()
    assert m.alarm() == 1000 and m.word('timer_calls') == 0
    m.advance(999)
    m.drain()
    assert m.word('timer_calls') == 0
    m.advance(1)
    assert m.word('timer_calls') == 0  # Hardware ISR only queued work.
    m.drain()
    assert m.hits(0) == 1 and m.hits(17) == 0 and m.word('timer_other_calls') == 0
    assert m.word('timer_callback_mask') & 8
    m.call('timer_arm', 0, 0, 0)
    m.drain()
    assert m.hits(0) == 2

    # Deadline order, equal-deadline insertion order, rearm replacing the alarm.
    for id in (1, 2, 3):
        m.set(id)
    m.call('timer_arm', 1, 300, 0)
    m.call('timer_arm', 2, 100, 0)
    m.call('timer_arm', 3, 100, 0)
    m.drain()
    m.advance(300)
    m.drain()
    assert [m.word('timer_trace', i * 4) for i in (2, 3, 4)] == [2, 3, 1]
    m.call('timer_arm', 1, 100, 0)
    m.drain()
    m.advance(100)
    m.call('timer_disarm', 1)  # Cancel before the queued callback runs.
    m.drain()
    assert m.hits(1) == 1
    m.call('timer_arm', 1, 100, 0)
    m.call('timer_arm', 1, 500, 0)
    m.drain()
    assert m.alarm() == m.now + 500

    # Periodic catch-up keeps each expiration and yields after 32 callbacks.
    m.call('timer_disarm', 1)
    m.call('timer_arm', 2, 100, 1)
    m.drain()
    before = m.hits(2)
    m.advance(10000)
    m.call('timer_process')
    assert m.hits(2) == before + 32
    m.drain()
    assert m.hits(2) == before + 100 and m.alarm() == m.now + 100
    m.put('timer_action', 1)
    m.advance(100)
    m.drain()
    assert m.hits(2) == before + 101 and not (m.word(TIMG[0]) & (1 << 10))
    m.call('timer_arm', 2, 0, 1)
    m.drain()
    assert m.alarm() == m.now + 50
    m.call('timer_disarm', 2)
    m.drain()

    # A callback can rearm itself, or release and create the same timer again.
    for action, delay in ((2, 100), (3, 200)):
        m.put('timer_action', action)
        m.call('timer_arm', 3, 0, 0)
        m.drain()
        assert m.alarm() == m.now + delay
        before = m.hits(3)
        m.advance(delay)
        m.drain()
        assert m.hits(3) == before + 1

    # Full application queue: the default status hook retries automatically.
    assert m.call('test_fill_app') > 0
    m.call('timer_arm', 0, 0, 0)
    before = m.hits(0)
    m.drain()
    assert m.hits(0) == before + 1

    # Synchronous station waits service timers but never unrelated app work.
    completion = m.call('test_completion_create', 1, 0)
    m.put('timer_completion', completion)
    m.put('timer_action', 4)
    m.call('test_fill_app')
    before = m.word('test_unrelated_count')
    m.call('timer_arm', 0, 0, 0)
    assert m.call('test_completion_take', completion, 1) == 1
    assert m.word('test_unrelated_count') == before
    m.drain()

    # Native saved-state behavior when the MAC IRQ arms or disarms a timer.
    m.cpu.reg_write(UC_RISCV_REG_MSTATUS, 0)
    m.put('timer_isr', 1)
    m.call('timer_arm', 0, 500, 0)
    m.call('timer_disarm', 0)
    assert m.cpu.reg_read(UC_RISCV_REG_MSTATUS) == 0
    m.put('timer_isr', 0)
    m.cpu.reg_write(UC_RISCV_REG_MSTATUS, 8)
    m.drain()

    # 64-bit microsecond time and the full uint32 millisecond range.
    m.advance((1 << 32) + 1234)
    assert m.call('timer_time', wide=True) == m.now
    m.call('timer_arm_ms', 0, 0xffffffff, 0)
    m.drain()
    assert m.alarm() == m.now + 0xffffffff * 1000
    m.call('timer_disarm', 0)
    m.drain()
    assert m.call('timer_status') == 0

    # A later deadline does not request a redundant foreground alarm update.
    m.call('timer_arm', 0, 1000, 0)
    m.drain()
    m.call('timer_arm', 1, 2000, 0)
    assert m.call('test_app_pending') == 0
    m.call('timer_disarm', 1)
    assert m.call('test_app_pending') == 0
    m.call('timer_disarm', 0)
    m.drain()

    # An IRQ inserts an earlier deadline after the dispatcher read the old
    # first timer, just before the production driver programs that alarm.
    # Resume the real interrupted instructions with every register preserved.
    m.call('timer_arm', 0, 1000, 0)
    m.inject = (1, 100, 0)
    m.drain()
    assert m.inject is None and m.alarm() == m.now + 100
    before = m.hits(1)
    m.advance(100)
    m.drain()
    assert m.hits(1) == before + 1 and m.alarm() == m.now + 900
    m.call('timer_disarm', 0)
    m.drain()

    # All 64 records, exhaustion without corrupting another timer, and reuse.
    for id in range(4, 64):
        m.set(id)
    m.set(64)
    assert m.call('timer_status') == 0xfffffffd
    m.call('timer_done', 12)
    m.set(64)
    m.call('timer_arm', 64, 0, 0)
    m.drain()
    assert m.hits(64) == 1 and m.hits(12) == 0

    # Shutdown with a queued wake: no callback to a removed timer, then reuse.
    m.call('timer_arm', 0, 0, 0)
    before = m.word('timer_calls')
    assert m.call('timer_stop') == 1 and m.word('timer_clock_users') == 0
    assert m.word(MATRIX + 51 * 4) == 0 and not (m.word(PLIC) & (1 << 10))
    assert m.call('timer_status') == 0xffffffff
    assert m.call('timer_start', 0) == 1
    m.set(0)
    m.call('timer_arm', 0, 100, 0)
    m.drain()
    assert m.word('timer_calls') == before
    m.advance(100)
    m.drain()
    assert m.word('timer_calls') == before + 1

    # Actual TimerInit refuses a device already owned by another TimerDev_t.
    m = Machine(elf, start=False)
    assert m.call('timer_occupy', 0) == 1
    before = m.word(MATRIX + 51 * 4)
    assert m.call('timer_start', 0) == 0
    assert m.word(MATRIX + 51 * 4) == before and m.word('timer_clock_users') == 1
    assert m.call('timer_start', 1) == 1
    m.set(0)
    m.call('timer_arm', 0, 100, 0)
    m.drain()
    m.advance(100, dev=1)
    m.drain()
    assert m.hits(0) == 1 and m.call('timer_stop') == 1
    assert m.word(MATRIX + 51 * 4) == before and m.word('timer_clock_users') == 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prefix', default='riscv-none-elf-')
    parser.add_argument('--package', type=Path, default=ROOT.parent / 'external/esp32-wifi')
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix='wifi-timers-') as directory:
        for opt in ('-O0', '-Os'):
            elf = events.build(Path(directory), args.prefix, args.package, opt,
                               extra_support=SUPPORT, extra_roots=ROOTS, with_timers=True)
            check(elf)
            print(f'ESP32-C6 Wi-Fi timers {opt}: Timer/IRQ, deadlines, foreground delivery and lifetime PASS')


if __name__ == '__main__':
    main()
