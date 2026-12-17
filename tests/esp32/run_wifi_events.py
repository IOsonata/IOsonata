#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Compare C6 foreground Wi-Fi dispatch with the pinned vendor ppTask on RV32.

Requires GNU RISC-V GCC, Python unicorn and pyelftools, and install_esp32_wifi.py.
Only queue and handler calls are observed. This does not emulate a Wi-Fi radio.
"""
import argparse
from collections import Counter, deque
import hashlib
import json
from pathlib import Path
import struct
import subprocess
import tempfile

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_RISCV, UC_MODE_RISCV32, UC_HOOK_CODE
from unicorn.riscv_const import UC_RISCV_REG_A0, UC_RISCV_REG_PC, UC_RISCV_REG_RA, UC_RISCV_REG_SP

ROOT = Path(__file__).resolve().parents[2]
HANDLERS = {
    'ppProcessTxQ': 1, 'ppProcTxDone': 1, 'ppRxPkt': 0, 'ppResortTxAMPDU': 1,
    'ppProcessRxPktHdr': 1, 'pp_timer_do_process': 1, 'lmacProcessTxTimeout': 0,
    'lmacProcessTxComplete': 0, 'lmacProcessCollisions_task': 0,
    'wdevProcessRxSucDataAll': 0, 'pm_on_beacon_rx': 4, 'pm_on_tbtt': 1,
    'pm_on_tsf_timer': 1, 'pm_on_mac_modem_beacon_miss': 1,
    'wdevProcessModemStateRxBeacon': 1, 'wifi_process_bsscolor_collision': 0,
    'bss_color_clear_collision_detection': 0, 'wifi_gpio_debug': 2,
    'pp_default_event_handler': 2, 'test_tx': 0, 'test_config': 1, 'test_timer': 1,
}
SUPPORT = r'''
#include "wifi_osi_esp32c6.h"
extern "C" {
void ppTask(void *);
void test_tx(void);
void test_config(void *);
void test_timer(void *);
int32_t test_give(void *) { return 0; }
int32_t test_receive(void *, void *, uint32_t) { return 0; }
int32_t test_send(void *, void *, uint32_t) { return 0; }
int32_t test_send_isr(void *, void *, void *) { return 0; }
uint32_t test_waiting(void *) { return 0; }
uint32_t test_lock(void *) { return 0; }
void test_unlock(void *, uint32_t) {}
void test_free_queue(void *) {}
void test_delete(void *p) { Esp32WifiTaskDelete(p); }
int32_t test_ms_ticks(uint32_t n) { return n; }
void wifi_log(int, int, int, const char *, ...) {}
Esp32WifiOsi_t test_ops = {
    ._version = 8,
    ._wifi_int_disable = test_lock,
    ._wifi_int_restore = test_unlock,
    ._semphr_give = test_give,
    ._queue_send = test_send,
    ._queue_send_from_isr = test_send_isr,
    ._queue_recv = test_receive,
    ._queue_msg_waiting = test_waiting,
    ._task_delete = test_delete,
    ._task_ms_to_tick = test_ms_ticks,
    ._wifi_delete_queue = test_free_queue,
    ._magic = (int32_t)0xdeadbeaf,
};
Esp32WifiOsi_t *g_osi_funcs_p = &test_ops;
void *xphyQueue = (void *)0x1111;
void *s_wifi_queue = (void *)0x2222;
void *pp_task_hdl;
void *s_pp_task_create_sem = (void *)0x3333;
void *s_pp_task_del_sem = (void *)0x4444;
void *g_intr_lock_mux = (void *)0x5555;
void (*g_net80211_tx_func)(void) = test_tx;
void (*g_config_func)(void *) = test_config;
void (*g_timer_func)(void *) = test_timer;
int test_create(void *entry, void *handle) {
    return Esp32WifiTaskCreate(entry, "wifi", 3584, nullptr, 23, handle, 0);
}
int test_process(void) { return Esp32WifiProcess(); }
}
'''


def build(out, prefix, package, opt):
    archive = package / 'esp32c6/libpp.a'
    manifest = json.loads((ROOT / 'Installer/esp32_wifi_files.json').read_text())
    expected = manifest['esp32-wifi-lib']['files']['esp32c6/libpp.a']['sha256']
    if hashlib.sha256(archive.read_bytes()).hexdigest() != expected:
        raise SystemExit('Unexpected libpp.a. Run Installer/install_esp32_wifi.py.')
    obj = out / 'pp.o'
    obj.write_bytes(subprocess.check_output([prefix + 'ar', 'p', archive, 'pp.o']))
    nm = subprocess.check_output([prefix + 'nm', '--defined-only', obj], text=True)
    defined = {line.split()[-1] for line in nm.splitlines() if line.strip()}
    # Keep the actual ppTask and pp_post instructions. Peripheral handlers
    # already present in pp.o are intercepted at entry, before touching MMIO.
    # Imported handlers get a distinct return instruction for the same hook.
    stub = out / 'handlers.S'
    names = sorted(set(HANDLERS) - defined)
    stub.write_text('\n'.join(
        f'.section .text.{name},"ax"\n.global {name}\n{name}:\n ret'
        for name in names) + '\n')
    source = out / 'support.cpp'
    source.write_text(SUPPORT)
    flags = ['-march=rv32imc_zicsr', '-mabi=ilp32', '-msmall-data-limit=0',
             '-ffunction-sections', '-fdata-sections', opt,
             '-I' + str(ROOT / 'RISCV/Espressif/ESP32C/ESP32C6/lib/include')]
    objects = [obj]
    for path in (source, ROOT / 'RISCV/Espressif/src/wifi_evt_esp32c6.cpp', stub):
        target = out / (path.stem + '.o')
        subprocess.run([prefix + 'g++', '-std=gnu++23', '-fno-exceptions', '-fno-rtti',
                        *flags, '-c', path, '-o', target], check=True)
        objects.append(target)
    elf = out / 'events.elf'
    # The processor calls real archive handlers on an MCU. For this comparison
    # each handler is intercepted. Unreachable references inside those handlers
    # need no synthetic hardware implementations; fail if execution reaches zero.
    subprocess.run([prefix + 'ld', '--gc-sections', '--no-relax',
                    '--unresolved-symbols=ignore-all', '-Ttext=0x10000', '-Tdata=0x80000',
                    '-e', 'test_create', '-u', 'ppTask', '-u', 'pp_post', '-u', 'test_process',
                    *objects, '-o', elf], check=True)
    return elf


class Machine:
    def __init__(self, path, events=(), reference=False, null_callbacks=False):
        self.cpu = Uc(UC_ARCH_RISCV, UC_MODE_RISCV32)
        self.cpu.mem_map(0x1000, 0x110000)
        self.cpu.mem_map(0x200000, 0x10000)
        self.cpu.mem_write(0x10f000, bytes([0x13, 0, 0, 0]))
        with path.open('rb') as stream:
            elf = ELFFile(stream)
            for segment in elf.iter_segments():
                if segment['p_type'] == 'PT_LOAD':
                    self.cpu.mem_write(segment['p_vaddr'], segment.data())
            self.symbols = {s.name: s['st_value'] for s in elf.get_section_by_name('.symtab')
                            .iter_symbols() if s.name and s['st_shndx'] != 'SHN_UNDEF'}
        self.queue = deque(events)
        self.reference = reference
        self.trace = []
        self.done = None
        self.inject = None
        self.handled = 0
        for name in HANDLERS:
            assert self.symbols.get(name), name
        observed = {*HANDLERS, 'wifi_log', 'test_lock', 'test_unlock', 'test_give',
                    'test_receive', 'test_send', 'test_send_isr', 'test_waiting',
                    'test_free_queue', 'test_delete'}
        self.hooks = {self.symbols[name]: name for name in observed}
        self.cpu.hook_add(UC_HOOK_CODE, self.hook)
        if null_callbacks:
            self.put('g_config_func', 0)
            self.put('g_timer_func', 0)
        counts = Counter(event for event, arg in events if event < 36 and event != 13)
        self.cpu.mem_write(self.symbols['pp_sig_cnt'], bytes(counts[i] for i in range(36)))
        if not reference:
            assert self.call('test_create', self.symbols['ppTask'], self.symbols['pp_task_hdl']) == 1
        self.trace.clear()

    def put(self, symbol, value):
        self.cpu.mem_write(self.symbols[symbol], struct.pack('<I', value))

    def get(self, symbol):
        return struct.unpack('<I', self.cpu.mem_read(self.symbols[symbol], 4))[0]

    def counter(self):
        return bytes(self.cpu.mem_read(self.symbols['pp_sig_cnt'], 36))

    def reply(self, value=0):
        self.cpu.reg_write(UC_RISCV_REG_A0, value)
        self.cpu.reg_write(UC_RISCV_REG_PC, self.cpu.reg_read(UC_RISCV_REG_RA))

    def hook(self, uc, address, size, data):
        if address == 0x10000 + 0xff000:
            self.done = 'return'
            uc.emu_stop()
            return
        name = self.hooks.get(address)
        if not name:
            return
        args = [uc.reg_read(UC_RISCV_REG_A0 + i) for i in range(5)]
        if name == 'test_receive':
            assert args[0] == 0x1111
            assert args[2] == (0xffffffff if self.reference else 0)
            if not self.queue:
                if self.reference:
                    self.done = 'empty'
                    uc.emu_stop()
                else:
                    self.reply(0)
                return
            uc.mem_write(args[1], struct.pack('<II', *self.queue.popleft()))
            self.reply(1)
        elif name in ('test_send', 'test_send_isr'):
            assert args[0] == 0x1111
            self.queue.append(struct.unpack('<II', uc.mem_read(args[1], 8)))
            if name == 'test_send_isr':
                uc.mem_write(args[2], bytes(4))
            self.reply(1)
        elif name == 'test_waiting':
            assert args[0] == 0x1111
            self.reply(len(self.queue))
        elif name == 'test_lock':
            assert args[0] == 0x5555
            self.trace.append((name,))
            self.reply(0xA5)
        elif name == 'test_unlock':
            assert args[:2] == [0x5555, 0xA5]
            self.trace.append((name,))
            self.reply()
        elif name == 'test_give':
            assert args[0] in (0x3333, 0x4444)
            if args[0] == 0x4444:
                self.trace.append((name, args[0]))
            self.reply(1)
        elif name == 'test_free_queue':
            assert args[0] == 0x2222
            self.trace.append((name, args[0]))
            self.reply()
        elif name == 'test_delete':
            assert args[0] == 0
            self.trace.append((name, args[0]))
            # Let this callback invoke the production task-delete callback.
        elif name == 'wifi_log':
            assert args[:3] == [6, 2048, 1]
            message = bytes(uc.mem_read(args[3], 16)).split(b'\0')[0]
            assert message == b'wifi assert: %d'
            self.trace.append((name, args[4]))
            self.done = 'assert'
            uc.emu_stop()
        else:
            self.trace.append((name, *args[:HANDLERS[name]]))
            if name == 'pp_default_event_handler':
                # The archive's default handler logs an assertion and never
                # returns. Stop here rather than invent a returning handler.
                self.done = 'assert'
                uc.emu_stop()
                return
            self.handled += 1
            if self.inject and self.handled == 1:
                self.queue.append(self.inject)
                event = self.inject[0]
                if event < 36 and event != 13:
                    location = self.symbols['pp_sig_cnt'] + event
                    value = bytes(uc.mem_read(location, 1))[0]
                    uc.mem_write(location, bytes([(value + 1) & 255]))
            self.reply()

    def call(self, name, *args):
        self.done = None
        self.cpu.reg_write(UC_RISCV_REG_SP, 0x20fff0)
        self.cpu.reg_write(UC_RISCV_REG_RA, 0x10000 + 0xff000)
        for index, arg in enumerate(args):
            self.cpu.reg_write(UC_RISCV_REG_A0 + index, arg)
        self.cpu.emu_start(self.symbols[name], 0, count=100000)
        assert self.done is not None, (name, hex(self.cpu.reg_read(UC_RISCV_REG_PC)))
        return self.cpu.reg_read(UC_RISCV_REG_A0)


def compare(elf, events, null_callbacks=False, inject=None):
    reference = Machine(elf, events, reference=True, null_callbacks=null_callbacks)
    actual = Machine(elf, events, null_callbacks=null_callbacks)
    reference.inject = actual.inject = inject
    reference.call('ppTask')
    more = actual.call('test_process')
    if inject:
        assert more == 1 and list(actual.queue) == [inject]
        more = actual.call('test_process')
    assert reference.trace == actual.trace, (events, reference.trace, actual.trace)
    assert reference.counter() == actual.counter(), events
    assert reference.queue == actual.queue, events
    if actual.done != 'assert':
        assert more == 0, events
    if any(event == 15 for event, arg in events):
        assert actual.get('pp_task_hdl') == actual.get('s_wifi_queue') == 0
        trace = list(actual.trace)
        assert actual.call('test_process') == 0 and actual.trace == trace


def check(elf):
    cases = [[(event, 0x12345678)] for event in range(36)]
    cases += [[], [(36, 1)], [(0xffffffff, 2)], [(6, 1), (7, 2)],
              [(6, 1), (15, 0), (8, 2), (13, 3)],
              [(18, 0x1234), (18, 0xffffffff)], [(0, 0)] * 200]
    for events in cases:
        compare(elf, events)
    compare(elf, [(6, 1), (7, 2)], null_callbacks=True)
    compare(elf, [(5, 0)], inject=(8, 0xabcdef))
    # Use the actual archive producer: a repeated TX event coalesces until
    # dispatch releases its counter, then another post must be accepted.
    machine = Machine(elf)
    for unused in range(2):
        assert machine.call('pp_post', 1, 0) == 0
        assert machine.call('pp_post', 1, 0) == 0
        assert list(machine.queue) == [(1, 0)]
        assert machine.counter()[1] == 1
        assert machine.call('test_process') == 0
        assert machine.counter()[1] == 0 and not machine.queue
    # The task callback must not silently accept another vendor task.
    machine = Machine(elf, reference=True)
    assert machine.call('test_create', machine.symbols['ppTask'], 0) == 0
    assert machine.call('test_create', machine.symbols['test_tx'], machine.symbols['pp_task_hdl']) == 0
    assert machine.get('pp_task_hdl') == 0
    assert machine.call('test_create', machine.symbols['ppTask'], machine.symbols['pp_task_hdl']) == 1
    assert machine.call('test_create', machine.symbols['ppTask'], machine.symbols['pp_task_hdl']) == 0
    return len(cases) + 4


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prefix', default='riscv-none-elf-')
    parser.add_argument('--package', type=Path, default=ROOT.parent / 'external/esp32-wifi')
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix='wifi-events-') as directory:
        for opt in ('-O0', '-Os'):
            elf = build(Path(directory), args.prefix, args.package, opt)
            count = check(elf)
            print(f'ESP32-C6 Wi-Fi events {opt}: {count} archive comparisons/checks PASS')


if __name__ == '__main__':
    main()
