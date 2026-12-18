#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Execute pinned C6 Wi-Fi interrupt registration with IOsonata routing/vectors."""
import argparse
import hashlib
import json
from pathlib import Path
import struct
import subprocess
import tempfile

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_RISCV, UC_MODE_RISCV32, UC_HOOK_CODE
from unicorn.riscv_const import (UC_RISCV_REG_A0, UC_RISCV_REG_A1, UC_RISCV_REG_A2,
                                UC_RISCV_REG_A3, UC_RISCV_REG_PC, UC_RISCV_REG_RA,
                                UC_RISCV_REG_SP, UC_RISCV_REG_MSTATUS,
                                UC_RISCV_REG_MCAUSE, UC_RISCV_REG_MEPC)

ROOT = Path(__file__).resolve().parents[2]
MATRIX = 0x60010000
PLIC = 0x20001000
STOP = 0x10f000
OFFSETS = {'set_intr': 8, 'clear_intr': 12, 'set_isr': 16, 'on': 20, 'off': 24,
           'isr': 28, 'create': 32, 'delete': 36, 'lock': 40, 'unlock': 44, 'yield': 48}
SUPPORT = r'''
#include "wifi_osi_esp32c6.h"
#include "interrupt_esp32.h"
extern "C" {
Esp32WifiOsi_t test_ops;
uint32_t test_ops_size = sizeof(test_ops);
Esp32WifiOsi_t *g_osi_funcs_p = &test_ops;
uint32_t g_wifi_menuconfig[14];
uint32_t test_calls;
uint32_t test_irq;
uint32_t test_arg;
uint32_t test_lock_state;
uint32_t test_nested_state;
uint32_t test_hal;
uint32_t test_other_calls;
void hal_init(void) { test_hal++; }
void hal_deinit(void) { test_hal--; }
void wifi_log(int, int, int, const char *, ...) {}
void test_other(void) { test_other_calls++; }
void test_radio(void *pArg)
{
    uint32_t outer;
    uint32_t inner;
    test_calls++;
    test_irq = test_ops._is_from_isr();
    test_arg = (uint32_t)pArg;
    outer = test_ops._wifi_int_disable(nullptr);
    inner = test_ops._wifi_int_disable(nullptr);
    test_lock_state = outer;
    test_nested_state = inner;
    test_ops._wifi_int_restore(nullptr, inner);
    test_ops._wifi_int_restore(nullptr, outer);
    test_ops._task_yield_from_isr();
}
void wDev_ProcessFiq(void *pArg) { test_radio(pArg); }
int test_init(void) { return Esp32WifiInterruptInit(&test_ops); }
void test_shutdown(void) { Esp32WifiInterruptShutdown(); }
int test_status(void) { return Esp32WifiInterruptStatus(); }
int test_install_other(uint32_t Source, uint32_t Cpu)
{
    return Esp32EnableSourceIrq(Source, Cpu, 1, test_other);
}
}
'''


def build(out, prefix, package, opt):
    archive = package / 'esp32c6/libpp.a'
    manifest = json.loads((ROOT / 'Installer/esp32_wifi_files.json').read_text())
    expected = manifest['esp32-wifi-lib']['files']['esp32c6/libpp.a']['sha256']
    assert hashlib.sha256(archive.read_bytes()).hexdigest() == expected, 'Unexpected libpp.a'
    vendor = out / 'if_hwctrl.o'
    vendor.write_bytes(subprocess.check_output([prefix + 'ar', 'p', archive, 'if_hwctrl.o']))
    support = out / 'support.cpp'
    support.write_text(SUPPORT)
    flags = ['-march=rv32imc_zicsr', '-mabi=ilp32', '-msmall-data-limit=0', '-DESP32C6',
             '-ffunction-sections', '-fdata-sections', opt,
             *['-I' + str(ROOT / path) for path in ('include', 'RISCV/include',
               'RISCV/Espressif/include', 'RISCV/Espressif/ESP32C/ESP32C6/lib/include')]]
    objects = [vendor]
    for source in (support, ROOT / 'RISCV/Espressif/src/wifi_irq_esp32c6.cpp',
                   ROOT / 'RISCV/Espressif/src/interrupt_esp32.c',
                   ROOT / 'RISCV/Espressif/ESP32C/ESP32C6/lib/src/Vectors_esp32c6.c'):
        target = out / (source.stem + '.o')
        language = ['g++', '-std=gnu++23', '-fno-exceptions', '-fno-rtti'] if source.suffix == '.cpp' else ['gcc', '-std=gnu17']
        subprocess.run([prefix + language[0], *language[1:], *flags, '-Wall', '-Wextra',
                        '-c', source, '-o', target], check=True)
        objects.append(target)
    roots = ('test_init', 'test_shutdown', 'test_status', 'test_install_other',
             'ic_set_interrupt_handler', 'ic_clear_interrupt_handler',
             'ic_bb_check_noise_init', 'RISCV_TrapHandler', 'test_ops_size')
    elf = out / 'interrupts.elf'
    # Only registration instructions run from the archive. Radio hardware
    # handlers are intercepted, and hal_init/deinit are observed stubs. Fail
    # if execution reaches an unresolved import, rather than inventing hardware.
    subprocess.run([prefix + 'ld', '--gc-sections', '--no-relax',
                    '--unresolved-symbols=ignore-all', '-Ttext=0x10000', '-Tdata=0x80000',
                    '-e', 'test_init', *[v for name in roots for v in ('-u', name)],
                    *objects, '-o', elf], check=True)
    return elf


class Machine:
    def __init__(self, path):
        self.cpu = Uc(UC_ARCH_RISCV, UC_MODE_RISCV32)
        self.cpu.mem_map(0x1000, 0x110000)
        self.cpu.mem_map(MATRIX, 0x1000)
        self.cpu.mem_map(PLIC, 0x1000)
        with path.open('rb') as stream:
            elf = ELFFile(stream)
            for segment in elf.iter_segments():
                if segment['p_type'] == 'PT_LOAD':
                    self.cpu.mem_write(segment['p_vaddr'], segment.data())
            self.symbols = {s.name: s['st_value'] for s in elf.get_section_by_name('.symtab')
                            .iter_symbols() if s.name and s['st_shndx'] != 'SHN_UNDEF'}
        self.cpu.hook_add(UC_HOOK_CODE, self.hook)
        self.cpu.reg_write(UC_RISCV_REG_MSTATUS, 8)
        size = self.word('test_ops_size')
        self.cpu.mem_write(self.symbols['test_ops'], b'\xa5' * size)
        assert self.call('test_init') == 1
        self.callbacks = {name: self.word(self.symbols['test_ops'] + offset)
                          for name, offset in OFFSETS.items()}
        changed = {offset + i for offset in OFFSETS.values() for i in range(4)}
        assert all(value == 0xa5 for i, value in enumerate(
            self.cpu.mem_read(self.symbols['test_ops'], size)) if i not in changed)
        assert self.call('test_status') == 0
        assert self.call('test_init') == 0  # Do not reset active adapter ownership.

    def hook(self, cpu, address, size, _):
        assert address != 0, 'executed unresolved radio dependency'
        if address == self.symbols['bb_intr_handl']:
            cpu.reg_write(UC_RISCV_REG_PC, self.symbols['test_radio'])

    def word(self, address):
        if isinstance(address, str):
            address = self.symbols[address]
        return struct.unpack('<I', self.cpu.mem_read(address, 4))[0]

    def call(self, function, *args, preserve=True):
        address = self.symbols[function] if isinstance(function, str) else function
        before = self.cpu.reg_read(UC_RISCV_REG_MSTATUS)
        self.cpu.reg_write(UC_RISCV_REG_SP, 0x100000)
        self.cpu.reg_write(UC_RISCV_REG_RA, STOP)
        for register, value in zip((UC_RISCV_REG_A0, UC_RISCV_REG_A1, UC_RISCV_REG_A2, UC_RISCV_REG_A3), args):
            self.cpu.reg_write(register, value & 0xffffffff)
        self.cpu.emu_start(address, STOP, count=100000)
        assert self.cpu.reg_read(UC_RISCV_REG_PC) == STOP, 'call failed to return'
        if preserve:
            assert self.cpu.reg_read(UC_RISCV_REG_MSTATUS) == before
        return self.cpu.reg_read(UC_RISCV_REG_A0)

    def op(self, name, *args, preserve=True):
        return self.call(self.callbacks[name], *args, preserve=preserve)

    def trap(self, cpu):
        self.cpu.reg_write(UC_RISCV_REG_MCAUSE, 0x80000000 | cpu)
        self.cpu.reg_write(UC_RISCV_REG_MEPC, STOP)
        self.cpu.reg_write(UC_RISCV_REG_MSTATUS, 0x1880)
        self.call('RISCV_TrapHandler', preserve=False)
        assert self.cpu.reg_read(UC_RISCV_REG_MSTATUS) & 8

    def handler(self, cpu):
        return self.word(self.symbols['s_Esp32C3CpuIrqHandlers'] + 4 * cpu)

    def snapshot(self):
        return (bytes(self.cpu.mem_read(MATRIX, 0x1000)),
                bytes(self.cpu.mem_read(PLIC, 0x1000)),
                bytes(self.cpu.mem_read(self.symbols['s_Esp32C3CpuIrqHandlers'], 128)))


def check(elf):
    m = Machine(elf)
    before = m.snapshot()
    m.op('on', 0)
    m.op('off', 0)
    assert m.snapshot() == before
    assert m.call('test_install_other', 43, 2) == 1
    assert m.call('test_install_other', 57, 9) == 1
    m.cpu.reg_write(UC_RISCV_REG_MSTATUS, 0)  # Registration must not enable global MIE.
    m.call('ic_set_interrupt_handler')
    assert m.call('test_status') == 0 and m.word('test_hal') == 1
    assert m.word(MATRIX) == m.word(MATRIX + 8) == 1
    assert m.word(PLIC) == (1 << 1) | (1 << 2) | (1 << 9)
    assert m.word(PLIC + 0x14) == 1
    m.trap(1)
    assert m.word('test_calls') == 1 and m.word('test_irq') == 1
    assert m.word('test_arg') == 0 and m.op('isr') == 0
    assert not (m.word('test_lock_state') & 8) and not (m.word('test_nested_state') & 8)
    m.op('off', 2)
    assert m.word(PLIC) == (1 << 2) | (1 << 9)
    assert m.word(MATRIX) == m.word(MATRIX + 8) == 1
    m.op('on', 2)
    m.call('ic_clear_interrupt_handler')
    assert m.word('test_hal') == 0 and m.handler(1) == 0
    assert m.word(MATRIX) == m.word(MATRIX + 8) == 0
    assert m.word(PLIC) == (1 << 2) | (1 << 9)

    # The actual archive's optional BB registration uses logical input 9.
    # Preserve the system timer's source, priority, enable bit and handler.
    system_handler = m.handler(9)
    m.call('ic_bb_check_noise_init')
    assert m.word(MATRIX + 3 * 4) == 18 and m.word(MATRIX + 57 * 4) == 9
    assert m.handler(9) == system_handler and m.word(PLIC + 0x34) == 1
    assert m.word(PLIC) == (1 << 2) | (1 << 9) | (1 << 18)
    m.trap(18)
    assert m.word('test_calls') == 2 and m.word('test_irq') == 1 and m.op('isr') == 0
    m.op('off', 1 << 9)
    assert m.word(PLIC) == (1 << 2) | (1 << 9)
    m.op('on', 1 << 9)
    m.call('test_shutdown')
    assert m.word(PLIC) == (1 << 2) | (1 << 9) and m.word(MATRIX + 12) == 0
    assert m.handler(2) == m.symbols['test_other'] and m.handler(9) == system_handler
    assert m.call('test_status') == 0xffffffff and m.call('test_init') == 1

    # Callback context, shared-source removal, mask nesting and lock lifetime.
    m.op('set_intr', 0, 0, 1, 3)
    m.op('set_intr', 0, 2, 1, 3)
    m.op('set_isr', 1, m.symbols['test_radio'], 0x12345678)
    m.op('on', 2)
    m.trap(1)
    assert m.word('test_arg') == 0x12345678
    m.op('clear_intr', 0, 1)
    assert m.word(MATRIX) == 0 and m.word(MATRIX + 8) == 1 and m.handler(1)
    m.trap(1)
    assert m.word('test_calls') == 4
    m.op('clear_intr', 2, 1)
    assert m.handler(1) == 0 and not (m.word(PLIC) & 2)
    outer = m.op('lock', 0, preserve=False)
    inner = m.op('lock', 0, preserve=False)
    assert outer & 8 and not (inner & 8)
    m.op('unlock', 0, inner, preserve=False)
    assert not (m.cpu.reg_read(UC_RISCV_REG_MSTATUS) & 8)
    m.op('unlock', 0, outer, preserve=False)
    assert m.cpu.reg_read(UC_RISCV_REG_MSTATUS) & 8
    locks = [m.op('create') for _ in range(16)]
    assert len(set(locks)) == 16 and 0 not in locks and m.op('create') == 0
    assert m.call('test_status') == 0xfffffffc
    for lock in locks:
        m.op('delete', lock)
    assert m.op('create') == locks[0]  # Reuse does not clear the recorded error.
    assert m.call('test_status') == 0xfffffffc

    for source, cpu in ((43, 1), (43, 18), (0, 6), (2, 6), (3, 6)):
        m = Machine(elf)
        assert m.call('test_install_other', source, cpu) == 1
        before = m.snapshot()
        m.call('ic_bb_check_noise_init' if source == 3 or cpu == 18 else 'ic_set_interrupt_handler')
        assert m.call('test_status') == 0xfffffffd
        assert m.snapshot() == before, (source, cpu)
        m.call('test_shutdown')
        assert m.snapshot() == before
    invalid = [('set_intr', (1, 0, 1, 1)), ('set_intr', (0, 1, 1, 1)),
               ('set_intr', (0, 80, 1, 1)), ('set_intr', (0, 0, 1, 0)),
               ('set_intr', (0, 0, 1, 16)), ('set_intr', (0, 0, 3, 1)),
               ('set_isr', (-1, 0, 0)), ('clear_intr', (43, 1)),
               ('on', (1 << 2,)), ('off', (1 << 2,))]
    for name, args in invalid:
        m = Machine(elf)
        assert m.call('test_install_other', 43, 2) == 1
        before = m.snapshot()
        m.op(name, *args)
        assert m.call('test_status') == 0xfffffffe
        assert m.snapshot() == before, name
    m = Machine(elf)
    m.call('ic_set_interrupt_handler')
    before = m.snapshot()
    m.op('set_isr', 1, m.symbols['test_radio'], 0x76543210)
    assert m.call('test_status') == 0xfffffffe and m.snapshot() == before
    m.trap(1)
    assert m.word('test_arg') == 0  # Keep the enabled handler's original argument.


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prefix', default='riscv-none-elf-')
    parser.add_argument('--package', type=Path, default=ROOT.parent / 'external/esp32-wifi')
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix='wifi-irq-') as directory:
        for opt in ('-O0', '-Os'):
            elf = build(Path(directory), args.prefix, args.package, opt)
            check(elf)
            print(f'ESP32-C6 Wi-Fi interrupts {opt}: archive registration, vector dispatch and ownership PASS')


if __name__ == '__main__':
    main()
