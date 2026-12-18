#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Execute C6 foreground control callbacks and pinned station callers on RV32.

The real archive API lock, caller initialization/cleanup and scan-ID accessors
run with the production control adapter. Radio/configuration operations outside
those functions are observed fixtures; this does not start the radio.
"""
import argparse
import hashlib
import json
from pathlib import Path
import struct
import subprocess
import tempfile
import xml.etree.ElementTree as ET

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_RISCV, UC_MODE_RISCV32, UC_HOOK_CODE
from unicorn.riscv_const import (UC_RISCV_REG_A0, UC_RISCV_REG_A1,
                                UC_RISCV_REG_A2, UC_RISCV_REG_A3,
                                UC_RISCV_REG_MSTATUS, UC_RISCV_REG_PC,
                                UC_RISCV_REG_RA, UC_RISCV_REG_SP)

ROOT = Path(__file__).resolve().parents[2]
STOP = 0x10f000
BUFFER = 0x100000
CALLBACKS = {'create': 72, 'recursive': 76, 'delete': 80, 'lock': 84, 'unlock': 88}
SUPPORT = r'''
#include "wifi_osi_esp32c6.h"
extern "C" {
Esp32WifiOsi_t test_ops;
Esp32WifiOsi_t *g_osi_funcs_p = &test_ops;
uint32_t test_isr;
uint32_t test_radio;
uint32_t test_fail;
uint32_t test_steps[8];
uint32_t test_spin;
uint32_t test_scan[128];
void *g_scan = test_scan;
void *g_intr_lock_mux;
void *g_wifi_global_lock;
void *mac_list_lock;
void *pp_task_hdl = &test_radio;
bool test_is_from_isr(void) { return test_isr != 0; }
void *test_current(void) { return test_radio ? pp_task_hdl : &test_ops; }
int current_task_is_wifi_task(void) { return test_radio != 0; }
void *test_spin_create(void) { test_steps[0]++; return &test_spin; }
void test_spin_delete(void *) { test_steps[1]++; }
int wifi_menuconfig_init(void *) { test_steps[2]++; return test_fail; }
int misc_nvs_init(void) { test_steps[3]++; return 0; }
int misc_nvs_deinit(void) { test_steps[4]++; return 0; }
int ic_create_wifi_task(void) { test_steps[5]++; return 0; }
int ic_delete_wifi_task(void) { test_steps[6]++; return 0; }
int ieee80211_ioctl_init(void) { return 0; }
int ieee80211_ioctl_deinit(void) { test_steps[7]++; return 0; }
void wifi_log(int, int, int, const char *, ...) {}
int test_init(void)
{
	test_ops._is_from_isr = test_is_from_isr;
	test_ops._task_get_current_task = test_current;
	test_ops._spin_lock_create = test_spin_create;
	test_ops._spin_lock_delete = test_spin_delete;
	return Esp32WifiControlInit(&test_ops);
}
int test_status(void) { return Esp32WifiControlStatus(); }
int test_null_init(void) { return Esp32WifiControlInit(nullptr); }
}
'''
ROOTS = ('test_init', 'test_null_init', 'test_status', 'wifi_api_lock',
         'wifi_api_unlock', 'wifi_init_in_caller_task', 'wifi_deinit_in_caller_task',
         'scan_set_scan_id', 'scan_get_scan_id')


def build(out, prefix, package, opt):
    archive = package / 'esp32c6/libnet80211.a'
    manifest = json.loads((ROOT / 'Installer/esp32_wifi_files.json').read_text())
    expected = manifest['esp32-wifi-lib']['files']['esp32c6/libnet80211.a']['sha256']
    assert hashlib.sha256(archive.read_bytes()).hexdigest() == expected
    objects = []
    for name in ('ieee80211_api.o', 'ieee80211_scan.o'):
        obj = out / name
        obj.write_bytes(subprocess.check_output([prefix + 'ar', 'p', archive, name]))
        objects.append(obj)
    source = out / 'support.cpp'
    source.write_text(SUPPORT)
    flags = ['-march=rv32imc_zicsr', '-mabi=ilp32', '-msmall-data-limit=0', opt,
             '-ffunction-sections', '-fdata-sections', '-DESP32C6',
             '-I' + str(ROOT / 'RISCV/Espressif/ESP32C/ESP32C6/lib/include')]
    for path in (source, ROOT / 'RISCV/Espressif/src/wifi_ctrl_esp32c6.cpp'):
        obj = out / (path.stem + '.o')
        subprocess.run([prefix + 'g++', *flags, '-std=gnu++23', '-Wall', '-Wextra',
                        '-Werror', '-fno-exceptions', '-fno-rtti', '-c', path,
                        '-o', obj], check=True)
        objects.append(obj)
    elf = out / 'control.elf'
    subprocess.run([prefix + 'ld', '--gc-sections', '--no-relax', '-Ttext=0x10000',
                    '-Tdata=0x80000', '-e', 'test_init',
                    *[v for name in ROOTS for v in ('-u', name)], *objects,
                    '-o', elf], check=True)
    # No unresolved-symbol suppression, libc heap, Timer, NVM driver or UART.
    symbols = subprocess.check_output([prefix + 'nm', elf], text=True)
    assert not any(word in symbols for word in
                   ('TimerInit', 'DisableInterrupt', 'malloc', 'NvmMcu', 'TaskCreate'))
    return elf


class Machine:
    def __init__(self, path):
        self.cpu = Uc(UC_ARCH_RISCV, UC_MODE_RISCV32)
        self.cpu.mem_map(0x1000, 0x110000)
        with path.open('rb') as stream:
            elf = ELFFile(stream)
            for segment in elf.iter_segments():
                if segment['p_type'] == 'PT_LOAD':
                    self.cpu.mem_write(segment['p_vaddr'], segment.data())
            self.symbols = {s.name: s['st_value'] for s in elf.get_section_by_name('.symtab')
                            .iter_symbols() if s.name and s['st_shndx'] != 'SHN_UNDEF'}
        self.calls = []
        self.ops = {}
        self.cpu.hook_add(UC_HOOK_CODE, self.observe)
        assert self.call('test_status') == 0xffffffff
        assert self.call('test_null_init') == 0
        assert self.call('test_init') == 1
        self.ops = {name: self.read32(self.symbols['test_ops'] + offset)
                    for name, offset in CALLBACKS.items()}

    def observe(self, uc, address, size, data):
        if address in self.ops.values():
            name = next(k for k, v in self.ops.items() if v == address)
            self.calls.append((name, uc.reg_read(UC_RISCV_REG_A0)))
        # Detect even a temporary MIE change, not only restored entry state.
        assert uc.reg_read(UC_RISCV_REG_MSTATUS) == self.interrupts

    def read32(self, address):
        return struct.unpack('<I', self.cpu.mem_read(address, 4))[0]

    def get(self, name):
        return self.read32(self.symbols[name])

    def put(self, name, value):
        self.cpu.mem_write(self.symbols[name], struct.pack('<I', value))

    def call(self, function, *args):
        address = self.symbols[function] if isinstance(function, str) else function
        self.interrupts = self.cpu.reg_read(UC_RISCV_REG_MSTATUS)
        self.cpu.reg_write(UC_RISCV_REG_SP, 0x108000)
        self.cpu.reg_write(UC_RISCV_REG_RA, STOP)
        for register, value in zip((UC_RISCV_REG_A0, UC_RISCV_REG_A1,
                                    UC_RISCV_REG_A2, UC_RISCV_REG_A3), args):
            self.cpu.reg_write(register, value)
        self.cpu.emu_start(address, STOP, count=100000)
        assert self.cpu.reg_read(UC_RISCV_REG_PC) == STOP, 'callback did not return'
        return self.cpu.reg_read(UC_RISCV_REG_A0)

    def op(self, name, *args):
        return self.call(self.ops[name], *args)

    def slot(self, offset, *args):
        return self.call(self.read32(self.symbols['test_ops'] + offset), *args)


def check(elf):
    cases = 0
    for interrupts in (0, 8):
        m = Machine(elf)
        m.cpu.reg_write(UC_RISCV_REG_MSTATUS, interrupts)
        # Real archive startup creates global recursive and list plain handles.
        assert m.call('wifi_init_in_caller_task', 0) == 0
        global_lock = m.get('g_wifi_global_lock')
        plain = m.get('mac_list_lock')
        assert global_lock and plain and global_lock != plain
        assert m.get('g_intr_lock_mux')
        assert m.call('wifi_api_lock') == 0
        api = m.get('s_wifi_api_lock')
        assert api not in (0, plain, global_lock)
        assert m.call('wifi_api_lock') == 0
        assert m.call('test_init') == 0  # still held twice by the vendor
        assert m.call('wifi_api_unlock') == 0
        assert m.call('wifi_api_unlock') == 0
        assert m.call('test_status') == 0
        # A nested scan operation uses the global recursive handle.
        assert m.op('lock', global_lock) == 1
        m.call('scan_set_scan_id', 17)
        assert m.call('scan_get_scan_id') == 17
        assert m.op('unlock', global_lock) == 1
        assert m.call('test_status') == 0
        assert ('lock', global_lock) in m.calls and ('lock', api) in m.calls
        # Archive radio dispatch bypasses its outer API lock.
        m.put('test_radio', 1)
        m.calls.clear()
        assert m.call('wifi_api_lock') == m.call('wifi_api_unlock') == 0
        assert m.calls == []
        m.put('test_radio', 0)
        # Actual cleanup releases the list handle, retains API/global handles.
        for _ in range(20):
            assert m.call('wifi_deinit_in_caller_task') == 0
            assert m.get('mac_list_lock') == m.get('g_intr_lock_mux') == 0
            assert m.get('g_wifi_global_lock') == global_lock
            assert m.get('s_wifi_api_lock') == api
            assert m.call('test_init') == 1
            assert m.call('wifi_init_in_caller_task', 0) == 0
            assert m.call('wifi_api_lock') == m.call('wifi_api_unlock') == 0
        assert m.call('test_status') == 0
        # Failure before radio creation runs the same real cleanup path.
        m.call('wifi_deinit_in_caller_task')
        m.put('test_fail', 0x102)
        assert m.call('wifi_init_in_caller_task', 0) == 0x102
        assert m.get('mac_list_lock') == m.get('g_intr_lock_mux') == 0
        assert m.call('test_status') == 0
        cases += 6

    m = Machine(elf)
    plain = m.op('create')
    recursive = m.op('recursive')
    assert m.op('lock', plain) == 1
    assert m.op('lock', plain) == 1  # vendor uses recursive take for both kinds
    assert m.call('test_status') == 0
    m.op('delete', plain)  # cannot free a held handle
    assert m.call('test_status') == 0xfffffffe
    assert m.op('unlock', plain) == 1
    assert m.op('unlock', plain) == 1
    m.op('delete', plain)
    assert m.call('test_init') == 1
    for _ in range(5):
        assert m.op('lock', recursive) == 1
    for _ in range(5):
        assert m.op('unlock', recursive) == 1
    assert m.op('unlock', recursive) == 0
    assert m.call('test_status') == 0xfffffffe
    m.op('delete', recursive)
    assert m.op('lock', recursive) == 0
    cases += 3

    m = Machine(elf)
    handles = [m.op('recursive') for _ in range(16)]
    assert len(set(handles)) == 16 and all(handles)
    assert m.op('create') == 0
    assert m.call('test_status') == 0xfffffffd
    m.op('delete', handles[5])
    assert m.op('create') == handles[5]
    assert m.call('test_status') == 0xfffffffd
    cases += 1

    m = Machine(elf)
    handle = m.op('create')
    m.put('test_isr', 1)
    assert m.op('lock', handle) == 0
    assert m.op('create') == 0
    assert m.call('test_init') == 0
    m.put('test_isr', 0)
    assert m.call('test_init') == 1
    assert m.op('lock', handle) == m.op('unlock', handle) == 1
    cases += 1

    # Every vendor NVS entry reports unsupported and leaves caller data intact.
    for offset in range(268, 316, 4):
        m = Machine(elf)
        m.cpu.mem_write(BUFFER, b'\xa5' * 32)
        if offset == 292:
            result = m.slot(offset, BUFFER, 0, BUFFER + 8)
            assert m.read32(BUFFER + 8) == 0
        elif offset in (296, 300):
            result = m.slot(offset, 0)
        else:
            result = m.slot(offset, 0, BUFFER, BUFFER + 8, BUFFER + 16)
            assert bytes(m.cpu.mem_read(BUFFER, 32)) == b'\xa5' * 32
        if offset != 296:  # close has a void result
            assert result == 0x106
        assert m.call('test_status') == 0xfffffffc
        cases += 1

    # Exact return values of the pinned no-coexistence configuration.
    m = Machine(elf)
    assert m.read32(m.symbols['test_ops'] + 404) == 0  # unused condition_set
    voids = {388, 396, 428, 432}
    for offset in (*range(384, 464, 4), 472, 476, 480):
        if offset == 404:
            continue
        result = m.slot(offset, 0, 0, 0)
        if offset not in voids:
            assert result == (1 if offset == 476 else 0), (offset, result)
    assert m.call('test_status') == 0
    cases += 1
    return cases


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prefix', default='riscv-none-elf-')
    parser.add_argument('--package', type=Path, default=ROOT.parent / 'external/esp32-wifi')
    args = parser.parse_args()
    project = ROOT / 'RISCV/Espressif/ESP32C/ESP32C6/lib/ioc/.project'
    names = [link.findtext('name') for link in ET.parse(project).findall('linkedResources/link')]
    assert names.count('src/net/wifi_ctrl_esp32c6.cpp') == 1
    with tempfile.TemporaryDirectory(prefix='wifi-control-') as directory:
        for opt in ('-O0', '-Os'):
            elf = build(Path(directory), args.prefix, args.package, opt)
            count = check(elf)
            print(f'ESP32-C6 Wi-Fi control {opt}: {count} cases PASS (RF not exercised)')


if __name__ == '__main__':
    main()
