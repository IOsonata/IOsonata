#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Run pinned C6 Wi-Fi logging through production SysLog on RV32.

The archive's wifi_log, the new log adapter, SysLog, CFifo and integer printf
formatter are real code. No UART or radio is simulated: records are read from
the existing SysLog store, and one application DeviceIntrf sink checks delivery.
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
from unicorn import Uc, UC_ARCH_RISCV, UC_MODE_RISCV32
from unicorn.riscv_const import (UC_RISCV_REG_A0, UC_RISCV_REG_A1,
                                UC_RISCV_REG_MSTATUS, UC_RISCV_REG_PC,
                                UC_RISCV_REG_RA, UC_RISCV_REG_SP)

ROOT = Path(__file__).resolve().parents[2]
STOP = 0x10f000
SUPPORT = r'''
#include <string.h>
#include "syslog.h"
#include "wifi_osi_esp32c6.h"
extern "C" {
Esp32WifiOsi_t test_ops;
Esp32WifiOsi_t *g_osi_funcs_p = &test_ops;
unsigned g_log_level;
void wifi_log(int, int, int, const char *, ...);
int net80211_printf(const char *, ...);
int pp_printf(const char *, ...);
int phy_printf(const char *, ...);
int mesh_printf(const char *, ...);
alignas(8) uint8_t test_memory[SYSLOG_MEMSIZE(8, 128)];
char test_output[512];
unsigned test_length;
unsigned test_heap_calls;
DevIntrf_t test_sink;
uint32_t test_stamp(void) { return 1234; }
void *_sbrk(int) { test_heap_calls++; return (void *)-1; }
bool test_start(DevIntrf_t *, uint32_t) { return true; }
void test_stop(DevIntrf_t *) {}
int test_tx(DevIntrf_t *, const uint8_t *pData, int Length)
{
	if (Length > 3) { Length = 3; }
	memcpy(test_output + test_length, pData, Length);
	test_length += Length;
	return Length;
}
int test_init(unsigned Records, unsigned Width)
{
	SysLogCfg_t cfg = {test_memory, (uint32_t)SYSLOG_MEMSIZE(Records, Width), Width, true};
	memset(&test_ops, 0xa5, sizeof(test_ops));
	if (Esp32WifiLogInit(nullptr) || !Esp32WifiLogInit(&test_ops)) { return 0; }
	test_ops._log_timestamp = test_stamp;
	g_log_level = 3;
	test_length = 0;
	memset(test_output, 0, sizeof(test_output));
	return SysLogInitNoTimer(SysLogGet(), &cfg, nullptr, 0, 0);
}
void *test_take(void) { return CFifoGet(SysLogGet()->hFifo); }
void test_flush(void) { while (SysLogFlush(SysLogGet()) > 0) {} }
void test_attach(void)
{
	test_sink.EnCnt = 1;
	test_sink.MaxRetry = 1;
	test_sink.TxData = test_tx;
	test_sink.StartTx = test_start;
	test_sink.StopTx = test_stop;
	SysLogSetSink(SysLogGet(), &test_sink, 0);
	test_flush();
}
void test_dormant(void) { SysLogGet()->Marker = 0; }
int test_emit(unsigned Kind)
{
	switch (Kind)
	{
		case 0: wifi_log(1, 1, 1, "start failed: %d %08x %s", -42, 0xa1b2c3d4U, "radio"); break;
		case 1: test_ops._log_write(2, "wifi", "%s=%d\r\n", "retry", -7); break;
		case 2: return net80211_printf("n:%d %x %s\r\n", -12, 0xfeedU, "sta");
		case 3: return pp_printf("pp:%u\n", 1234567890U);
		case 4: return phy_printf("phy:%s\n", "ready");
		case 5: return mesh_printf("mesh:%02x\n", 7U);
		case 6: test_ops._log_write(0, "wifi", "hidden"); break;
		case 7: test_ops._log_write(1, "wifi", nullptr); break;
		case 8: wifi_log(1, 1, 4, "hidden"); break;
		case 9: return pp_printf("%0200u", 7U);
		case 10: return pp_printf(nullptr);
	}
	return 0;
}
}
'''
ROOTS = ('test_init', 'test_take', 'test_attach', 'test_dormant', 'test_emit', 'test_flush')


def build(out, prefix, package, opt):
    archive = package / 'esp32c6/libnet80211.a'
    manifest = json.loads((ROOT / 'Installer/esp32_wifi_files.json').read_text())
    expected = manifest['esp32-wifi-lib']['files']['esp32c6/libnet80211.a']['sha256']
    assert hashlib.sha256(archive.read_bytes()).hexdigest() == expected
    vendor = out / 'ieee80211_debug.o'
    vendor.write_bytes(subprocess.check_output([prefix + 'ar', 'p', archive, vendor.name]))
    source = out / 'support.cpp'
    source.write_text(SUPPORT)
    flags = ['-march=rv32imc_zicsr', '-mabi=ilp32', '-msmall-data-limit=0', opt,
             '-ffunction-sections', '-fdata-sections', '-DESP32C6',
             '-I' + str(ROOT / 'RISCV/include'),
             '-I' + str(ROOT / 'RISCV/Espressif/ESP32C/ESP32C6/lib/include'),
             '-I' + str(ROOT / 'include')]
    objects = [vendor]
    for path in (source, ROOT / 'RISCV/Espressif/src/wifi_log_esp32c6.cpp',
                 ROOT / 'src/syslog.cpp', ROOT / 'src/device_intrf.cpp', ROOT / 'src/cfifo.c',
                 ROOT / 'RISCV/src/iatomic.c'):
        obj = out / (path.stem + '.o')
        language = ['-std=gnu++23', '-fno-exceptions', '-fno-rtti'] if path.suffix == '.cpp' else []
        compiler = prefix + ('g++' if language else 'gcc')
        # Compile validated library code as-is; strict warnings apply to the new adapter.
        warnings = ['-Wall', '-Wextra', '-Werror'] if path.name == 'wifi_log_esp32c6.cpp' else []
        subprocess.run([compiler, *flags, *language, *warnings, '-c', path, '-o', obj], check=True)
        objects.append(obj)
    elf = out / 'logging.elf'
    subprocess.run([prefix + 'g++', *flags, '-nostartfiles', '-nostdlib',
                    '-Wl,--gc-sections,--no-relax,-Ttext=0x10000,-Tdata=0x80000,-e,test_init',
                    *['-Wl,-u,' + name for name in ROOTS], *objects,
                    '-Wl,--start-group', '-lstdc++', '-lc_nano', '-lgcc', '-lnosys', '-Wl,--end-group',
                    '-o', elf], check=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    names = subprocess.check_output([prefix + 'nm', elf], text=True)
    assert not any(word in names for word in ('TimerInit', 'UartInit', 'Esp32WifiTimer'))
    return elf


class Machine:
    def __init__(self, path):
        self.cpu = Uc(UC_ARCH_RISCV, UC_MODE_RISCV32)
        self.cpu.mem_map(0x1000, 0x110000)
        with path.open('rb') as stream:
            elf = ELFFile(stream)
            for seg in elf.iter_segments():
                if seg['p_type'] == 'PT_LOAD':
                    self.cpu.mem_write(seg['p_vaddr'], seg.data())
            self.symbols = {s.name: s['st_value'] for s in
                            elf.get_section_by_name('.symtab').iter_symbols()
                            if s.name and s['st_shndx'] != 'SHN_UNDEF'}
        self.cpu.reg_write(UC_RISCV_REG_MSTATUS, 8)

    def word(self, address):
        return struct.unpack('<I', self.cpu.mem_read(address, 4))[0]

    def call(self, name, *args):
        before = self.cpu.reg_read(UC_RISCV_REG_MSTATUS)
        self.cpu.reg_write(UC_RISCV_REG_SP, 0x108000)
        self.cpu.reg_write(UC_RISCV_REG_RA, STOP)
        for reg, value in zip((UC_RISCV_REG_A0, UC_RISCV_REG_A1), args):
            self.cpu.reg_write(reg, value)
        self.cpu.emu_start(self.symbols[name], STOP, count=1000000)
        assert self.cpu.reg_read(UC_RISCV_REG_PC) == STOP, 'log call failed to return'
        assert self.cpu.reg_read(UC_RISCV_REG_MSTATUS) == before
        assert self.word(self.symbols['test_heap_calls']) == 0, 'formatting requested heap'
        return self.cpu.reg_read(UC_RISCV_REG_A0)

    def records(self):
        result = []
        while (ptr := self.call('test_take')):
            length = self.word(ptr)
            result.append(bytes(self.cpu.mem_read(ptr + 4, length)))
            assert self.cpu.mem_read(ptr + 4 + length, 1) == b'\0'
        return result


def check(elf):
    cases = 0
    for interrupts in (0, 8):
        m = Machine(elf)
        m.cpu.reg_write(UC_RISCV_REG_MSTATUS, interrupts)
        assert m.call('test_init', 8, 128) == 1
        table = bytes(m.cpu.mem_read(m.symbols['test_ops'], 488))
        assert all(b == 0xa5 for i, b in enumerate(table) if i not in range(332, 344))
        m.call('test_emit', 0)
        records = m.records()
        assert len(records) == 3
        assert b''.join(records) == b'E (1234) wifi:start failed: -42 a1b2c3d4 radio\n'
        for code, expected in ((1, b'retry=-7\r\n'), (2, b'n:-12 feed sta\r\n'),
                               (3, b'pp:1234567890\n'), (4, b'phy:ready\n'), (5, b'mesh:07\n')):
            m.call('test_emit', code)
            assert m.records() == [expected]
            cases += 1
        for code in (6, 7, 8, 10):
            m.call('test_emit', code)
            assert m.records() == []
            cases += 1
        m.call('test_dormant')
        assert m.call('test_emit', 2) == 0
        assert m.call('test_init', 2, 16) == 1
        assert m.call('test_emit', 9) == 15
        assert m.records() == [b'0' * 15]
        assert m.call('test_init', 2, 128) == 1
        for _ in range(20):
            m.call('test_emit', 4)
        assert m.records() == [b'phy:ready\n'] * 2
        assert m.call('test_init', 8, 128) == 1
        m.call('test_emit', 0)
        m.call('test_attach')
        m.call('test_emit', 1)
        m.call('test_flush')
        length = m.word(m.symbols['test_length'])
        output = bytes(m.cpu.mem_read(m.symbols['test_output'], length))
        assert output == b'E (1234) wifi:start failed: -42 a1b2c3d4 radio\nretry=-7\r\n'
        cases += 5
    return cases


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prefix', default='riscv-none-elf-')
    parser.add_argument('--package', type=Path, default=ROOT.parent / 'external/esp32-wifi')
    args = parser.parse_args()
    project = ROOT / 'RISCV/Espressif/ESP32C/ESP32C6/lib/ioc/.project'
    links = [x.findtext('name') for x in ET.parse(project).findall('linkedResources/link')]
    assert links.count('src/net/wifi_log_esp32c6.cpp') == 1
    with tempfile.TemporaryDirectory(prefix='wifi-log-') as directory:
        for opt in ('-O0', '-Os'):
            elf = build(Path(directory), args.prefix, args.package, opt)
            count = check(elf)
            print(f'ESP32-C6 Wi-Fi logging {opt}: {count} vendor/SysLog cases PASS')


if __name__ == '__main__':
    main()
