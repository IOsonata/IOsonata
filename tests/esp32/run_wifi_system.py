#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Execute the production C6 Wi-Fi radio random bytes and time against MMIO on RV32."""
import argparse
from pathlib import Path
import struct
import subprocess
import tempfile
import xml.etree.ElementTree as ET

from elftools.elf.elffile import ELFFile
from unicorn import (Uc, UC_ARCH_RISCV, UC_MODE_RISCV32,
                     UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE)
from unicorn.riscv_const import (UC_RISCV_REG_A0, UC_RISCV_REG_A1,
                                UC_RISCV_REG_MSTATUS, UC_RISCV_REG_PC,
                                UC_RISCV_REG_RA, UC_RISCV_REG_SP)

ROOT = Path(__file__).resolve().parents[2]
BUFFER = 0x91000
STOP = 0x10f000
SYSTIMER = 0x6000a000
RNG = 0x600b2800


def build(out, prefix, opt):
    flags = ['-march=rv32imc_zicsr', '-mabi=ilp32', '-msmall-data-limit=0', opt,
             '-ffunction-sections', '-fdata-sections', '-DESP32C6',
             '-I' + str(ROOT / 'RISCV/include'),
             '-I' + str(ROOT / 'RISCV/Espressif/include'),
             '-I' + str(ROOT / 'RISCV/Espressif/ESP32C/ESP32C6/lib/include'),
             '-I' + str(ROOT / 'include')]
    objects = []
    for name in ('wifi_sys_esp32c6', 'wifi_evt_esp32c6'):
        obj = out / (name + '.o')
        subprocess.run([prefix + 'g++', *flags, '-std=gnu++23', '-Wall', '-Wextra',
                        '-Werror', '-fno-exceptions', '-fno-rtti', '-c',
                        ROOT / 'RISCV/Espressif/src' / (name + '.cpp'), '-o', obj],
                       check=True)
        objects.append(obj)
    names = subprocess.check_output([prefix + 'nm', objects[0]], text=True).splitlines()
    entry = next(line.split()[-1] for line in names if 'Esp32WifiRandom' in line)
    runtime = subprocess.check_output([prefix + 'gcc', *flags,
                                      '-print-libgcc-file-name'], text=True).strip()
    elf = out / 'system.elf'
    subprocess.run([prefix + 'ld', '--gc-sections', '--no-relax', '-Ttext=0x10000',
                    '-Tdata=0x80000', '-e', entry, '-u', '_Z13Esp32WifiTimev', *objects, runtime,
                    '-o', elf], check=True)
    # A real final link, with no unresolved-symbol suppression, Timer driver,
    # allocator, UART, Bluetooth or test replacements for production functions.
    symbols = subprocess.check_output([prefix + 'nm', elf], text=True)
    assert not any(word in symbols for word in
                   ('TimerInit', 'TimerEnableTrigger', 'malloc', 'Esp32WifiTimer'))
    disasm = subprocess.check_output([prefix + 'objdump', '-d', elf], text=True)
    assert '\tcsr' not in disasm
    return elf, entry


class Machine:
    def __init__(self, path, entry):
        self.cpu = Uc(UC_ARCH_RISCV, UC_MODE_RISCV32)
        self.cpu.mem_map(0x1000, 0x110000)
        self.cpu.mem_map(SYSTIMER, 0x1000)
        self.cpu.mem_map(RNG & ~0xfff, 0x1000)
        with path.open('rb') as stream:
            elf = ELFFile(stream)
            for segment in elf.iter_segments():
                if segment['p_type'] == 'PT_LOAD':
                    self.cpu.mem_write(segment['p_vaddr'], segment.data())
            self.symbols = {s.name: s['st_value'] for s in
                            elf.get_section_by_name('.symtab').iter_symbols()
                            if s.name and s['st_shndx'] != 'SHN_UNDEF'}
        self.random = self.symbols[entry]
        self.time = self.symbols['_Z13Esp32WifiTimev']
        self.ticks = 0
        self.advance = False
        self.samples = []
        self.writes = []
        self.cpu.hook_add(UC_HOOK_MEM_READ, self.read_mmio, begin=SYSTIMER,
                          end=SYSTIMER + 0xfff)
        self.cpu.hook_add(UC_HOOK_MEM_READ, self.read_rng, begin=RNG + 8, end=RNG + 11)
        self.cpu.hook_add(UC_HOOK_MEM_WRITE, self.write_mmio, begin=0x60000000,
                          end=0x600fffff)
        self.cpu.reg_write(UC_RISCV_REG_MSTATUS, 8)

    def read(self, address, size):
        return bytes(self.cpu.mem_read(address, size))

    def word(self, address):
        return struct.unpack('<I', self.read(address, 4))[0]

    def read_mmio(self, cpu, access, address, size, value, data):
        if address == SYSTIMER + 4:
            if self.advance:
                self.ticks = (self.ticks + 16) & ((1 << 52) - 1)
            cpu.mem_write(address, struct.pack('<I', (1 << 30) | (1 << 29)))
            cpu.mem_write(SYSTIMER + 0x40, struct.pack('<II', self.ticks >> 32,
                                                       self.ticks & 0xffffffff))

    def read_rng(self, cpu, access, address, size, value, data):
        assert self.word(RNG) & (1 << 24), 'RNG clock disabled'
        now = self.ticks >> 4
        if self.samples:
            assert (now - self.samples[-1][0]) & ((1 << 48) - 1) >= 16
        byte = (len(self.samples) * 73 + 0xa5) & 255
        cpu.mem_write(RNG + 8, struct.pack('<I', 0x12345600 | byte))
        # Model an unrelated bit changing during the operation: restoring
        # the old whole register would overwrite it.
        cpu.mem_write(RNG, struct.pack('<I', self.word(RNG) ^ (1 << 20)))
        self.samples.append((now, byte))

    def write_mmio(self, cpu, access, address, size, value, data):
        self.writes.append((address, size, value))

    def call(self, address, *args):
        before = self.cpu.reg_read(UC_RISCV_REG_MSTATUS)
        self.cpu.reg_write(UC_RISCV_REG_SP, 0x100000)
        self.cpu.reg_write(UC_RISCV_REG_RA, STOP)
        for register, value in zip((UC_RISCV_REG_A0, UC_RISCV_REG_A1), args):
            self.cpu.reg_write(register, value)
        self.cpu.emu_start(address, STOP, count=100000)
        assert self.cpu.reg_read(UC_RISCV_REG_PC) == STOP, 'function failed to return'
        assert self.cpu.reg_read(UC_RISCV_REG_MSTATUS) == before
        return self.cpu.reg_read(UC_RISCV_REG_A0)


def check_time(elf, entry):
    m = Machine(elf, entry)
    values = (0, 1, 999, 1000, 999999, 1000000, 1000001,
              (1 << 32) - 1, 1 << 32, ((1 << 32) - 1) * 1000,
              (1 << 32) * 1000, ((1 << 32) + 1) * 1000,
              ((1 << 52) - 1) // 16)
    for enabled in (0, 8):
        m.cpu.reg_write(UC_RISCV_REG_MSTATUS, enabled)
        for now in values:
            m.ticks = now * 16 + 15
            lo = m.call(m.time)
            hi = m.cpu.reg_read(UC_RISCV_REG_A1)
            assert lo | (hi << 32) == now
    assert set(m.writes) == {(SYSTIMER + 4, 4, 1 << 30)}


def check_random(elf, entry):
    cases = 0
    for interrupts in (0, 8):
        m = Machine(elf, entry)
        m.cpu.reg_write(UC_RISCV_REG_MSTATUS, interrupts)
        assert m.call(m.random, 0, 0) == 0
        assert m.call(m.random, 0, 1) == 0xffffffff
        assert m.writes == [] and not m.samples
        m.advance = True
        for clock_enabled in (0, 1 << 24):
            for size in (1, 2, 3, 4, 5, 31, 32, 65):
                original_clock = 0x80000007 | clock_enabled
                m.cpu.mem_write(RNG, struct.pack('<I', original_clock))
                # Exercise the physical 52-bit SYSTIMER rollover during pacing.
                m.ticks = ((1 << 48) - 8) * 16
                m.samples.clear()
                m.cpu.mem_write(BUFFER, b'\xa5' * 80)
                assert m.call(m.random, BUFFER + 1, size) == 0
                assert len(m.samples) == size
                assert ((m.samples[0][0] - ((1 << 48) - 7)) & ((1 << 48) - 1)) >= 16
                expected = bytes(byte for _, byte in m.samples)
                assert m.read(BUFFER, 80) == b'\xa5' + expected + b'\xa5' * (79 - size)
                assert m.word(RNG) == original_clock ^ ((size & 1) << 20)
                cases += 1
        assert {a for a, _, _ in m.writes} == {SYSTIMER + 4, RNG}
    return cases


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prefix', default='riscv-none-elf-')
    args = parser.parse_args()
    project = ROOT / 'RISCV/Espressif/ESP32C/ESP32C6/lib/ioc/.project'
    names = [link.findtext('name') for link in ET.parse(project).findall('linkedResources/link')]
    assert names.count('src/net/wifi_sys_esp32c6.cpp') == 1
    with tempfile.TemporaryDirectory(prefix='wifi-system-') as directory:
        for opt in ('-O0', '-Os'):
            elf, entry = build(Path(directory), args.prefix, opt)
            check_time(elf, entry)
            cases = check_random(elf, entry)
            print(f'ESP32-C6 Wi-Fi system {opt}: time, {cases} RNG cases and interrupt state PASS')


if __name__ == '__main__':
    main()
