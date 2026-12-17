#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Execute the production C6 Wi-Fi memory callbacks on RV32, including AMOs."""
import argparse
from pathlib import Path
import random
import struct
import subprocess
import tempfile

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_RISCV, UC_MODE_RISCV32, UC_HOOK_CODE
from unicorn.riscv_const import (UC_RISCV_REG_A0, UC_RISCV_REG_A1, UC_RISCV_REG_A2,
                                UC_RISCV_REG_PC, UC_RISCV_REG_RA, UC_RISCV_REG_SP,
                                UC_RISCV_REG_MSTATUS)

ROOT = Path(__file__).resolve().parents[2]
OSI = 0x40820000
DESC = 0x40821000
POOL = 0x40830000
STOP = 0x420ff000
CALLBACKS = {'malloc': 172, 'free': 176, 'available': 184,
             'malloc_internal': 344, 'realloc_internal': 348,
             'calloc_internal': 352, 'zalloc_internal': 356,
             'wifi_malloc': 360, 'wifi_realloc': 364,
             'wifi_calloc': 368, 'wifi_zalloc': 372}
POOLS = [(POOL, 16, 32), (POOL + 512, 64, 4), (POOL + 768, 256, 2)]
CAPACITY = 1280


def build(out, prefix, opt):
    flags = ['-march=rv32imc_zicsr', '-mabi=ilp32', '-msmall-data-limit=0', opt]
    obj = out / 'memory.o'
    subprocess.run([prefix + 'g++', *flags, '-std=gnu++23', '-Wall', '-Wextra',
                    '-Werror', '-fno-exceptions', '-fno-rtti',
                    '-I' + str(ROOT / 'RISCV/Espressif/ESP32C/ESP32C6/lib/include'),
                    '-c', ROOT / 'RISCV/Espressif/src/wifi_mem_esp32c6.cpp',
                    '-o', obj], check=True)
    names = subprocess.check_output([prefix + 'nm', obj], text=True).splitlines()
    imports = {line.split()[-1] for line in names if line.split()[-2] == 'U'}
    assert imports <= {'memcpy', 'memset'}, imports
    entry = next(line.split()[-1] for line in names if 'Esp32WifiMemoryInit' in line)
    disasm = subprocess.check_output([prefix + 'objdump', '-d', obj], text=True)
    assert 'amoor.w.aq' in disasm and 'amoand.w.rl' in disasm
    assert '\tcsr' not in disasm and '__atomic_' not in disasm
    runtime = [subprocess.check_output([prefix + 'gcc', *flags,
               '-print-file-name=' + name], text=True).strip()
               for name in ('libc.a', 'libgcc.a')]
    elf = out / 'memory.elf'
    subprocess.run([prefix + 'ld', '--no-relax', '-Ttext=0x42000000',
                    '-Tdata=0x40810000', '-e', entry, obj, '--start-group',
                    *runtime, '--end-group', '-o', elf], check=True)
    return elf, entry


class Machine:
    def __init__(self, path, entry):
        self.cpu = Uc(UC_ARCH_RISCV, UC_MODE_RISCV32)
        self.cpu.mem_map(0x40800000, 0x80000)
        self.cpu.mem_map(0x42000000, 0x100000)
        with path.open('rb') as stream:
            elf = ELFFile(stream)
            for segment in elf.iter_segments():
                if segment['p_type'] == 'PT_LOAD':
                    self.cpu.mem_write(segment['p_vaddr'], segment.data())
            self.symbols = {s.name: s['st_value'] for s in elf.get_section_by_name('.symtab')
                            .iter_symbols() if s.name and s['st_shndx'] != 'SHN_UNDEF'}
        self.entry = self.symbols[entry]
        self.depth = 0
        self.inject = None
        self.pending = None
        self.cpu.reg_write(UC_RISCV_REG_MSTATUS, 8)
        self.cpu.hook_add(UC_HOOK_CODE, self.hook)
        self.cpu.mem_write(OSI, b'\xa5' * 512)
        self.cpu.mem_write(POOL, b'\xa5' * 8192)
        assert self.init() == 1
        self.callbacks = {name: self.word(OSI + offset) for name, offset in CALLBACKS.items()}
        # Binding must preserve every other callback and the ABI version/magic.
        changed = {offset + i for offset in CALLBACKS.values() for i in range(4)}
        assert all(value == 0xa5 for i, value in enumerate(self.read(OSI, 512)) if i not in changed)

    def word(self, address):
        return struct.unpack('<I', self.read(address, 4))[0]

    def read(self, address, size):
        return bytes(self.cpu.mem_read(address, size))

    def init(self, pools=POOLS, table=OSI, desc=DESC, count=None):
        for i, values in enumerate(pools):
            self.cpu.mem_write(DESC + i * 12, struct.pack('<III', *values))
        return self.call(self.entry, table, desc, len(pools) if count is None else count)

    def hook(self, cpu, address, size, _):
        if self.inject is None:
            return
        kind, callback = self.inject
        insn = int.from_bytes(cpu.mem_read(address, size), 'little')
        operation = (insn >> 27) & 31 if size == 4 and insn & 127 == 47 else -1
        match = ((kind == 'claim' and operation == 8) or
                 (kind == 'release' and operation == 12) or
                 address == self.symbols.get(kind))
        if match:
            self.pending = callback
            self.inject = None
            cpu.emu_stop()

    def call(self, address, *args):
        self.depth += 1
        self.cpu.reg_write(UC_RISCV_REG_SP, 0x4086d000 - self.depth * 0x1000)
        self.cpu.reg_write(UC_RISCV_REG_RA, STOP)
        for register, value in zip((UC_RISCV_REG_A0, UC_RISCV_REG_A1, UC_RISCV_REG_A2), args):
            self.cpu.reg_write(register, value)
        self.cpu.reg_write(UC_RISCV_REG_PC, address)
        while self.cpu.reg_read(UC_RISCV_REG_PC) != STOP:
            self.cpu.emu_start(self.cpu.reg_read(UC_RISCV_REG_PC), STOP, count=1000000)
            if self.pending is None:
                assert self.cpu.reg_read(UC_RISCV_REG_PC) == STOP, 'callback failed to return'
                break
            # Emulate a preempting caller, preserving all interrupted registers
            # and using a separate stack. Production instructions are unchanged.
            callback = self.pending
            self.pending = None
            saved = self.cpu.context_save()
            callback()
            self.cpu.context_restore(saved)
        result = self.cpu.reg_read(UC_RISCV_REG_A0)
        assert self.cpu.reg_read(UC_RISCV_REG_MSTATUS) & 8
        self.depth -= 1
        return result

    def op(self, name, *args):
        return self.call(self.callbacks[name], *args)


def check(elf, entry):
    m = Machine(elf, entry)
    table = m.read(OSI, 512)
    invalid = [([(POOL, 0, 1)], {}), ([(POOL, 7, 1)], {}),
               ([(POOL + 1, 16, 1)], {}), ([(POOL, 16, 0)], {}),
               ([(POOL, 16, 33)], {}), ([(POOL, 0xfffffff8, 32)], {}),
               ([(0x42000000, 16, 1)], {}), ([(0x50000000, 16, 1)], {}),
               ([(0x4087fff8, 16, 1)], {}), ([(0, 16, 1)], {}),
               ([(POOL, 16, 2), (POOL + 16, 32, 1)], {}),
               ([(POOL, 64, 1), (POOL + 64, 16, 1)], {}),
               (POOLS, {'count': 0}), (POOLS, {'count': 17}),
               (POOLS, {'table': 0}), (POOLS, {'desc': 0})]
    for pools, args in invalid:
        assert m.init(pools, **args) == 0
        assert m.read(OSI, 512) == table and m.op('available') == CAPACITY
    for name in ('malloc', 'malloc_internal', 'wifi_malloc'):
        for size in (0, 1, 8, 16, 17, 64, 65, 256, 257, 0xffffffff):
            ptr = m.op(name, size)
            assert bool(ptr) == (0 < size <= 256)
            if ptr:
                assert ptr % 8 == 0 and m.read(ptr, size) == b'\xa5' * size
                m.op('free', ptr)
    pointers = [m.op('malloc', 1) for _ in range(38)]
    assert len(set(pointers)) == 38 and 0 not in pointers
    assert pointers[31] == POOL + 31 * 16
    assert m.op('malloc', 1) == 0 and m.op('available') == 0
    for ptr in pointers:
        m.op('free', ptr)
    assert m.op('available') == CAPACITY
    for ptr in (0, POOL + 1, POOL + CAPACITY, 0xffffffff, pointers[0]):
        m.op('free', ptr)
        assert m.op('available') == CAPACITY
    for name in ('calloc_internal', 'wifi_calloc', 'zalloc_internal', 'wifi_zalloc'):
        m.cpu.mem_write(POOL, b'\xa5' * 32)
        ptr = m.op(name, 3, 3) if 'calloc' in name else m.op(name, 9)
        assert ptr == POOL and m.read(ptr, 32) == b'\0' * 9 + b'\xa5' * 23
        m.op('free', ptr)
        assert m.op(name, 0, 7) == 0
        if 'calloc' in name:
            assert m.op(name, 7, 0) == 0
            assert m.op(name, 0x80000001, 2) == 0
    for name in ('realloc_internal', 'wifi_realloc'):
        ptr = m.op(name, 0, 12)
        m.cpu.mem_write(ptr, b'abcdefghijklmnop')
        assert m.op(name, ptr, 8) == ptr
        assert m.op(name, ptr, 15) == ptr
        m.cpu.mem_write(POOL + 512, b'\xa5' * 64)
        grown = m.op(name, ptr, 40)
        assert grown == POOL + 512
        assert m.read(grown, 40) == b'abcdefghijklmno' + b'\xa5' * 25
        assert m.op(name, grown, 257) == 0 and m.op('available') == CAPACITY - 64
        assert m.read(grown, 15) == b'abcdefghijklmno'
        assert m.op(name, grown + 1, 16) == 0
        assert m.op(name, grown, 0) == 0 and m.op('available') == CAPACITY
        assert m.op(name, 0, 0) == 0
    # Exhaustion while growing must preserve the original allocation and data.
    large = [m.op('malloc', 65) for _ in range(2)]
    ptr = m.op('malloc', 8)
    m.cpu.mem_write(ptr, b'original')
    assert m.op('wifi_realloc', ptr, 100) == 0 and m.read(ptr, 8) == b'original'
    assert m.init([(POOL + 2048, 32, 2)]) == 0
    assert m.read(OSI, 512) == table
    for ptr in [*large, ptr]:
        m.op('free', ptr)
    assert m.init([(POOL + 2048, 32, 1), (POOL + 2080, 32, 1)]) == 1
    m.cpu.mem_write(DESC, b'\0' * 24)  # Descriptions were copied at initialization.
    pointers = [m.op('malloc', 32), m.op('malloc', 32)]
    assert pointers == [POOL + 2048, POOL + 2080]
    assert m.op('malloc', 1) == 0
    for ptr in pointers:
        m.op('free', ptr)
    assert m.init() == 1 and m.op('available') == CAPACITY

    # Actual native instructions must preserve ownership across preemption.
    nested = []
    m.inject = ('claim', lambda: nested.append(m.op('malloc', 8)))
    ptr = m.op('malloc', 8)
    assert nested == [POOL] and ptr == POOL + 16
    m.inject = ('release', lambda: m.op('free', nested[0]))
    m.op('free', ptr)
    assert m.inject is None and m.op('available') == CAPACITY
    ptr = m.op('malloc', 8)
    m.inject = ('release', lambda: nested.append(m.op('malloc', 8)))
    m.op('free', ptr)
    assert nested[-1] == POOL + 16 and m.op('available') == CAPACITY - 16
    m.op('free', nested[-1])
    m.inject = ('memset', lambda: nested.append(m.op('malloc', 8)))
    ptr = m.op('wifi_zalloc', 16)
    assert m.inject is None and ptr != nested[-1]
    assert m.read(ptr, 16) == b'\0' * 16
    m.cpu.mem_write(ptr, b'\x5a' * 16)
    m.inject = ('memcpy', lambda: nested.append(m.op('malloc', 40)))
    grown = m.op('wifi_realloc', ptr, 40)
    assert m.inject is None and grown != nested[-1]
    assert m.read(grown, 16) == b'\x5a' * 16
    for ptr in (grown, nested[-1], nested[-2]):
        m.op('free', ptr)
    assert m.op('available') == CAPACITY

    # Mixed allocation sizes and lifetimes, checked against independent bytes
    # and block capacity accounting. No target memory or peripheral model changes.
    rng = random.Random(60551)
    live = {}
    for _ in range(1000):
        if live and rng.randrange(3) == 0:
            ptr = rng.choice(list(live))
            old = live[ptr]
            size = rng.randrange(300)
            result = m.op('wifi_realloc', ptr, size)
            if result:
                assert m.read(result, min(size, len(old))) == old[:size]
                del live[ptr]
                live[result] = bytes([rng.randrange(256)]) * size
                m.cpu.mem_write(result, live[result])
            elif size == 0:
                del live[ptr]
        elif live and rng.randrange(3) == 0:
            ptr = rng.choice(list(live))
            m.op('free', ptr)
            del live[ptr]
        else:
            size = rng.randrange(300)
            ptr = m.op('wifi_calloc', 1, size)
            if ptr:
                assert ptr not in live and m.read(ptr, size) == b'\0' * size
                live[ptr] = bytes([rng.randrange(256)]) * size
                m.cpu.mem_write(ptr, live[ptr])
        used = 0
        for ptr, data in live.items():
            assert m.read(ptr, len(data)) == data
            used += next(size for base, size, count in POOLS if base <= ptr < base + size * count)
        assert m.op('available') == CAPACITY - used
    for ptr in live:
        m.op('free', ptr)
    assert m.op('available') == CAPACITY


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prefix', default='riscv-none-elf-')
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix='wifi-memory-') as directory:
        for opt in ('-O0', '-Os'):
            elf, entry = build(Path(directory), args.prefix, opt)
            check(elf, entry)
            print(f'ESP32-C6 Wi-Fi memory {opt}: callbacks, preemption and 1000 mixed operations PASS')


if __name__ == '__main__':
    main()
