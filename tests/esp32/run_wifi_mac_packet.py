#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 I-SYST inc.
"""Replay C6 MAC completion handling in actual managed Debug/Release ELFs.

The board captured eight EOF descriptors with owner31 still set and repeated
RX interrupts. The C6 reference names +C48 INT_ST, +C44 INT_RAW and +C40
INT_ENA. Model INT_ST = INT_RAW & INT_ENA and write-one-to-clear at +C4C.
No driver source, instruction or ELF is replaced. Application queue, logging,
callbacks and cycle-count calls are test doubles. DMA completion is injected;
this checks event retention and descriptor recycling, never RF reception.

Requires pyelftools and Unicorn with RV32 support.
"""

import argparse
from pathlib import Path
import struct
import zlib

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_RISCV, UC_MODE_RISCV32
from unicorn import UC_HOOK_CODE, UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE
from unicorn.riscv_const import (UC_RISCV_REG_A0, UC_RISCV_REG_A1,
                                UC_RISCV_REG_A2, UC_RISCV_REG_GP,
                                UC_RISCV_REG_MSTATUS, UC_RISCV_REG_PC,
                                UC_RISCV_REG_RA, UC_RISCV_REG_SP)

BASE = 0x600a4000
ENA, RAW, STATUS, CLEAR = (BASE + x for x in (0xc40, 0xc44, 0xc48, 0xc4c))
RX, TX = 1 << 14, 1 << 7
STOP, RX_CB, TX_CB = 0x4007f000, 0x4007f004, 0x4007f008
GUARD, CAPACITY, COUNT = 0xdeadbeef, 2048, 8
BOARD_CONTROLS = (0xc0650800, 0xc0650800, 0xc04c0800, 0xc0650800,
                  0xc0580800, 0xc06d0800, 0xc04c0800, 0xc0650800)


def packet(length, tag):
    """Synthetic beacon bytes; the supplied board log contains no payload."""
    frame = bytearray(36)
    frame[0] = 0x80
    frame[4:10] = b'\xff' * 6
    frame[10:16] = frame[16:22] = bytes.fromhex('021020304050')
    frame[24] = tag
    frame += b'\x00\x08C6-model\x03\x01\x0b'
    while len(frame) < length - 4:
        count = min(255, length - 4 - len(frame) - 2)
        assert count >= 0
        frame += bytes((221, count)) + bytes(count)
    frame += struct.pack('<I', zlib.crc32(frame))
    metadata = bytearray(92)
    metadata[0] = 201  # -55 dBm, synthetic.
    struct.pack_into('<H', metadata, 84, len(frame))
    return bytes(metadata + frame), bytes(frame)


class Machine:
    def __init__(self, path):
        self.cpu = Uc(UC_ARCH_RISCV, UC_MODE_RISCV32)
        for address, size in ((0x40000000, 0x80000), (0x40800000, 0x80000),
                              (0x42000000, 0x200000), (0x60000000, 0x100000)):
            self.cpu.mem_map(address, size)
        # Valid return instructions for the synthetic application callbacks.
        # Unicorn decodes the target before invoking its instruction hook.
        self.cpu.mem_write(STOP, bytes.fromhex('67800000') * 3)
        self.symbols = {}
        with path.open('rb') as stream:
            elf = ELFFile(stream)
            for segment in elf.iter_segments():
                if segment['p_type'] == 'PT_LOAD':
                    self.cpu.mem_write(segment['p_vaddr'], segment.data())
            owner = ''
            for symbol in elf.get_section_by_name('.symtab').iter_symbols():
                if symbol['st_info']['type'] == 'STT_FILE':
                    owner = symbol.name
                if symbol['st_info']['bind'] != 'STB_LOCAL' or owner == 'wifi_mac_packet_esp32c6.cpp':
                    if symbol['st_shndx'] != 'SHN_UNDEF':
                        self.symbols[symbol.name] = symbol['st_value']
        self.cpu.reg_write(UC_RISCV_REG_GP, self.symbols['__global_pointer$'])
        self.cpu.reg_write(UC_RISCV_REG_MSTATUS, 8)
        self.raw = self.enabled = self.refusals = 0
        self.queued = []
        self.received = []
        self.expected = []
        self.transmitted = []
        self.cleared = []
        self.hooks = {
            self.address('AppEvtHandlerQue'): 'queue',
            self.address('SysLogPrintf'): 'log',
            self.address('IOsonataRiscvCycle32'): 'cycles',
            self.address('MacFail'): 'fault',
            RX_CB: 'rx', TX_CB: 'tx'
        }
        self.cpu.hook_add(UC_HOOK_CODE, self.code)
        self.cpu.hook_add(UC_HOOK_MEM_READ, self.read_mmio,
                          begin=BASE, end=BASE + 0x1fff)
        self.cpu.hook_add(UC_HOOK_MEM_WRITE, self.write_mmio,
                          begin=BASE, end=BASE + 0x1fff)
        self.dma = self.address('s_Dma')
        self.desc = [self.dma + i * 12 for i in range(COUNT)]
        self.buffers = [self.dma + 96 + i * (CAPACITY + 4) for i in range(COUNT)]
        for i, desc in enumerate(self.desc):
            self.put(desc, 0x82000800, self.buffers[i], self.desc[i + 1] if i < 7 else 0)
            self.put(self.buffers[i] + CAPACITY, GUARD)
        self.put(self.dma + 96 + COUNT * (CAPACITY + 4) + 12 + 256, GUARD)
        self.put(self.address('s_pRxHead'), self.desc[0])
        self.put(self.address('s_pRxTail'), self.desc[-1])
        self.put(self.address('s_Cpu'), 160000000)
        self.put(self.address('s_Cfg'), RX_CB, TX_CB, 0)
        self.cpu.mem_write(self.address('s_bActive'), b'\x01')
        self.cpu.mem_write(self.address('s_bBuffers'), b'\x01')
        self.put(BASE + 0xc70, self.dma & 0xfff00000)
        self.put(BASE + 0x080, 0x88000000)
        self.put(BASE + 0x088, self.desc[0] & 0xfffff)
        self.enabled = RX | TX

    def address(self, name):
        matches = [value for symbol, value in self.symbols.items()
                   if symbol == name or symbol.startswith('_ZL' + str(len(name)) + name)
                   or symbol.startswith('_Z' + str(len(name)) + name)]
        assert len(matches) == 1, (name, matches)
        return matches[0]

    def word(self, address):
        return struct.unpack('<I', self.cpu.mem_read(address, 4))[0]

    def put(self, address, *values):
        self.cpu.mem_write(address, struct.pack('<' + 'I' * len(values), *values))

    def stats(self, index):
        return self.word(self.address('s_Stats') + index * 4)

    def read_mmio(self, cpu, access, address, size, value, data):
        if address in (ENA, RAW, STATUS):
            self.put(address, {ENA: self.enabled, RAW: self.raw,
                               STATUS: self.raw & self.enabled}[address])
        elif address == BASE + 0x080:
            self.put(address, self.word(address) & ~1)  # Reload completed.

    def write_mmio(self, cpu, access, address, size, value, data):
        if address == ENA:
            self.enabled = value
        elif address == CLEAR:
            self.cleared.append(value)
            self.raw &= ~value
        elif address == BASE + 0x084:
            self.put(BASE + 0x088, value & 0xfffff)
        elif address == BASE + 0xcb4:
            self.put(BASE + 0xcb8, self.word(BASE + 0xcb8) & ~value)

    def code(self, cpu, address, size, data):
        name = self.hooks.get(address)
        if name is None:
            return
        a0, a1, a2 = [cpu.reg_read(reg) for reg in
                      (UC_RISCV_REG_A0, UC_RISCV_REG_A1, UC_RISCV_REG_A2)]
        result = 0
        if name == 'queue':
            result = int(not self.refusals)
            if self.refusals:
                self.refusals -= 1
            else:
                self.queued.append((a2, a0, a1))
        elif name == 'fault':
            reason = bytes(cpu.mem_read(a0, 128)).split(b'\0')[0].decode()
            raise AssertionError('MAC fault: ' + reason)
        elif name == 'rx':
            pointer, length = struct.unpack('<II', cpu.mem_read(a0, 8))
            assert bytes(cpu.mem_read(a0 + 8, 2)) == bytes((201, 0))
            self.received.append(bytes(cpu.mem_read(pointer, length)))
        elif name == 'tx':
            self.transmitted.append((a0, a1))
        cpu.reg_write(UC_RISCV_REG_A0, result)
        cpu.reg_write(UC_RISCV_REG_PC, cpu.reg_read(UC_RISCV_REG_RA))

    def call(self, target, *args):
        address = self.address(target) if isinstance(target, str) else target
        self.cpu.reg_write(UC_RISCV_REG_SP, 0x4087f000)
        self.cpu.reg_write(UC_RISCV_REG_RA, STOP)
        for reg, arg in zip((UC_RISCV_REG_A0, UC_RISCV_REG_A1), args):
            self.cpu.reg_write(reg, arg)
        self.cpu.emu_start(address, STOP, count=1000000)
        assert self.cpu.reg_read(UC_RISCV_REG_PC) == STOP, target
        assert self.cpu.reg_read(UC_RISCV_REG_MSTATUS) == 8

    def receive(self, count, fragmented=False):
        desc = self.word(self.address('s_pRxHead'))
        fragments = []
        if fragmented:
            payload, frame = packet(3000, 1)
            fragments = [payload[:CAPACITY], payload[CAPACITY:]]
            self.expected.append(frame)
            count = 2
        for i in range(count):
            index = self.desc.index(desc)
            control = BOARD_CONTROLS[i]
            if fragmented:
                payload = fragments[i]
                control = 0x80000800 | (len(payload) << 14)
                if i == count - 1:
                    control |= 1 << 30
            else:
                length = (control >> 14) & 0x3fff
                payload, frame = packet(length - 92, i)
                self.expected.append(frame)
                assert len(payload) == length
            self.cpu.mem_write(self.buffers[index], payload)
            self.put(desc, control)
            self.put(BASE + 0x08c, 0x01000000 | (desc & 0xfffff))
            desc = self.word(desc + 8)
        self.put(BASE + 0x088, desc & 0xfffff)
        self.raw |= RX

    def interrupt(self):
        assert self.raw & self.enabled
        self.call('MacInterrupt')
        assert self.enabled == 0

    def dispatch(self):
        assert len(self.queued) == 1
        handler, event, context = self.queued.pop(0)
        self.call(handler, event, context)

    def verify(self, frames, recycled):
        assert self.stats(2) == frames, ('RX frames', self.stats(2), frames)
        assert self.stats(6) == recycled, ('recycled', self.stats(6), recycled)
        assert self.received == self.expected
        assert not self.raw & RX, ('uncleared RX', hex(self.raw))
        assert self.enabled == 0
        self.call('WifiMacPacketCheckStatus')
        assert self.enabled == RX | TX
        head = self.word(self.address('s_pRxHead'))
        seen = []
        while head:
            assert head not in seen
            seen.append(head)
            index = self.desc.index(head)
            assert self.word(head) == 0x82000800
            assert self.word(head + 4) == self.buffers[index]
            assert self.word(self.buffers[index] + CAPACITY) == GUARD
            head = self.word(head + 8)
        assert len(seen) == COUNT
        assert seen[-1] == self.word(self.address('s_pRxTail'))


def check(path):
    cases = 0
    for count in (1, 3, 8):
        m = Machine(path)
        m.raw = 1 << 3  # Disabled, unrelated event must not be cleared.
        m.receive(count)
        m.interrupt()
        assert m.raw & RX and not m.raw & m.enabled
        m.dispatch()
        m.verify(count, count)
        assert m.raw == 1 << 3
        assert m.stats(7) == int(count == 8)
        cases += 1
    m = Machine(path)
    for batch in range(16):
        m.receive(8)
        m.interrupt()
        m.dispatch()
        m.verify((batch + 1) * 8, (batch + 1) * 8)
    assert m.stats(0) == 16 and m.stats(7) == 16
    cases += 1
    m = Machine(path)
    m.receive(2, fragmented=True)
    m.interrupt()
    m.dispatch()
    m.verify(1, 2)
    cases += 1
    m = Machine(path)
    m.refusals = 1
    m.receive(8)
    m.interrupt()
    assert not m.queued and m.stats(6) == 0 and m.raw & RX
    m.call('WifiMacPacketCheckStatus')
    assert m.stats(12) == 1
    m.dispatch()
    m.verify(8, 8)
    cases += 1
    m = Machine(path)
    m.receive(8)
    m.interrupt()
    m.call('WifiMacPacketHoldRx', 1)
    m.dispatch()
    m.call('WifiMacPacketCheckStatus')
    assert not m.queued and m.stats(6) == 0 and m.raw & RX and m.enabled == 0
    m.call('WifiMacPacketHoldRx', 0)
    m.call('WifiMacPacketCheckStatus')
    m.dispatch()
    m.verify(8, 8)
    cases += 1
    for simultaneous in (False, True):
        m = Machine(path)
        m.receive(1)
        if simultaneous:
            m.raw |= TX
        m.interrupt()
        m.raw |= TX
        m.cpu.mem_write(m.address('s_bTx'), b'\x01')
        m.cpu.mem_write(m.address('s_bAck'), b'\x01')
        m.put(BASE + 0xcb8, 1)
        m.dispatch()
        m.verify(1, 1)
        assert m.stats(10) == 1 and m.transmitted == [(0, 1)]
        if not simultaneous:
            # TX arrived while MAC IRQs were masked; rearm delivers it.
            assert m.raw & TX
            m.interrupt()
            m.dispatch()
            m.verify(1, 1)
        assert m.raw == 0 and m.stats(1) == 1
        assert m.stats(10) == 1 and m.transmitted == [(0, 1)]
        cases += 1
    return cases


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('elf', type=Path, nargs='+')
    args = parser.parse_args()
    for path in args.elf:
        cases = check(path)
        print(f'{path.parent.name}: {cases} MAC event/DMA cases PASS; RF NOT MODELED')


if __name__ == '__main__':
    main()
