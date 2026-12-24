#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 I-SYST inc.
"""Replay C6, C61, C5 and C3 MAC completion handling in actual managed Debug/Release ELFs.

The board captured eight EOF descriptors with owner31 still set and repeated
RX interrupts. The C6 reference names +C48 INT_ST, +C44 INT_RAW and +C40
INT_ENA. Model INT_ST = INT_RAW & INT_ENA and write-one-to-clear at +C4C.
No driver source or managed ELF instruction is replaced. Application queue,
logging, callbacks, PHY/reset calls and the C6 cycle CSR are test doubles.
DMA completion and MAC busy/idle transitions are injected. Frames exclude the
hardware-stripped FCS; metadata retains its on-air length. This checks event
retention, frame bounds, recycling and startup ordering, never RF or timing.
DMA follows hardware RX_NEXT. The board's failed active rebind after exhaustion
is a regression condition; idle/attachment failures can be injected separately.

The C61 and C5 (Wi-Fi MAC version 3, found by phy_chip_set_chan) differ here
in the 56-byte receive metadata, the block busy mask 0xE000 (the model busies
bit 15, which the C6 mask does not hold), the PHY channel function and the
CSI capture enable they clear. The C5 power table has three bytes per rate
(s_Power size). The register addresses this model uses are the same;
run_wifi_mac_tx and the others use C61_MOVED for those that moved.

The C3 (first MAC generation, MAC at 0x60033000) has the registers of this
model at other offsets (C3_MOVED), DMA descriptors with twelve-bit size and
length (length in bits 23:12), 44 bytes of receive metadata followed by a
four-byte trailer with the RX state in byte 3, no power tables and no HE
settings (RX control bit 27 stays clear). It keeps the CSI capture off as
the C61. Its data RAM is at 0x3FC80000.

Requires pyelftools and Unicorn with RV32 support.
"""

import argparse
from pathlib import Path
import struct

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_RISCV, UC_MODE_RISCV32
from unicorn import UC_HOOK_CODE, UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE
from unicorn.riscv_const import (UC_RISCV_REG_A0, UC_RISCV_REG_A1,
                                UC_RISCV_REG_A2, UC_RISCV_REG_A3, UC_RISCV_REG_A4,
                                UC_RISCV_REG_A5, UC_RISCV_REG_A6, UC_RISCV_REG_A7, UC_RISCV_REG_GP,
                                UC_RISCV_REG_MSTATUS, UC_RISCV_REG_PC,
                                UC_RISCV_REG_RA, UC_RISCV_REG_SP,
                                UC_RISCV_REG_X0)

BASE = 0x600a4000
ENA, RAW, STATUS, CLEAR = (BASE + x for x in (0xc40, 0xc44, 0xc48, 0xc4c))
RX, TX = 1 << 14, 1 << 7
COLLISION, LIFETIME = 1 << 8, 1 << 19
EVENTS = RX | TX | COLLISION | LIFETIME
STOP, RX_CB, TX_CB = 0x4007f000, 0x4007f004, 0x4007f008
GUARD, CAPACITY, COUNT = 0xdeadbeef, 2048, 8
# Transmit descriptors (one per MPDU of an A-MPDU), copy buffer of a frame
# sent from outside the transmit memory, transmit memory of the caller's queue
TX_DESC_COUNT, TX_MEMORY, TX_QUEUE = 8, 2048, 13312
TX_EVENTS = EVENTS & ~RX
BOARD_CONTROLS = (0xc0650800, 0xc0650800, 0xc04c0800, 0xc0650800,
                  0xc0580800, 0xc06d0800, 0xc04c0800, 0xc0650800)


# C6 MAC offsets that the C61 (Wi-Fi MAC version 3) moved: TX slot 0 and
# block ack entry 0, from the vendor C6 and C61 code (traced by address).
# The block ack entry stride is 40 on the C6 and 36 on the C61.
C61_MOVED = {0x1488: 0x14b0, 0x148c: 0x14b4, 0x1490: 0x14b8, 0x1494: 0x14c0,
             0x14ac: 0x14d8, 0x14b0: 0x14dc, 0x14b8: 0x14e4, 0x14bc: 0x14e8,
             0x14c0: 0x14ec, 0x14d4: 0x1500, 0x14d8: 0x1504, 0x14dc: 0x1508,
             0x14e8: 0x1514, 0x290: 0x274, 0x294: 0x278, 0x298: 0x27c,
             0x2a0: 0x284, 0x2a8: 0x28c, 0x2b0: 0x294, 0x2b4: 0x298}


# C6 MAC offsets of this model that the C3 has elsewhere: RX control, list
# base, next and last, receive policy, interrupt enable, raw, status and
# clear, DMA address high bits, block control, TX error clear and error, TX
# done clear and done, queue 0 EDCA and queue word, ready.
C3_MOVED = {0x080: 0x084, 0x084: 0x088, 0x088: 0x08c, 0x08c: 0x090, 0x098: 0x09c,
            0xc40: 0xc34, 0xc44: 0xc38, 0xc48: 0xc3c, 0xc4c: 0xc40, 0xc70: 0xc64,
            0xca8: 0xca0, 0xcac: 0xca4, 0xcb0: 0xca8, 0xcb4: 0xcac, 0xcb8: 0xcb0,
            0xd68: 0xd04, 0xd6c: 0xd08, 0xddc: 0xd14}
C3_BASE = 0x60033000


def packet(length, tag, padding=0, meta=84, trailer=8):
    """Synthetic beacon; DMA strips FCS and can end with alignment bytes."""
    frame = bytearray(36)
    frame[0] = 0x80
    frame[4:10] = b'\xff' * 6
    frame[10:16] = frame[16:22] = bytes.fromhex('021020304050')
    frame[24] = tag
    frame += b'\x00\x08C6-model\x03\x01\x0b'
    while len(frame) < length - padding:
        count = min(255, length - padding - len(frame) - 2)
        assert count >= 0
        frame += bytes((221, count)) + bytes(count)
    metadata = bytearray(meta + trailer)
    metadata[0] = 201  # -55 dBm, synthetic.
    struct.pack_into('<H', metadata, meta, len(frame) + 4)
    return bytes(metadata + frame + b'\xa5' * padding), bytes(frame)


class Machine:
    def __init__(self, path):
        self.cpu = Uc(UC_ARCH_RISCV, UC_MODE_RISCV32)
        for address, size in ((0x40000000, 0x80000), (0x40800000, 0x80000),
                              (0x42000000, 0x200000), (0x60000000, 0x100000),
                              (0x3fc80000, 0x60000), (0x40370000, 0x70000)):
            self.cpu.mem_map(address, size)
        # Valid return instructions for the synthetic application callbacks.
        # Unicorn decodes the target before invoking its instruction hook.
        self.cpu.mem_write(STOP, bytes.fromhex('67800000') * 3)
        self.symbols = {}
        self.sizes = {}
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
                        self.sizes[symbol.name] = symbol['st_size']
        self.cpu.reg_write(UC_RISCV_REG_GP, self.symbols['__global_pointer$'])
        self.c61 = 'phy_chip_set_chan' in self.symbols
        # C3 data RAM is at 0x3FC80000, the others at 0x40800000
        self.c3 = self.address('s_Dma') < 0x40000000
        self.base = C3_BASE if self.c3 else BASE
        self.stack = 0x3fcdf000 if self.c3 else 0x4087f000
        self.dma_shift = 12 if self.c3 else 14
        self.trailer, self.state_byte = (4, 3) if self.c3 else (8, 4)
        self.recycled = 0x80000000 | (CAPACITY << self.dma_shift) | CAPACITY
        self.rx_on = 0x80000000 if self.c3 else 0x88000000
        self.csi_cleared = self.c61 or self.c3
        # The C3 takes bit 24 as a received frame as well as bit 14
        self.rx = RX | ((1 << 24) if self.c3 else 0)
        self.events = EVENTS | self.rx
        self.tx_events = self.events & ~self.rx
        self.rx_event = RX
        self.r_ena, self.r_raw, self.r_status, self.r_clear = (
            self.reg(x) for x in (0xc40, 0xc44, 0xc48, 0xc4c))
        self.meta = 44 if self.c3 else 56 if self.c61 else 84
        self.busy_mask = 0xe000 if self.c61 else 0x6000
        # Bit 15 is busy only in the C61 mask
        self.busy_bit = 0x8000 if self.c61 else 0x4000
        self.ba_stride = 36 if self.c61 else 40
        self.ba_enable = 0xc0000001 if self.c61 else 0xc0000005
        # phy_get_max_pwr bytes per rate: three on the C5, two on the C6 and C61
        # and none on the C3
        power = [n for n in self.sizes if n.endswith('s_Power') or n.startswith('_ZL7s_Power')]
        self.power_bytes = self.sizes[power[0]] // 43 if power else 0
        assert self.power_bytes in ((0,) if self.c3 else (2, 3))
        self.cpu.reg_write(UC_RISCV_REG_MSTATUS, 8)
        self.raw = self.enabled = self.refusals = 0
        self.queued = []
        self.received = []
        self.expected = []
        self.transmitted = []
        self.cleared = []
        self.cycles = 0
        self.channel_setup = False
        self.block_busy = 0
        self.busy_reads = 0
        self.keep_busy = False
        self.block_stopped = False
        self.ready_requested = False
        self.setup_binds = 0
        self.needs_idle = False
        self.reject_bind = False
        self.rejected_binds = 0
        self.rebinds = 0
        self.fill_on_restart = False
        self.pending_fill = False
        self.tx_during_stop = False
        self.resets = 0
        self.csi_at_reset = False
        self.hooks = {
            self.address('AppEvtHandlerQue'): 'queue',
            self.address('SysLogPrintf'): 'log',
            self.address('IOsonataRiscvCycle32'): 'cycles',
            self.address('MacFail'): 'fault',
            self.address('phy_wifi_enable_set'): 'phy',
            self.address('phy_chip_set_chan' if self.c61 else 'chip_v7_set_chan'): 'channel',
            self.address('phy_disable_low_rate'): 'phy',
            self.address('Esp32PhyMac'): 'mac',
            self.address('Esp32WifiReset'): 'reset',
            RX_CB: 'rx', TX_CB: 'tx'
        }
        if self.power_bytes:
            self.hooks[self.address('phy_get_max_pwr')] = 'power'
        # The ROM is not part of the managed ELF. Give its modeled PHY
        # entry a valid instruction so Unicorn reaches the callback hook.
        self.cpu.mem_write(self.address('phy_disable_low_rate'), bytes.fromhex('67800000'))
        self.cpu.hook_add(UC_HOOK_CODE, self.code)
        self.cpu.hook_add(UC_HOOK_MEM_READ, self.read_mmio,
                          begin=self.base, end=self.base + 0x1fff)
        self.cpu.hook_add(UC_HOOK_MEM_WRITE, self.write_mmio,
                          begin=self.base, end=self.base + 0x1fff)
        self.dma = self.address('s_Dma')
        self.desc = [self.dma + i * 12 for i in range(COUNT)]
        self.buffers = [self.dma + 96 + i * (CAPACITY + 4) for i in range(COUNT)]
        for i, desc in enumerate(self.desc):
            self.put(desc, self.recycled, self.buffers[i], self.desc[i + 1] if i < 7 else 0)
            self.put(self.buffers[i] + CAPACITY, GUARD)
        self.txdesc = self.dma + 96 + COUNT * (CAPACITY + 4)
        self.txbuf = self.txdesc + 12 * TX_DESC_COUNT
        self.txqueue = self.txbuf + TX_MEMORY + 4
        self.put(self.txbuf + TX_MEMORY, GUARD)
        self.put(self.address('s_pRxHead'), self.desc[0])
        self.put(self.address('s_pRxTail'), self.desc[-1])
        self.put(self.address('s_Cpu'), 160000000)
        self.put(self.address('SystemusCycleFactor'), 160 << 16)
        self.put(self.address('SystemmsCycleCnt'), 160000)
        self.put(self.address('s_Cfg'), RX_CB, TX_CB, 0)
        self.cpu.mem_write(self.address('s_bActive'), b'\x01')
        self.cpu.mem_write(self.address('s_bBuffers'), b'\x01')
        self.put(self.reg(0xc70), self.dma & 0xfff00000)
        self.put(self.reg(0x080), self.rx_on)
        self.put(self.reg(0x088), self.desc[0] & 0xfffff)
        self.enabled = self.events

    def address(self, name):
        matches = [value for symbol, value in self.symbols.items()
                   if symbol == name or symbol.startswith('_ZL' + str(len(name)) + name)
                   or symbol.startswith('_Z' + str(len(name)) + name)]
        assert len(matches) == 1, (name, matches)
        return matches[0]

    def off(self, offset):
        """MAC register offset of this chip for a C6 offset."""
        return C61_MOVED.get(offset, offset) if self.c61 else offset

    def reg(self, offset):
        """MAC register address of this chip for a C6 offset of this model."""
        return self.base + (C3_MOVED.get(offset, offset) if self.c3 else offset)

    def control(self, length, last=True):
        """Received descriptor: owner, EOF, length and the buffer size."""
        return (0x80000000 | (0x40000000 if last else 0) |
                (length << self.dma_shift) | CAPACITY)

    def word(self, address):
        return struct.unpack('<I', self.cpu.mem_read(address, 4))[0]

    def put(self, address, *values):
        self.cpu.mem_write(address, struct.pack('<' + 'I' * len(values), *values))

    def stats(self, index):
        return self.word(self.address('s_Stats') + index * 4)

    def read_mmio(self, cpu, access, address, size, value, data):
        if address in (self.r_ena, self.r_raw, self.r_status):
            self.put(address, {self.r_ena: self.enabled, self.r_raw: self.raw,
                               self.r_status: self.raw & self.enabled}[address])
        elif address == self.reg(0x080):
            self.put(address, self.word(address) & ~1)  # Reload completed.
        elif self.channel_setup and address == self.reg(0xddc):
            self.put(address, int(self.ready_requested))
        elif address == self.reg(0xca8):
            if self.block_stopped and not self.keep_busy:
                self.busy_reads += 1
                if self.busy_reads == 2 and self.tx_during_stop:
                    self.tx_during_stop = False
                    self.put(self.reg(0xcb8), 1)
                    self.raw |= TX
                if self.busy_reads >= 3:
                    self.block_busy = 0
            self.put(address, (self.word(address) & ~self.busy_mask) | self.block_busy)
        elif address == self.reg(0x088) and self.pending_fill:
            self.pending_fill = False
            self.receive(COUNT)

    def write_mmio(self, cpu, access, address, size, value, data):
        if address == self.r_ena:
            self.enabled = value
        elif address == self.r_clear:
            self.cleared.append(value)
            self.raw &= ~value
        elif address == self.reg(0x084):
            if self.needs_idle:
                # Reproduce the board's lost active rebind after full-list
                # exhaustion. Idle recovery is checked as a sequence, not
                # asserted to be a complete physical model of the MAC.
                if (not self.block_stopped or self.block_busy or
                        self.word(self.reg(0x080)) & 0x80000000 or self.reject_bind):
                    self.rejected_binds += 1
                    return
                self.rebinds += 1
                self.needs_idle = False
                self.pending_fill = self.fill_on_restart
                self.fill_on_restart = False
            if self.channel_setup:
                assert self.block_stopped and not self.block_busy, 'RX bound before MAC idle'
                self.setup_binds += 1
            self.put(self.reg(0x088), value & 0xfffff)
        elif address == self.reg(0xca8):
            self.block_stopped = value & 0x00ff1000 == 0x00ff1000
            if self.block_stopped and self.channel_setup:
                assert self.ready_requested, 'Block stop before ready'
        elif self.channel_setup and address == self.reg(0xddc):
            self.ready_requested = bool(value & 2)
        elif address == self.reg(0xcb4):
            self.put(self.reg(0xcb8), self.word(self.reg(0xcb8)) & ~value)
        elif address == self.reg(0xcac):
            self.put(self.reg(0xcb0), self.word(self.reg(0xcb0)) & ~value)

    def code(self, cpu, address, size, data):
        # Model the C6 cycle CSR used by unchanged, inline IOsonata delays.
        # This is sequencing coverage, not a measurement of hardware timing.
        if size == 4:
            instruction = self.word(address)
            if instruction & 0xfffff07f == 0x7e202073:
                self.cycles += 160
                cpu.reg_write(UC_RISCV_REG_X0 + ((instruction >> 7) & 31), self.cycles)
                cpu.reg_write(UC_RISCV_REG_PC, address + 4)
                return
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
        elif name == 'channel':
            self.block_busy = self.busy_bit
            self.busy_reads = 0
        elif name == 'power':
            # A different value in each byte of each rate, so that the
            # byte the tables take is seen
            cpu.mem_write(a1, bytes((a0 + 1, 0x14, a0 + 0x21)[:self.power_bytes]))
        elif name == 'mac':
            cpu.mem_write(a0, bytes.fromhex('021020304050'))
        elif name == 'reset':
            self.resets += 1
            cpu.mem_write(self.base, bytes(0x2000))
            self.put(self.reg(0x080), 0x80000000)
            if self.csi_at_reset:
                self.put(self.reg(0x098), 0x00800000)
            self.put(self.reg(0xc70), self.dma & 0xfff00000)
            self.raw = self.enabled = 0
            self.ready_requested = self.block_stopped = False
        elif name == 'cycles':
            result = self.cycles
        cpu.reg_write(UC_RISCV_REG_A0, result)
        cpu.reg_write(UC_RISCV_REG_PC, cpu.reg_read(UC_RISCV_REG_RA))

    def call(self, target, *args):
        address = self.address(target) if isinstance(target, str) else target
        self.cpu.reg_write(UC_RISCV_REG_SP, self.stack)
        self.cpu.reg_write(UC_RISCV_REG_RA, STOP)
        for reg, arg in zip((UC_RISCV_REG_A0, UC_RISCV_REG_A1, UC_RISCV_REG_A2,
                             UC_RISCV_REG_A3, UC_RISCV_REG_A4, UC_RISCV_REG_A5,
                             UC_RISCV_REG_A6, UC_RISCV_REG_A7), args):
            self.cpu.reg_write(reg, arg)
        self.cpu.emu_start(address, STOP, count=1000000)
        assert self.cpu.reg_read(UC_RISCV_REG_PC) == STOP, target
        assert self.cpu.reg_read(UC_RISCV_REG_MSTATUS) == 8

    def receive(self, count, fragmented=False, padding=0, state=0):
        # DMA must use the hardware next pointer. Starting from the software
        # head hid the board's failed restart in the previous model.
        assert self.word(self.reg(0x080)) & 0x80000000, 'RX disabled'
        pointer = self.word(self.reg(0x088)) & 0xfffff
        assert pointer != 0, 'No hardware RX descriptor available'
        desc = (self.dma & 0xfff00000) | pointer
        fragments = []
        if fragmented:
            payload, frame = packet(3000, 1, meta=self.meta, trailer=self.trailer)
            fragments = [payload[:CAPACITY], payload[CAPACITY:]]
            self.expected.append(frame)
            count = 2
        for i in range(count):
            index = self.desc.index(desc)
            if fragmented:
                payload = fragments[i]
                control = self.control(len(payload), i == count - 1)
            else:
                # Received lengths of the board capture
                length = (BOARD_CONTROLS[i] >> 14) & 0x3fff
                control = self.control(length)
                payload, frame = packet(length - self.meta - self.trailer, i, padding,
                                        self.meta, self.trailer)
                payload = bytearray(payload)
                payload[self.meta + self.state_byte] = state
                if state == 0:
                    self.expected.append(frame)
                assert len(payload) == length
            self.cpu.mem_write(self.buffers[index], bytes(payload))
            self.put(desc, control)
            self.put(self.reg(0x08c), 0x01000000 | (desc & 0xfffff))
            desc = self.word(desc + 8)
        self.put(self.reg(0x088), desc & 0xfffff)
        if desc == 0:
            self.needs_idle = True
            self.block_busy = self.busy_bit
            self.busy_reads = 0
        self.raw |= self.rx_event

    def interrupt(self):
        # TX completes in the interrupt. RX waits for the foreground with
        # only its source masked; the TX sources stay enabled.
        assert self.raw & self.enabled
        enabled = self.enabled
        rx = self.raw & self.enabled & self.rx
        self.call('MacInterrupt')
        assert self.enabled == (self.tx_events if rx else enabled), (hex(self.enabled), hex(enabled))
        assert not self.raw & self.enabled & ~self.rx, 'TX event left in the interrupt'

    def dispatch(self):
        assert len(self.queued) == 1
        handler, event, context = self.queued.pop(0)
        self.call(handler, event, context)

    def verify(self, frames, recycled):
        assert self.stats(2) == frames, ('RX frames', self.stats(2), frames)
        assert self.stats(6) == recycled, ('recycled', self.stats(6), recycled)
        assert self.received == self.expected
        assert not self.raw & self.rx, ('uncleared RX', hex(self.raw))
        assert self.enabled == self.tx_events
        self.call('WifiMacPacketCheckStatus')
        assert self.enabled == self.events
        assert self.word(self.reg(0x088)) & 0xfffff, 'RX list not attached'
        assert self.word(self.reg(0x080)) == self.rx_on
        assert self.word(self.reg(0xca8)) & 0x00ff1000 == 0
        head = self.word(self.address('s_pRxHead'))
        seen = []
        while head:
            assert head not in seen
            seen.append(head)
            index = self.desc.index(head)
            assert self.word(head) == self.recycled
            assert self.word(head + 4) == self.buffers[index]
            assert self.word(self.buffers[index] + CAPACITY) == GUARD
            head = self.word(head + 8)
        assert len(seen) == COUNT
        assert seen[-1] == self.word(self.address('s_pRxTail'))


def check_power_tables(m):
    # hal_init_tb_power and hal_init_imrsp_power as the pinned vendor code
    # writes them: the C5 takes the third byte of the rate (hal_get_tx_pwr
    # with its second argument set) for the trigger based table and the HT
    # response rates, the C6 and C61 the first byte. The C6 fills 12 trigger
    # based entries, the C61 and C5 ten.
    he = 2 if m.power_bytes == 3 else 0
    power = lambda rate, byte: (rate + 1, 0x14, rate + 0x21)[byte] & 0x3f
    for i in range(10 if m.c61 else 12):
        got = (m.word(BASE + 0x430 + (i // 4) * 4) >> ((i & 3) * 8)) & 0x3f
        assert got == power(16 + i, he), ('TB power', i, got)
    for i, rate in enumerate((0, 0, 5, 11, 10, 9, 16, 17, 18, 18)):
        word = m.word(BASE + 0x408 + i * 4)
        assert (word >> 8) & 0x3f == power(rate, he if i >= 6 else 0), ('response power', i, hex(word))
        assert (word >> 16) & 0xff == (1 if i == 1 else rate) | (0x80 if i >= 6 else 0), ('response rate', i)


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
    if m.c3:
        # A received frame raised in bit 24 only
        m.rx_event = 1 << 24
        m.receive(8)
        m.interrupt()
        m.dispatch()
        m.verify(8, 8)
        cases += 1
        m = Machine(path)
    for batch in range(16):
        m.receive(8)
        m.interrupt()
        m.dispatch()
        m.verify((batch + 1) * 8, (batch + 1) * 8)
    assert m.stats(0) == 16 and m.stats(7) == 16
    assert m.stats(13) == 16 and m.rebinds == 16 and m.resets == 0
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
    assert not m.queued and m.stats(6) == 0 and m.raw & RX and m.enabled == m.tx_events
    m.call('WifiMacPacketHoldRx', 0)
    m.call('WifiMacPacketCheckStatus')
    m.dispatch()
    m.verify(8, 8)
    cases += 1
    for simultaneous in (False, True):
        m = Machine(path)
        m.receive(1)
        m.cpu.mem_write(m.address('s_bTx'), b'\x01')
        m.cpu.mem_write(m.address('s_bAck'), b'\x01')
        m.put(m.reg(0xcb8), 1)
        if simultaneous:
            m.raw |= TX
        m.interrupt()
        if not simultaneous:
            # TX completes while RX waits for the foreground: its source is
            # still enabled and the interrupt completes it
            assert not m.transmitted
            m.raw |= TX
            m.interrupt()
        # Completed in the interrupt, before the RX dispatch
        assert m.stats(10) == 1 and m.transmitted == [(0, 1)] and len(m.queued) == 1
        m.dispatch()
        m.verify(1, 1)
        assert m.raw == 0 and m.stats(1) == 1
        assert m.stats(10) == 1 and m.transmitted == [(0, 1)]
        cases += 1
    for padding in (1, 2, 3):
        m = Machine(path)
        m.receive(1, padding=padding)
        m.interrupt()
        m.dispatch()
        m.verify(1, 1)
        cases += 1
    m = Machine(path)
    m.receive(1, state=245)
    m.interrupt()
    m.dispatch()
    m.verify(1, 1)
    assert m.stats(4) == 1 and not m.received
    cases += 1
    for old_list in (False, True):
        m = Machine(path)
        m.channel_setup = True
        m.cpu.mem_write(m.address('s_bClocks'), b'\x01')
        m.cpu.mem_write(m.address('s_bPhy'), b'\x01')
        m.cpu.mem_write(m.address('s_bBuffers'), bytes((old_list,)))
        for channel in (1, 2, 11):
            # CSI capture enable, set as if by its reset value: the C61
            # parser counts no channel estimate, so the C61 clears it; the
            # C6 leaves it
            m.csi_at_reset = True
            m.put(m.reg(0x098), 0x00800000)
            m.call('WifiMacPacketChannel', channel)
            assert m.cpu.reg_read(UC_RISCV_REG_A0) == 1
            assert bool(m.word(m.reg(0x098)) & 0x00800000) != m.csi_cleared
            if m.power_bytes:
                check_power_tables(m)
            assert m.enabled == m.events and not m.block_stopped
            assert m.word(m.reg(0x088)) == m.desc[0] & 0xfffff
            assert m.word(m.desc[0]) == m.recycled
        assert m.setup_binds == 3
        cases += 1
    m = Machine(path)
    m.channel_setup = m.keep_busy = True
    m.cpu.mem_write(m.address('s_bClocks'), b'\x01')
    m.cpu.mem_write(m.address('s_bPhy'), b'\x01')
    try:
        m.call('WifiMacPacketChannel', 11)
    except AssertionError as error:
        assert str(error) == 'MAC fault: MAC blocks did not become idle before RX setup', error
    else:
        raise AssertionError('Busy MAC did not fail with a deadline')
    assert m.setup_binds == 0 and m.enabled == 0
    cases += 1
    for failure, message in (
            ('busy', 'MAC idle timeout during exhausted RX restart'),
            ('bind', 'RX list not accepted after exhausted RX restart')):
        m = Machine(path)
        m.keep_busy = failure == 'busy'
        m.reject_bind = failure == 'bind'
        m.receive(COUNT)
        m.interrupt()
        try:
            m.dispatch()
        except AssertionError as error:
            assert str(error) == 'MAC fault: ' + message, error
        else:
            raise AssertionError('RX restart did not fail with a deadline')
        # MacFail is hooked before its body: RX is still masked from the interrupt
        assert m.stats(13) == 0 and m.enabled == m.tx_events and m.rebinds == 0
        cases += 1
    m = Machine(path)
    m.fill_on_restart = True
    m.receive(COUNT)
    m.interrupt()
    m.dispatch()
    assert m.stats(2) == 8 and m.stats(13) == 1
    assert m.received == m.expected[:8]
    assert m.word(m.reg(0x088)) == 0 and m.word(m.desc[-1]) & (1 << 30)
    # Hardware refilled all eight before the acceptance check. New tail EOF
    # is progress even though NEXT is zero again; process the new event once.
    m.call('WifiMacPacketCheckStatus')
    m.interrupt()
    m.dispatch()
    m.verify(16, 16)
    assert m.stats(13) == 2 and m.resets == 0
    cases += 1
    m = Machine(path)
    m.tx_during_stop = True
    m.cpu.mem_write(m.address('s_bTx'), b'\x01')
    m.cpu.mem_write(m.address('s_bAck'), b'\x01')
    m.put(m.reg(0xd6c), 0xc1215704)
    m.put(m.reg(0xd68), 0x12007064)
    m.receive(COUNT)
    m.interrupt()
    m.dispatch()
    m.verify(8, 8)
    assert m.word(m.reg(0xd6c)) == 0xc1215704
    assert m.word(m.reg(0xd68)) == 0x12007064
    assert m.stats(13) == 1 and m.resets == 0 and m.raw & TX
    # The TX completion of the stop: in the interrupt, no foreground pass
    m.interrupt()
    assert not m.queued and m.enabled == m.events
    assert m.transmitted == [(0, 1)] and m.stats(10) == 1 and m.raw == 0
    cases += 1
    return cases


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('elf', type=Path, nargs='+')
    args = parser.parse_args()
    for path in args.elf:
        cases = check(path)
        print(f'{path.parent.name}: {cases} MAC event/DMA/start cases PASS; RF NOT MODELED')


if __name__ == '__main__':
    main()
