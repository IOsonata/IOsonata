#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 I-SYST inc.
"""Replay C6 and C61 queue lifetime/collision handling in actual managed images.

The maintainer captured +CB0=0x10000, +CB8=0, queue0=0xc1256204 and
PLCP length=34 during reconnect authentication. Pinned C6 hal/lmac functions
identify the upper status bitmap as lifetime expiry, the lower as collision.
The C61 status registers keep their C6 offsets; its TX slot is that of the
C61 map in run_wifi_mac_packet.
This is a register/event/DMA ownership model, not an RF/timing result.
"""
import argparse
from pathlib import Path
import struct

from unicorn.riscv_const import UC_RISCV_REG_A0
from run_wifi_mac_crypto import CryptoMachine
from run_wifi_mac_packet import BASE, TX, RX, COLLISION, LIFETIME, EVENTS, TX_CB
from run_wifi_mac_tx import AP, STA, INPUT

EXPIRED, COLLIDED = 0x8000f001, 0x8000f002
SUCCESS = 0x00bf0000
AUTH = struct.pack('<HH', 0x00b0, 314) + AP + STA + AP + b'\0\0' + b'\0\0\x01\0\0\0'


class StatusMachine(CryptoMachine):
    def __init__(self, path):
        self.tx_writes = []
        self.grant_during_cca = False
        self.start_after_clock = False
        self.callbacks = []
        super().__init__(path)
        self.put(BASE + 0xc5c, 0x00123456)

    def write_mmio(self, cpu, access, address, size, value, data):
        if address in (BASE + 0xc5c, BASE + 0xd6c, BASE + 0xcac):
            self.tx_writes.append((address - BASE, value))
        if address == BASE + 0xc5c and value >> 30 == 3 and self.grant_during_cca:
            # The packet has already won access when the lifetime event is
            # processed. Hardware owns DMA until its later TX completion.
            self.grant_during_cca = False
            self.put(BASE + 0xd6c, self.word(BASE + 0xd6c) & ~0x40000000)
        super().write_mmio(cpu, access, address, size, value, data)

    def code(self, cpu, address, size, data):
        if self.start_after_clock and self.hooks.get(address) == 'cycles':
            # The MAC interrupt comes just after the clock is read: it
            # completes the frame and starts the next one
            self.start_after_clock = False
            self.cpu.mem_write(self.address('s_TxStart'), struct.pack('<I', self.cycles + 160))
        if address == TX_CB:
            assert self.word(BASE + 0xd6c) & 0xc0000000 == 0
            assert self.word(BASE + 0xcb0) & 0x10001 == 0
            assert self.word(BASE + 0xcb8) & 1 == 0
            assert self.word(BASE + 0xc5c) == 0x00123456
            self.callbacks.append(cpu.reg_read(UC_RISCV_REG_A0))
        super().code(cpu, address, size, data)

    def submit(self):
        self.cpu.mem_write(INPUT, AUTH)
        self.call('WifiMacPacketTx', INPUT, len(AUTH), 1, 0, 0, 7, 2)
        assert self.result() == 1
        assert self.word(BASE + self.off(0x1488)) == 34
        self.tx_writes.clear()

    def event(self, error, event, receive=False):
        self.put(BASE + 0xcb0, error)
        self.raw |= event
        if receive:
            self.receive(1)
        # TX completes in the interrupt; only RX goes to the foreground
        self.interrupt()
        if receive:
            self.dispatch()
        assert not self.queued
        self.call('WifiMacPacketCheckStatus')

    def complete(self, result=SUCCESS):
        self.put(BASE + 0xd6c, self.word(BASE + 0xd6c) & ~0x40000000)
        self.put(BASE + 0xcb8, 1)
        self.put(BASE + self.off(0x14e8), result)
        self.event(0, TX)

    def active(self):
        assert self.enabled == EVENTS and not self.resets
        assert self.word(BASE + 0x080) == 0x88000000
        assert self.word(BASE + 0x088)
        assert self.word(BASE + 0xc5c) == 0x00123456
        assert self.received == self.expected


def reproduce(path):
    m = StatusMachine(path)
    m.submit()
    try:
        # Old firmware discovers the lifetime status during an RX event;
        # it did not enable the dedicated lifetime interrupt.
        m.event(0x10000, RX, receive=True)
    except AssertionError as error:
        assert str(error) == 'MAC fault: TX queue hardware error', error
        print('Old image reproduces the captured fatal authentication timeout')
    else:
        raise AssertionError('Expected old fatal outcome was not reproduced')


def check(path):
    cases = 0
    for status, event, expected in ((0x10000, LIFETIME, EXPIRED),
                                    (1, COLLISION, COLLIDED),
                                    (0x10001, LIFETIME | COLLISION, COLLIDED)):
        for receive in (False, True):
            m = StatusMachine(path)
            m.stage(4)
            m.stage(2)
            m.apply()
            m.submit()
            m.event(status, event, receive)
            m.active()
            assert m.callbacks == [expected] and m.stats(10) == m.stats(11) == 1
            assert m.ready() and m.word(BASE + 0x814) == 0x14
            assert not m.raw & EVENTS
            if expected == EXPIRED:
                writes = m.tx_writes
                assert writes[0] == (0xc5c, 0xc0123456)
                assert writes[1][0] == 0xd6c and writes[1][1] & 0xc0000000 == 0x80000000
                assert writes[2] == (0xc5c, 0x00123456)
                assert writes[3][0] == 0xd6c and writes[3][1] & 0xc0000000 == 0
                assert writes[4] == (0xcac, status)
            else:
                assert m.tx_writes[0][0] == 0xd6c
                assert m.tx_writes[0][1] & 0xc0000000 == 0
                assert m.tx_writes[1] == (0xcac, status)
            # Normal subsequent TX and RX remain usable without reset.
            m.submit()
            m.complete()
            m.active()
            assert m.callbacks == [expected, SUCCESS]
            assert m.stats(10) == 2 and m.stats(11) == 1
            cases += 1
    for grant_during_cca in (False, True):
        m = StatusMachine(path)
        m.submit()
        if grant_during_cca:
            m.grant_during_cca = True
        else:
            m.put(BASE + 0xd6c, m.word(BASE + 0xd6c) & ~0x40000000)
        before = bytes(m.cpu.mem_read(m.dma, 18576))
        m.event(0x10000, LIFETIME)
        m.active()
        assert not m.callbacks
        m.call('WifiMacPacketBusy')
        assert m.result() == 1
        assert m.word(BASE + 0xd6c) & 0xc0000000 == 0x80000000
        assert bytes(m.cpu.mem_read(m.dma, 18576)) == before
        m.complete()
        assert m.callbacks == [SUCCESS] and m.stats(11) == 0
        cases += 1
    for owned in (False, True):
        m = StatusMachine(path)
        if owned:
            m.submit()
            m.put(BASE + 0xd6c, m.word(BASE + 0xd6c) & ~0x40000000)
            m.put(BASE + 0xcb8, 1)
            m.put(BASE + m.off(0x14e8), SUCCESS)
        m.event(0x10001, LIFETIME | COLLISION | TX)
        m.active()
        assert m.callbacks == ([SUCCESS] if owned else [])
        assert m.stats(11) == 0
        cases += 1
    m = StatusMachine(path)
    m.stage(4)
    m.apply()
    m.submit()
    m.stage(4, bytes(range(32, 48)))
    m.event(0x10000, LIFETIME)
    m.active()
    # The completion was in the interrupt: the key goes in at the next
    # foreground pass, with TX idle
    m.apply()
    m.check_key(4, bytes(range(32, 48)))
    assert m.ready() and m.callbacks == [EXPIRED]
    cases += 1
    m = StatusMachine(path)
    m.submit()
    m.cycles = 80000000
    try:
        m.call('WifiMacPacketCheckStatus')
    except AssertionError as error:
        assert str(error) == 'MAC fault: TX completion deadline expired', error
    else:
        raise AssertionError('Unresolved DMA ownership lost its finite deadline')
    cases += 1
    # A frame started from the MAC interrupt while the foreground checks the
    # deadline of the one before it: not a missed completion
    m = StatusMachine(path)
    m.submit()
    m.start_after_clock = True
    m.call('WifiMacPacketCheckStatus')
    assert not m.start_after_clock
    m.active()
    cases += 1
    print(f'{path.parent.name}: {cases} queue lifetime/collision/ownership cases PASS; hardware NOT RUN')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--reproduce', action='store_true')
    parser.add_argument('elf', type=Path, nargs='+')
    args = parser.parse_args()
    for path in args.elf:
        (reproduce if args.reproduce else check)(path)
