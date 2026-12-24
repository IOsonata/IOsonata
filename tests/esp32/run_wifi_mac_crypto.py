#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 I-SYST inc.
"""Exercise C6 and C61 MAC key ownership and CCMP DMA in real managed station ELFs.

Expected key-table words and TX slot selection come from pinned C6 reference
functions documented in WifiMacPacketTest/register-notes.md. The pinned C61
hal_crypto_set_key_entry and key table are the same; the C61 TX slot and
receive metadata are those of the C61 map in run_wifi_mac_packet. This
models only register storage, DMA and busy/idle transitions. Actual AES/MIC processing,
radio ACKs, AP interoperability and elapsed hardware timing are NOT modeled.
"""
import argparse
from pathlib import Path
import struct

from unicorn.riscv_const import UC_RISCV_REG_A0
from run_wifi_mac_packet import Machine, BASE, RX, TX, RX_CB, COUNT, CAPACITY, EVENTS
from run_wifi_mac_tx import frame, INPUT, AP, STA, KEY

KEY_INPUT = INPUT + 0x1000
AP_INPUT = KEY_INPUT + 32
# Upper half of each entry's second word, as written by the pinned C6
# hal_crypto_set_key_entry for CCMP on interface 0: type 6 (group) in slots
# 0..3, type 3 (pairwise) in slot 4. It writes type 7 only for WEP keys.
META = (0x08cc, 0x48cc, 0x88cc, 0xc0cc, 0x086c)


class CryptoMachine(Machine):
    def __init__(self, path):
        self.rx_flags = []
        self.key_writes = []
        self.fail_readback = False
        super().__init__(path)
        self.cpu.mem_write(self.address('s_bClocks'), b'\x01')
        self.cpu.mem_write(AP_INPUT, AP)
        self.cpu.mem_write(KEY_INPUT, KEY)
        self.call('WifiMacPacketStation', AP_INPUT)
        assert self.result() == 1

    def result(self):
        return self.cpu.reg_read(UC_RISCV_REG_A0)

    def write_mmio(self, cpu, access, address, size, value, data):
        if BASE + 0x1800 <= address < BASE + 0x1800 + 200:
            # Reset restores RX_ENABLE=1 but leaves DMA unbound. Both the
            # live idle transaction and post-reset zeroization are valid.
            assert self.resets or self.word(BASE + 0x080) & 0x80000000 == 0
            assert self.block_stopped or self.resets
            slot = (address - BASE - 0x1800) // 40
            assert self.word(BASE + 0x814) & (1 << slot) == 0
            self.key_writes.append(address)
        super().write_mmio(cpu, access, address, size, value, data)

    def read_mmio(self, cpu, access, address, size, value, data):
        super().read_mmio(cpu, access, address, size, value, data)
        if self.fail_readback and address == BASE + 0x18a8:
            self.put(address, 0)

    def code(self, cpu, address, size, data):
        if address == RX_CB:
            view = cpu.reg_read(UC_RISCV_REG_A0)
            self.rx_flags.append(bytes(cpu.mem_read(view + 10, 3)))
        super().code(cpu, address, size, data)

    def stage(self, slot, key=KEY):
        self.cpu.mem_write(KEY_INPUT, key)
        self.call('WifiMacPacketKey', int(slot == 4), 0 if slot == 4 else slot,
                  KEY_INPUT, AP_INPUT)
        assert self.result() == 1

    def ready(self):
        self.call('WifiMacPacketKeysReady')
        return self.result()

    def apply(self):
        self.call('WifiMacPacketProcess')
        self.call('WifiMacPacketCheckStatus')

    def check_key(self, slot, key=KEY):
        offset = BASE + 0x1800 + slot * 40
        expected = AP[:4] + struct.pack('<I', (META[slot] << 16) | int.from_bytes(AP[4:], 'little'))
        expected += key + bytes(16)
        assert bytes(self.cpu.mem_read(offset, 40)) == expected
        assert self.word(BASE + 0x814) & (1 << slot)

    def inject(self, frame, match=1, state=0, end=0):
        metadata = bytearray(self.meta + 8)
        metadata[0], metadata[3], metadata[8], metadata[self.meta + 4] = 201, match << 4, end, state
        struct.pack_into('<HH', metadata, self.meta, len(frame) + 4, len(frame))
        # C6 captures retain on-air sig/dump lengths, but a matched CCMP
        # frame reaches DMA without its eight-byte MIC, then word padding.
        plain = frame[:-8] if frame[1] & 0x40 and match & 1 else frame
        payload = metadata + plain
        payload += bytes((-len(payload)) & 3)
        self.last_dma_bytes = len(payload)
        pointer = self.word(BASE + 0x088) & 0xfffff
        assert pointer
        desc = (self.dma & 0xfff00000) | pointer
        self.cpu.mem_write(self.word(desc + 4), bytes(payload))
        self.put(desc, 0xc0000000 | (len(payload) << 14) | CAPACITY)
        self.put(BASE + 0x08c, 0x01000000 | pointer)
        self.put(BASE + 0x088, self.word(desc + 8) & 0xfffff)
        self.raw |= RX
        self.interrupt()
        self.dispatch()
        self.call('WifiMacPacketCheckStatus')
        return plain


def check(path):
    m = CryptoMachine(path)
    data, body = frame(True, False, 100)
    m.cpu.mem_write(INPUT, data[:-8])
    m.call('WifiMacPacketTx', INPUT, len(data) - 8, 1, 1, 0, 7, 2)
    assert not m.result() and not m.ready()
    for slot in range(5):
        m.stage(slot)
    assert not m.key_writes and not m.ready()  # Staging is not installation.
    m.apply()
    assert m.ready() and m.word(BASE + 0x814) == 31
    assert m.word(BASE + 0x800) == 0x30103
    for slot in range(5):
        m.check_key(slot)
    assert bytes(m.cpu.mem_read(m.address('s_KeyChange'), 5 * 23)) == bytes(5 * 23)
    assert m.enabled == EVENTS and m.word(BASE + 0x080) == 0x88000000
    assert m.resets == 0

    # The plaintext and IV reach DMA unchanged; the MAC supplies MIC and FCS.
    for management in (False, True):
        for length in (1, 23, 344, 1508):
            encrypted, body = frame(True, management, length)
            plain = encrypted[:32] + body
            m.cpu.mem_write(INPUT, plain)
            m.call('WifiMacPacketTx', INPUT, len(plain), 1, 1, 0, 7, 2)
            assert m.result()
            txdesc = m.txdesc
            txbuf = m.txbuf
            assert m.word(BASE + m.off(0x1488)) == (4 << 17) | (len(plain) + 12)
            assert m.word(txdesc) == 0xc0000000 | ((len(plain) + 20) << 14) | CAPACITY
            assert bytes(m.cpu.mem_read(txbuf + 8, len(plain) + 12)) == plain + bytes(12)
            assert bytes(m.cpu.mem_read(INPUT, len(plain))) == plain
            # A GTK update while TX owns DMA must wait until completion.
            m.stage(2, bytes(range(16, 32)))
            before = len(m.key_writes)
            m.apply()
            assert len(m.key_writes) == before and not m.ready()
            m.put(BASE + 0xcb8, 1)
            m.put(BASE + m.off(0x14e8), 0)
            m.raw |= TX
            # Completed in the interrupt; the key goes in at the next
            # foreground pass, with TX idle
            m.interrupt()
            assert not m.queued and not m.ready()
            m.apply()
            m.check_key(2, bytes(range(16, 32)))
            assert m.ready()

    # QoS data: the CCMP header follows the QoS control field. A frame with
    # the CCMP header at the place of a 24-byte header is refused.
    for length in (1, 344, 1500):
        header = struct.pack('<HH', 0x4188, 0) + AP + STA + AP + b'\0\0' + b'\0\0'
        plain = header + b'\x01\0\0\x20' + bytes(4) + bytes(range(256)) * (length // 256) + bytes(length % 256)
        m.cpu.mem_write(INPUT, plain)
        m.call('WifiMacPacketTx', INPUT, len(plain), 1, 1, 0, 7, 2)
        assert m.result()
        txdesc = m.txdesc
        txbuf = m.txbuf
        assert m.word(BASE + m.off(0x1488)) == (4 << 17) | (len(plain) + 12)
        assert bytes(m.cpu.mem_read(txbuf + 8, len(plain) + 12)) == plain + bytes(12)
        m.put(BASE + 0xcb8, 1)
        m.put(BASE + m.off(0x14e8), 0)
        m.raw |= TX
        m.interrupt()
        assert not m.queued
        m.call('WifiMacPacketCheckStatus')
        shifted = header[:24] + b'\x01\0\0\x20' + bytes(4) + bytes(length)
        shifted = struct.pack('<H', 0x4188) + shifted[2:]
        m.cpu.mem_write(INPUT, shifted)
        m.call('WifiMacPacketTx', INPUT, len(shifted), 1, 1, 0, 7, 2)
        assert not m.result()

    # A-MPDU of QoS data with CCMP by the MAC: pairwise key selector in the
    # PLCP word, the MIC and FCS reserved after each MPDU. One without the
    # CCMP header in place is refused.
    if any(name.startswith('_Z20WifiMacPacketTxAmpdu') for name in m.symbols):
        # In the transmit memory, each with its DMA header before it and the
        # MIC and FCS room after it
        frames, table, offset, addresses = [], b'', 8, []
        for n, length in enumerate((40, 1000, 7)):
            header = struct.pack('<HH', 0x4188, 48) + AP + STA + AP + struct.pack('<H', (20 + n) << 4) + b'\0\0'
            frames.append(header + bytes((1 + n, 0, 0, 0x20)) + bytes(4) + bytes((i * 7 + n) & 255 for i in range(length)))
        for f in frames:
            m.cpu.mem_write(m.txqueue + offset, f)
            addresses.append(m.txqueue + offset)
            table += struct.pack('<II', m.txqueue + offset, len(f))
            offset += ((len(f) + 3) & ~3) + 16 + 8
        m.cpu.mem_write(INPUT, table)
        m.call('WifiMacPacketTxAmpdu', INPUT, 3, 1, 0x17, 7, 2, 0)
        assert m.result()
        assert m.word(BASE + m.off(0x1488)) == (1 << 25) | (0x17 << 12) | (4 << 17)
        for i, (f, address) in enumerate(zip(frames, addresses)):
            wire = len(f) + 12
            size = (wire + 8 + 3) & ~3
            assert m.word(m.txdesc + 12 * i) == 0x80000000 | ((i == 2) << 30) | ((wire + 8) << 14) | size
            assert m.word(m.txdesc + 12 * i + 4) == address - 8
            dma = bytes(m.cpu.mem_read(address - 8, size))
            assert dma[:8] == struct.pack('<II', wire | (20 + i) << 16, 0) and dma[8:8 + len(f)] == f
            assert dma[8 + len(f):] == bytes(size - 8 - len(f))
        m.put(BASE + 0xcb8, 1)
        m.put(BASE + m.off(0x14e8), 0)
        m.raw |= TX
        m.interrupt()
        assert not m.queued
        m.call('WifiMacPacketCheckStatus')
        shifted = frames[1][:26] + bytes(4) + frames[1][30:]
        m.cpu.mem_write(addresses[1], shifted)
        m.call('WifiMacPacketTxAmpdu', INPUT, 3, 1, 0x17, 7, 2, 0)
        assert not m.result()

    # The C6 board delivered sig_len=98/282 as DMA lengths 180/364. Keep the
    # full plaintext, omit the hardware-consumed MIC, exclude word padding.
    # The C61 metadata is 28 bytes shorter.
    for body_len, dma_len in ((54, 180), (238, 364)):
        header = struct.pack('<HH', 0x4208, 0) + STA + AP + AP + b'\0\0'
        iv = b'\x01\0\0\x20' + bytes(4)
        data = header + iv + bytes(range(body_len)) + bytes(8)
        plain = m.inject(data)
        assert m.last_dma_bytes == dma_len - (84 - m.meta)
        assert m.rx_flags[-1] == b'\x01\0\x01'
        assert m.received[-1] == plain and len(plain) == body_len + 32

    # Metadata/status trust, before software replay processing. Payload below
    # represents hardware output, not an assertion that AES was performed.
    for slot in (4, 0, 1, 2, 3):
        group = slot != 4
        header = struct.pack('<HH', 0x4208, 0) + (b'\xff' * 6 if group else STA) + AP + AP + b'\0\0'
        iv = b'\x01\0\0' + bytes((0x20 | (slot << 6 if group else 0),)) + bytes(4)
        data = header + iv + b'\xaa\xaa\x03\0\0\0\x08\0data' + bytes(8)
        plain = m.inject(data)
        assert m.rx_flags[-1] == b'\x01\0\x01'
        assert m.received[-1] == plain
        m.inject(data, match=8)
        assert m.rx_flags[-1] == b'\x08\0\0'
        before = len(m.received)
        m.inject(data, state=0xf4)
        m.inject(data, end=1)
        assert len(m.received) == before

    # Installing a new key discards the entire completed old-key DMA batch.
    before = len(m.received)
    m.receive(1)
    m.stage(4, bytes(range(32, 48)))
    m.interrupt()
    m.dispatch()
    m.call('WifiMacPacketCheckStatus')
    assert len(m.received) == before
    assert m.word(BASE + 0x088) == m.desc[0] & 0xfffff
    assert all(m.word(d) == 0x82000800 for d in m.desc)
    m.check_key(4, bytes(range(32, 48)))
    m.call('WifiMacPacketKeysClear')
    assert m.word(BASE + 0x814) == 0 and m.word(BASE + 0x800) == 0x30000
    assert bytes(m.cpu.mem_read(BASE + 0x1800, 200)) == bytes(200)
    assert not m.ready()

    # Real failure cleanup runs, including reset and key zeroization.
    for failure in ('readback', 'idle'):
        m = CryptoMachine(path)
        del m.hooks[m.address('MacFail')]
        m.fail_readback = failure == 'readback'
        m.keep_busy = failure == 'idle'
        m.block_busy = 0x4000 if m.keep_busy else 0
        m.stage(4)
        m.apply()
        assert not m.ready() and m.resets == 1
        assert m.word(BASE + 0x814) == 0
        assert bytes(m.cpu.mem_read(BASE + 0x1800, 200)) == bytes(200)
        assert bytes(m.cpu.mem_read(m.address('s_KeyChange'), 115)) == bytes(115)
    print(f'{path.parent.name}: CCMP slots/TX/RX metadata/rekey/DMA discard/failure cleanup PASS; RF/AES hardware NOT MODELED')


def check_rx_trace(path):
    m = CryptoMachine(path)
    m.stage(4)
    m.stage(1)
    m.apply()
    # Use the MAC returned by the existing PHY fixture, not the independent
    # software peer's STA address. Neither address changes production code.
    station = bytes.fromhex('021020304050')

    def packet(receiver=station, sender=AP, group=False):
        header = struct.pack('<HH', 0x4208, 0) + receiver + sender + AP + bytes(2)
        iv = b'\x01\0\0' + bytes((0x60 if group else 0x20,)) + bytes(4)
        return header + iv + b'\xaa\xaa\x03\0\0\0\x08\0data' + bytes(8)

    m.inject(packet())
    m.inject(packet(b'\xff' * 6, group=True))
    m.inject(packet(receiver=bytes.fromhex('020000000099')))
    m.inject(packet(sender=bytes.fromhex('020000000098')))
    delivered = len(m.received)
    m.inject(packet(), state=0xf4)
    assert len(m.received) == delivered
    m.inject(packet(), match=8)
    assert m.rx_flags[-1] == b'\x08\0\0'
    print(f'{path.parent.name}: selected-AP unicast, group and discard handling PASS')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('elf', type=Path, nargs='+')
    for path in parser.parse_args().elf:
        check(path)
        check_rx_trace(path)
