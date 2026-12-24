#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 I-SYST inc.
"""Check native C6 and C61 TX framing in managed station/packet-test images.

The pinned C6 ieee80211_ccmp_encrypt selects key byte 0xC0 after software
encryption. mac_tx_set_plcp1 places that byte in +1488[24:17]. The two upper
bits select interface 3, as decoded by dbg_read_key_entry. Check that complete
software-protected frames use that selector without altering their bytes.
For every legacy rate code, check the rate field +1488[16:12], the response
rate in +14BC[13:6] and the power word +14AC, as written by the pinned C6
mac_tx_set_plcp1, mac_tx_set_len, mac_tx_get_rts_rate and hal_mac_tx_set_ppdu,
and that other codes are refused before any register is written. For HT MCS 0
to 7, either guard interval, also check HT-SIG in +1494, +14B0, +14B8, +D60
and +D6C. The expected words are those the pinned C6 hal_mac_tx_set_ppdu
wrote when run under emulation for one 20 MHz frame on a queue that has set
up an A-MPDU before: the short guard interval codes 0x1A to 0x21 set HT-SIG
bit 31, their rate field holds the code AND 31, and their power is that of
the long guard interval code.
In images with the station, also check the writes of the block ack
agreements for received frames against the pinned C6 hal_agreement_add_rx_ba
and hal_agreement_del_rx_ba, and A-MPDU transmission and block ack requests:
one DMA list of the MPDUs, each with its DMA header (length, low byte of the
sequence number, empty delimiters as C6 ppProcTxSecFrame), EOF on the last
descriptor only, and the words that the pinned hal_mac_tx_set_ppdu wrote under
emulation with the A-MPDU state of ppCalTxAMPDULength and ppAssembleAMPDU:
block ack response in +D6C bits 26:24, aggregation bit 27 and the A-MPDU
length in HT-SIG and +14B8, the MPDU count in +14B0, the smallest subframe in
+D60; then the block ack read back from +14DC, +14D8 and +14D4 as
hal_mac_tx_get_blockack does.
On the C61 and C5 (Wi-Fi MAC version 3) the registers are those of the C61
map in run_wifi_mac_packet. The pinned C61 and C5 hal_mac_tx_set_ppdu write
the same words as the C6 for legacy and HT MCS 0 to 7 frames, and their block
ack agreement writes have the version 3 entry stride and enable value. Their
words for A-MPDU, block ack requests and protection were not traced: there
the C6 words are expected.
DMA/MMIO are observed, not a simulation of radio encryption or AP acceptance.
Requires the dependencies of run_wifi_mac_packet and Python cryptography.
"""
import argparse
from pathlib import Path
import struct

from cryptography.hazmat.primitives.ciphers.aead import AESCCM
from unicorn import UC_HOOK_MEM_WRITE
from unicorn.riscv_const import UC_RISCV_REG_A0
from run_wifi_mac_packet import Machine, BASE, GUARD, TX, TX_MEMORY, TX_QUEUE


KEY = bytes(range(16))
# Rate code -> response rate code, from C6 mac_tx_get_rts_rate
RESPONSE = {0: 0, 1: 1, 2: 1, 3: 1, 5: 5, 6: 5, 7: 5, 8: 9, 9: 9, 10: 10,
            11: 11, 12: 9, 13: 9, 14: 10, 15: 11,
            16: 11, 17: 10, 18: 10, 19: 9, 20: 9, 21: 9, 22: 9, 23: 9,
            26: 11, 27: 10, 28: 10, 29: 9, 30: 9, 31: 9, 32: 9, 33: 9}
STA = bytes.fromhex('020000000001')
AP = bytes.fromhex('020000000002')
INPUT = 0x4087c000


def frame(protected, management, length):
    fc = (0x00d0 if management else 0x0108) | (0x4000 if protected else 0)
    header = struct.pack('<HH', fc, 314) + AP + STA + AP + b'\x30\0'
    body = bytes((i * 17 + 3) & 255 for i in range(length))
    if not protected:
        return header + body, body
    aad = bytes((header[0] if management else header[0] & 0x8f,
                 (header[1] & 0xc7) | 0x40)) + header[4:22] + b'\0\0'
    nonce = bytes((0x10 if management else 0,)) + STA + bytes.fromhex('000000000001')
    ccmp = bytes.fromhex('0100002000000000')
    return header + ccmp + AESCCM(KEY, tag_length=8).encrypt(nonce, body, aad), body


def check(path):
    m = Machine(path)
    txdesc = m.txdesc
    txbuf = m.txbuf
    cases = 0
    # Alternate protected and cleartext traffic to detect a stale selector.
    for management in (False, True):
        for length in (1, 23, 344, 1508):
            for protected in (True, False):
                data, body = frame(protected, management, length)
                m.cpu.mem_write(INPUT, data)
                m.call('WifiMacPacketTx', INPUT, len(data), 1, 0, 0, 7, 2)
                assert m.cpu.reg_read(UC_RISCV_REG_A0) == 1
                plcp = m.word(BASE + m.off(0x1488))
                selector = (plcp >> 17) & 255
                expected = 0xc0 if protected else 0
                assert selector == expected, (
                    f'software-protected={protected}: TX selector {selector:#04x}, '
                    f'expected {expected:#04x} from pinned C6 software-CCMP path')
                assert plcp & 0xfff == len(data) + 4
                assert (plcp >> 12) & 31 == 0  # Existing 1 Mbps rate.
                assert m.word(txdesc) == (0xc0000000 | ((len(data) + 12) << 14) | 2048)
                assert m.word(txdesc + 4) == txbuf and m.word(txdesc + 8) == 0
                dma = bytes(m.cpu.mem_read(txbuf, len(data) + 12))
                assert dma[:8] == struct.pack('<II', len(data) + 4, 0)
                assert dma[8:-4] == data and dma[-4:] == bytes(4)
                assert bytes(m.cpu.mem_read(INPUT, len(data))) == data
                assert m.word(txbuf + TX_MEMORY) == GUARD
                assert m.word(BASE + 0xd6c) == ((txdesc & 0xfffff) | 0xc1200000)
                if protected:
                    header = dma[8:32]
                    aad = bytes((header[0] if management else header[0] & 0x8f,
                                 (header[1] & 0xc7) | 0x40)) + header[4:22] + b'\0\0'
                    nonce = bytes((0x10 if management else 0,)) + STA + bytes.fromhex('000000000001')
                    assert AESCCM(KEY, tag_length=8).decrypt(nonce, dma[40:-4], aad) == body
                m.put(BASE + 0xcb8, 1)
                m.put(BASE + m.off(0x14e8), 0)
                m.raw |= TX
                m.interrupt()
                assert not m.queued
                m.call('WifiMacPacketCheckStatus')
                assert len(m.transmitted) == cases + 1
                cases += 1
    cases += check_in_place(m, cases)
    rates = check_rates(m, txdesc, cases)
    backoffs = check_backoff(m, cases + rates)
    protections = check_protection(m)
    agreements = check_block_ack(m)
    ampdus = check_ampdu(m)
    print(f'{path.parent.name}: {cases} TX selector/DMA checks, {rates} rate checks, '
          f'{backoffs} backoff checks, {protections} protection checks, '
          f'{agreements} block ack agreement checks, '
          f'{ampdus} A-MPDU and block ack request checks PASS; RF NOT MODELED')


TABLE = 0x40874000
BLOCK_ACK = 0x40875000


def qos(seq, length, tid=0, ra=AP, fc=0x0188, policy=0, duration=48):
    header = struct.pack('<HH', fc, duration) + ra + STA + ra + struct.pack('<H', seq << 4)
    return header + bytes([tid | policy << 5, 0]) + bytes((i * 13 + seq) & 255 for i in range(length))


def place(m, frames, base=None):
    # Frames in the transmit memory, as a queue keeps them: each on a 4-byte
    # boundary with its 8-byte DMA header before it and 16 bytes after it
    base = m.txqueue if base is None else base
    offset = 8
    addresses = []
    for f in frames:
        m.cpu.mem_write(base + offset, f)
        addresses.append(base + offset)
        offset += ((len(f) + 3) & ~3) + 16 + 8
    return addresses


def submit(m, frames, rate, spacing, ccmp=0, base=None):
    table = b''
    for address, f in zip(place(m, frames, base), frames):
        table += struct.pack('<II', address, len(f))
    m.cpu.mem_write(TABLE, table)
    m.call('WifiMacPacketTxAmpdu', TABLE, len(frames), ccmp, rate, 9, 3, spacing)
    return m.cpu.reg_read(UC_RISCV_REG_A0)


def complete(m, result, ssn=0, low=0, high=0):
    m.put(BASE + m.off(0x14dc), 0xabc00000 | ssn << 4 | 0x5)
    m.put(BASE + m.off(0x14d8), low)
    m.put(BASE + m.off(0x14d4), high)
    m.put(BASE + 0xcb8, 1)
    m.put(BASE + m.off(0x14e8), result)
    m.raw |= TX
    m.interrupt()
    assert not m.queued
    m.call('WifiMacPacketCheckStatus')


def block_ack(m):
    m.call('WifiMacPacketBlockAck', BLOCK_ACK, BLOCK_ACK + 8)
    if not m.cpu.reg_read(UC_RISCV_REG_A0):
        return None
    return (struct.unpack('<H', bytes(m.cpu.mem_read(BLOCK_ACK, 2)))[0],
            struct.unpack('<Q', bytes(m.cpu.mem_read(BLOCK_ACK + 8, 8)))[0])


def check_ampdu(m):
    if not any(name.startswith('_Z20WifiMacPacketTxAmpdu') for name in m.symbols):
        return 0
    cases = 0
    sent = len(m.transmitted)
    # Six MPDUs of 1500 bytes at MCS 3: 9214 bytes, above the 8000 the engine
    # took before and within the 12800 of the vendor at that rate
    for lengths, rate, spacing in (((60, 1400, 33), 0x17, 20), ((1, 2, 3, 4, 5, 6, 7, 8), 0x21, 148),
                                   ((1500,) * 6, 0x13, 0), ((100, 200), 0x1a, 16)):
        frames = [qos(100 + i, n) for i, n in enumerate(lengths)]
        frames[1] = frames[1][:22] + struct.pack('<H', (4095 << 4) | 0) + frames[1][24:]  # Wraps
        m.put(BASE + m.off(0x14b0), 0xffffffff)
        m.put(BASE + 0xd60, 0xffffffff)
        assert submit(m, frames, rate, spacing) == 1, (lengths, hex(rate))
        # Vendor arithmetic: subframe = delimiter, MPDU padded to four bytes,
        # empty delimiters up to the spacing; the last one has neither.
        wires = [len(f) + 4 for f in frames]
        empties = [max(0, (spacing - (4 + ((w + 3) & ~3)) + 3) // 4) for w in wires]
        total = sum(4 + ((w + 3) & ~3) + 4 * e for w, e in zip(wires, empties))
        total -= 4 * empties[-1] + ((wires[-1] + 3) & ~3) - wires[-1]
        count = len(frames)
        sgi = rate >= 0x1a
        mcs = rate - (0x1a if sgi else 0x10)
        assert m.word(BASE + m.off(0x1488)) == (1 << 25) | ((rate & 31) << 12)
        assert m.word(BASE + m.off(0x1494)) == mcs | (total << 8) | 0x0f000000 | (sgi << 31), hex(m.word(BASE + m.off(0x1494)))
        assert m.word(BASE + m.off(0x14b0)) == 0xffe00000 | count | count << 7 | count << 14
        assert m.word(BASE + m.off(0x14b8)) == (mcs << 28) | 0x00400000 | total
        assert m.word(BASE + 0xd60) == 0x40000000 | spacing | spacing << 10 | spacing << 20
        assert m.word(BASE + 0xd68) == 0x13009064
        assert m.word(BASE + m.off(0x14c0)) == 48 | 48 << 16
        assert m.word(BASE + 0xd6c) == (m.txdesc & 0xfffff) | 0xc2600000, hex(m.word(BASE + 0xd6c))
        # Each MPDU is read in place: its descriptor points at its DMA header
        # in the transmit memory, nothing is copied
        for i, (f, w, address) in enumerate(zip(frames, wires, place(m, frames))):
            desc = m.txdesc + 12 * i
            size = (w + 8 + 3) & ~3
            last = i == count - 1
            assert m.word(desc) == 0x80000000 | (last << 30) | ((w + 8) << 14) | size, (i, hex(m.word(desc)))
            assert m.word(desc + 4) == address - 8
            assert m.word(desc + 8) == (0 if last else desc + 12)
            seq = struct.unpack('<H', f[22:24])[0] >> 4
            empty = 0 if last else empties[i]
            dma = bytes(m.cpu.mem_read(address - 8, size))
            assert dma[:8] == struct.pack('<II', w | (seq & 255) << 16, empty | empty << 8), (i, dma[:8].hex())
            assert dma[8:8 + len(f)] == f and dma[8 + len(f):] == bytes(size - 8 - len(f))
        assert m.word(m.txbuf + TX_MEMORY) == GUARD
        # Nothing to read while it is sent
        assert block_ack(m) is None
        complete(m, 0, ssn=100, low=0x80000005, high=0x12345678)
        assert block_ack(m) == (100, 0x1234567880000005)
        cases += 1
    assert len(m.transmitted) == sent + cases
    # Not answered: no block ack to read, even with values in the registers
    frames = [qos(7, 50), qos(8, 50)]
    assert submit(m, frames, 0x17, 0) == 1
    complete(m, 0x5000, ssn=7, low=3)
    assert block_ack(m) is None
    # A frame sent with ACK after it leaves nothing to read either
    data, _ = frame(False, False, 23)
    m.cpu.mem_write(INPUT, data)
    m.call('WifiMacPacketTx', INPUT, len(data), 1, 0, 0x17, 7, 2)
    assert m.word(BASE + 0xd6c) & 0x07000000 == 0x01000000
    complete(m, 0, ssn=9, low=1)
    assert block_ack(m) is None
    cases += 2
    # Block ack request: 20 bytes, answered with a block ack, at a legacy or
    # an HT rate. Without ACK, with CCMP or with another length: refused.
    bar = struct.pack('<HH', 0x0084, 60) + AP + STA + struct.pack('<HH', 0x0004, 123 << 4)
    for rate, queue in ((0x0b, 0xc2200000), (0x17, 0xc2600000)):
        m.cpu.mem_write(INPUT, bar)
        m.call('WifiMacPacketTx', INPUT, 20, 1, 0, rate, 7, 2)
        assert m.cpu.reg_read(UC_RISCV_REG_A0) == 1
        assert m.word(BASE + 0xd6c) == (m.txdesc & 0xfffff) | queue, hex(m.word(BASE + 0xd6c))
        assert m.word(m.txdesc) == 0xc0000000 | (32 << 14) | 2048
        assert bytes(m.cpu.mem_read(m.txbuf, 32)) == struct.pack('<II', 24, 0) + bar + bytes(4)
        complete(m, 0, ssn=123, low=0)
        assert block_ack(m) == (123, 0)
        cases += 1
    for args in ((20, 0, 0), (20, 1, 1), (24, 1, 0)):
        m.cpu.mem_write(INPUT, bar + bytes(4))
        m.call('WifiMacPacketTx', INPUT, args[0], args[1], args[2], 0x0b, 7, 2)
        assert m.cpu.reg_read(UC_RISCV_REG_A0) == 0, args
        cases += 1
    # Refused before any register is written: one MPDU, nine, a legacy rate,
    # another receiver, a group receiver, another TID, no-ACK policy, not QoS
    # data, protected without CCMP by the MAC, CCMP without keys, longer than
    # the vendor sends at the rate (9214 bytes at MCS 1, 4800 the limit; 4606
    # at MCS 0, 3245), a spacing that is not a multiple of four or above 1023
    good = [qos(1, 40), qos(2, 40)]
    refused = (([qos(1, 40)], 0x17, 0, 0), ([qos(n, 10) for n in range(9)], 0x17, 0, 0),
               (good, 0x0b, 0, 0), ([qos(1, 40), qos(2, 40, ra=STA)], 0x17, 0, 0),
               ([qos(1, 40, ra=b'\x01' + AP[1:]), qos(2, 40, ra=b'\x01' + AP[1:])], 0x17, 0, 0),
               ([qos(1, 40), qos(2, 40, tid=5)], 0x17, 0, 0), ([qos(1, 40), qos(2, 40, policy=1)], 0x17, 0, 0),
               ([qos(1, 40, fc=0x0108), qos(2, 40, fc=0x0108)], 0x17, 0, 0),
               ([qos(1, 40, fc=0x4188), qos(2, 40, fc=0x4188)], 0x17, 0, 0),
               ([qos(1, 40, fc=0x4188), qos(2, 40, fc=0x4188)], 0x17, 0, 1),
               ([qos(n, 1500) for n in range(6)], 0x11, 0, 0), ([qos(n, 1500) for n in range(3)], 0x10, 0, 0),
               (good, 0x17, 18, 0), (good, 0x17, 1024, 0))
    for frames, rate, spacing, ccmp in refused:
        before = [m.word(BASE + m.off(r)) for r in (0x1488, 0x1494, 0xd6c, 0xd60)]
        assert submit(m, frames, rate, spacing, ccmp) == 0, (len(frames), hex(rate), spacing, ccmp)
        assert [m.word(BASE + m.off(r)) for r in (0x1488, 0x1494, 0xd6c, 0xd60)] == before
        cases += 1
    # MPDUs outside the transmit memory, or with no room for their DMA header
    for base in (0x40870000, m.txqueue - 8, m.txqueue + TX_QUEUE - 120):
        before = [m.word(BASE + m.off(r)) for r in (0x1488, 0x1494, 0xd6c, 0xd60)]
        assert submit(m, good, 0x17, 0, base=base) == 0, hex(base)
        assert [m.word(BASE + m.off(r)) for r in (0x1488, 0x1494, 0xd6c, 0xd60)] == before
        cases += 1
    # While a transmission is owned, nothing else is accepted
    assert submit(m, good, 0x17, 0) == 1
    assert submit(m, good, 0x17, 0) == 0
    complete(m, 0x5000)
    cases += 1
    return cases


def check_block_ack(m):
    # The packet test has no station and no block ack agreement.
    if not any(name.startswith('_Z26WifiMacPacketBlockAckStart') for name in m.symbols):
        return 0
    peer = bytes.fromhex('0a1b2c3d4e5f')
    m.cpu.mem_write(INPUT, peer)
    writes = []

    def record(cpu, access, address, size, value, data):
        writes.append((address - BASE, value & 0xffffffff))

    hook = m.cpu.hook_add(UC_HOOK_MEM_WRITE, record, begin=BASE + 0x168, end=BASE + 0x2b7)
    cases = 0
    for index, tid, ssn in ((0, 0, 1), (1, 5, 4095), (3, 7, 0x123)):
        e = m.ba_stride * index
        # Bits outside the starting sequence number are kept; the
        # configuration word is replaced.
        m.put(BASE + m.off(0x2a0) - e, 0xabcde000)
        m.put(BASE + m.off(0x290) - e, 0x8000f00f)
        used = m.word(BASE + m.off(0x2b4))
        writes.clear()
        m.call('WifiMacPacketBlockAckStart', index, INPUT, tid, ssn)
        assert m.cpu.reg_read(UC_RISCV_REG_A0) == 1
        assert writes == [(m.off(0x298) - e, 0x3d2c1b0a), (m.off(0x294) - e, 0x5f4e | 64 << 18),
                          (m.off(0x2a0) - e, 0xabcde000 | ssn), (m.off(0x290) - e, 0x0000f00f),
                          (m.off(0x2a8) - e, 0), (m.off(0x2b0) - e, 0), (m.off(0x2b4), used | 1 << index),
                          (m.off(0x290) - e, tid << 12 | m.ba_enable)], [(hex(a), hex(v)) for a, v in writes]
        cases += 1
    for index, tid, pointer in ((4, 0, INPUT), (0, 16, INPUT), (0, 0, 0)):
        writes.clear()
        m.call('WifiMacPacketBlockAckStart', index, pointer, tid, 0)
        assert m.cpu.reg_read(UC_RISCV_REG_A0) == 0 and writes == []
        cases += 1
    writes.clear()
    m.call('WifiMacPacketBlockAckEnd', 1)
    # Entry 1 holds TID 5: enable bit 31 cleared, state cleared, bit 31 set
    # again, then the whole word cleared
    e = m.ba_stride
    assert writes == [(m.off(0x290) - e, 5 << 12 | (m.ba_enable & 0x7fffffff)), (m.off(0x2a8) - e, 0),
                      (m.off(0x2b0) - e, 0), (m.off(0x290) - e, 5 << 12 | m.ba_enable),
                      (m.off(0x290) - e, 0)], [(hex(a), hex(v)) for a, v in writes]
    writes.clear()
    m.call('WifiMacPacketBlockAckEnd', 4)
    assert writes == []
    m.cpu.hook_del(hook)
    return cases + 2


def check_in_place(m, sent):
    # A frame in the transmit memory is read there: its descriptor points at
    # its DMA header, the bytes after it are cleared for the FCS and padding,
    # and the copy buffer is not used
    cases = 0
    for protected, length in ((False, 23), (False, 1508), (True, 344)):
        data, _ = frame(protected, False, length)
        address = place(m, [data])[0]
        m.cpu.mem_write(address + len(data), b'\xee' * 16)
        m.cpu.mem_write(m.txbuf, b'\x5a' * 64)
        m.call('WifiMacPacketTx', address, len(data), 1, 0, 0, 7, 2)
        assert m.cpu.reg_read(UC_RISCV_REG_A0) == 1
        wire = len(data) + 4
        size = (wire + 8 + 3) & ~3
        assert m.word(m.txdesc) == 0xc0000000 | ((wire + 8) << 14) | size, hex(m.word(m.txdesc))
        assert m.word(m.txdesc + 4) == address - 8 and m.word(m.txdesc + 8) == 0
        dma = bytes(m.cpu.mem_read(address - 8, size))
        assert dma[:8] == struct.pack('<II', wire, 0)
        assert dma[8:8 + len(data)] == data and dma[8 + len(data):] == bytes(size - 8 - len(data))
        assert bytes(m.cpu.mem_read(address + size - 8, 1)) == b'\xee'
        assert bytes(m.cpu.mem_read(m.txbuf, 64)) == b'\x5a' * 64
        complete(m, 0)
        assert len(m.transmitted) == sent + cases + 1
        cases += 1
    return cases


def check_backoff(m, sent):
    # AIFSN in bits 27:24 and backoff slots in bits 21:12 of +D68 (C6
    # hal_mac_tx_config_edca); AIFSN 0 or above 15, or a backoff above 1023,
    # is refused and writes nothing.
    data, _ = frame(False, False, 23)
    m.cpu.mem_write(INPUT, data)
    values = ((0, 2), (1, 2), (7, 2), (15, 2), (512, 2), (1023, 2), (7, 1), (7, 3), (3, 7), (0, 15))
    for backoff, aifsn in values + ((1024, 2), (0xffffffff, 2), (7, 0), (7, 16)):
        before = m.word(BASE + 0xd68)
        m.call('WifiMacPacketTx', INPUT, len(data), 1, 0, 0, backoff, aifsn)
        if backoff > 1023 or not 1 <= aifsn <= 15:
            assert m.cpu.reg_read(UC_RISCV_REG_A0) == 0, f'backoff {backoff} AIFSN {aifsn} accepted'
            assert m.word(BASE + 0xd68) == before
            continue
        assert m.cpu.reg_read(UC_RISCV_REG_A0) == 1, f'backoff {backoff} AIFSN {aifsn} refused'
        assert m.word(BASE + 0xd68) == 0x10000064 | (aifsn << 24) | (backoff << 12), hex(m.word(BASE + 0xd68))
        m.put(BASE + 0xcb8, 1)
        m.put(BASE + m.off(0x14e8), 0)
        m.raw |= TX
        m.interrupt()
        assert not m.queued
        m.call('WifiMacPacketCheckStatus')
        sent += 1
        assert len(m.transmitted) == sent
    return len(values) + 4


def check_rates(m, txdesc, sent):
    power = m.address('s_Power')
    # A different power in each entry, so that the entry read is seen
    # Three bytes per rate on the C5: its TX words take the first two, as on
    # the C6 and C61 (pinned C5 hal_mac_tx_set_ppdu for these frames)
    m.cpu.mem_write(power, bytes((7 * i + 3) & 0x3f for i in range(43 * m.power_bytes)))
    table = [struct.unpack('<bb', bytes(m.cpu.mem_read(power + m.power_bytes * i, 2))) for i in range(43)]
    data, _ = frame(False, False, 23)
    m.cpu.mem_write(INPUT, data)
    wire = len(data) + 4
    for rate in range(43):
        # Bits outside those of the HT setup must be kept.
        m.put(BASE + m.off(0x14b0), 0xffffffff)
        m.put(BASE + 0xd60, 0xffffffff)
        before = (m.word(BASE + m.off(0x1488)), m.word(BASE + m.off(0x14bc)), m.word(BASE + m.off(0x14ac)))
        m.call('WifiMacPacketTx', INPUT, len(data), 1, 0, rate, 7, 2)
        if rate not in RESPONSE:
            assert m.cpu.reg_read(UC_RISCV_REG_A0) == 0, f'rate code {rate:#04x} accepted'
            assert (m.word(BASE + m.off(0x1488)), m.word(BASE + m.off(0x14bc)),
                    m.word(BASE + m.off(0x14ac))) == before
            continue
        assert m.cpu.reg_read(UC_RISCV_REG_A0) == 1, f'rate code {rate:#04x} refused'
        response = RESPONSE[rate]
        ht = rate >= 16
        sgi = rate >= 26
        mcs = rate - (26 if sgi else 16)
        power = rate - 10 if sgi else rate
        assert m.word(BASE + m.off(0x14bc)) == 0x00400004 | (response << 6)
        expected = ((table[power][0] & 0xffffffff) | ((table[response][0] << 16) & 0xffffffff) |
                    ((table[response][1] << 24) & 0xffffffff))
        if ht:
            expected |= (table[power][1] << 8) & 0xffffffff
            assert m.word(BASE + m.off(0x1488)) == (1 << 25) | ((rate & 31) << 12), hex(m.word(BASE + m.off(0x1488)))
            assert m.word(BASE + m.off(0x1494)) == mcs | (wire << 8) | 0x07000000 | (sgi << 31), hex(m.word(BASE + m.off(0x1494)))
            assert m.word(BASE + m.off(0x14b0)) == 0xffe00000
            assert m.word(BASE + m.off(0x14b8)) == (mcs << 28) | 0x00400000 | wire
            assert m.word(BASE + 0xd60) == 0x40000000
            queue = 0xc1600000
        else:
            assert m.word(BASE + m.off(0x1488)) == wire | (rate << 12)
            assert m.word(BASE + m.off(0x14b0)) == 0xffffffff
            assert m.word(BASE + m.off(0x14b8)) == 0
            assert m.word(BASE + 0xd60) == 0x7fffffff
            queue = 0xc1200000
        assert m.word(BASE + m.off(0x14ac)) == expected, f'rate code {rate:#04x} power'
        assert m.word(BASE + 0xd6c) == ((txdesc & 0xfffff) | queue), hex(m.word(BASE + 0xd6c))
        assert m.word(txdesc) == (0xc0000000 | ((len(data) + 12) << 14) | 2048)
        m.put(BASE + 0xcb8, 1)
        m.put(BASE + m.off(0x14e8), 0)
        m.raw |= TX
        m.interrupt()
        assert not m.queued
        m.call('WifiMacPacketCheckStatus')
        sent += 1
        assert len(m.transmitted) == sent
    return len(RESPONSE)


def check_protection(m):
    # Protection at 11 Mbps with the short preamble (7): an RTS before each
    # OFDM or HT frame (+D60 bit 31) at that rate (+14BC bits 13:6, power
    # bytes 3:2 of +14AC); DSSS and CCK frames go without it.
    power = m.address('s_Power')
    table = [struct.unpack('<bb', bytes(m.cpu.mem_read(power + m.power_bytes * i, 2))) for i in range(43)]
    data, _ = frame(False, False, 23)
    m.cpu.mem_write(INPUT, data)
    sent = len(m.transmitted)
    cases = 0

    def send(rate, rts, rts_rate):
        nonlocal sent, cases
        m.put(BASE + 0xd60, 0x7fffffff)
        m.call('WifiMacPacketTx', INPUT, len(data), 1, 0, rate, 7, 2)
        assert m.cpu.reg_read(UC_RISCV_REG_A0) == 1
        bit31 = m.word(BASE + 0xd60) >> 31
        assert bit31 == rts, f'rate {rate:#04x}: RTS bit {bit31}'
        assert (m.word(BASE + m.off(0x14bc)) >> 6) & 0xff == rts_rate, hex(m.word(BASE + m.off(0x14bc)))
        assert m.word(BASE + m.off(0x14ac)) >> 16 == ((table[rts_rate][0] & 0xff) |
                                              ((table[rts_rate][1] & 0xff) << 8))
        m.put(BASE + 0xcb8, 1)
        m.put(BASE + m.off(0x14e8), 0)
        m.raw |= TX
        m.interrupt()
        m.call('WifiMacPacketCheckStatus')
        sent += 1
        assert len(m.transmitted) == sent
        cases += 1

    def protect(on, rate):
        m.call('WifiMacPacketProtection', on, rate)
        return m.cpu.reg_read(UC_RISCV_REG_A0) & 0xff

    # An OFDM protection rate is refused and leaves protection off
    assert protect(1, 0x0a) == 0
    send(0x1b, 0, RESPONSE[0x1b])
    assert protect(1, 7) == 1
    for rate in (0x00, 0x03, 0x07):
        send(rate, 0, RESPONSE[rate])
    for rate in (0x0b, 0x0a, 0x0c, 0x10, 0x1b, 0x21):
        send(rate, 1, 7)
    assert protect(1, 0) == 1
    send(0x13, 1, 0)
    assert protect(0, 7) == 1
    send(0x1b, 0, RESPONSE[0x1b])
    send(0x0a, 0, RESPONSE[0x0a])
    return cases + 3


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('elf', type=Path, nargs='+')
    for path in parser.parse_args().elf:
        check(path)
