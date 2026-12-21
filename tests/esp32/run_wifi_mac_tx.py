#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 I-SYST inc.
"""Check native C6 TX framing in managed station/packet-test images.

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
and hal_agreement_del_rx_ba.
DMA/MMIO are observed, not a simulation of radio encryption or AP acceptance.
Requires the dependencies of run_wifi_mac_packet and Python cryptography.
"""
import argparse
from pathlib import Path
import struct

from cryptography.hazmat.primitives.ciphers.aead import AESCCM
from unicorn import UC_HOOK_MEM_WRITE
from unicorn.riscv_const import UC_RISCV_REG_A0
from run_wifi_mac_packet import Machine, BASE, COUNT, CAPACITY, GUARD, TX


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
    txdesc = m.dma + COUNT * 12 + COUNT * (CAPACITY + 4)
    txbuf = txdesc + 12
    cases = 0
    # Alternate protected and cleartext traffic to detect a stale selector.
    for management in (False, True):
        for length in (1, 23, 344, 1508):
            for protected in (True, False):
                data, body = frame(protected, management, length)
                m.cpu.mem_write(INPUT, data)
                m.call('WifiMacPacketTx', INPUT, len(data), 1, 0, 0, 7, 2)
                assert m.cpu.reg_read(UC_RISCV_REG_A0) == 1
                plcp = m.word(BASE + 0x1488)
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
                assert m.word(txbuf + 2048) == GUARD
                assert m.word(BASE + 0xd6c) == ((txdesc & 0xfffff) | 0xc1200000)
                if protected:
                    header = dma[8:32]
                    aad = bytes((header[0] if management else header[0] & 0x8f,
                                 (header[1] & 0xc7) | 0x40)) + header[4:22] + b'\0\0'
                    nonce = bytes((0x10 if management else 0,)) + STA + bytes.fromhex('000000000001')
                    assert AESCCM(KEY, tag_length=8).decrypt(nonce, dma[40:-4], aad) == body
                m.put(BASE + 0xcb8, 1)
                m.put(BASE + 0x14e8, 0)
                m.raw |= TX
                m.interrupt()
                m.dispatch()
                m.call('WifiMacPacketCheckStatus')
                assert len(m.transmitted) == cases + 1
                cases += 1
    rates = check_rates(m, txdesc, cases)
    backoffs = check_backoff(m, cases + rates)
    agreements = check_block_ack(m)
    print(f'{path.parent.name}: {cases} TX selector/DMA checks, {rates} rate checks, '
          f'{backoffs} backoff checks, {agreements} block ack agreement checks PASS; RF NOT MODELED')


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
        e = 40 * index
        # Bits outside the starting sequence number are kept; the
        # configuration word is replaced.
        m.put(BASE + 0x2a0 - e, 0xabcde000)
        m.put(BASE + 0x290 - e, 0x8000f00f)
        used = m.word(BASE + 0x2b4)
        writes.clear()
        m.call('WifiMacPacketBlockAckStart', index, INPUT, tid, ssn)
        assert m.cpu.reg_read(UC_RISCV_REG_A0) == 1
        assert writes == [(0x298 - e, 0x3d2c1b0a), (0x294 - e, 0x5f4e | 64 << 18),
                          (0x2a0 - e, 0xabcde000 | ssn), (0x290 - e, 0x0000f00f),
                          (0x2a8 - e, 0), (0x2b0 - e, 0), (0x2b4, used | 1 << index),
                          (0x290 - e, tid << 12 | 0xc0000005)], [(hex(a), hex(v)) for a, v in writes]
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
    assert writes == [(0x290 - 40, 5 << 12 | 0x40000005), (0x2a8 - 40, 0), (0x2b0 - 40, 0),
                      (0x290 - 40, 5 << 12 | 0xc0000005), (0x290 - 40, 0)], [(hex(a), hex(v)) for a, v in writes]
    writes.clear()
    m.call('WifiMacPacketBlockAckEnd', 4)
    assert writes == []
    m.cpu.hook_del(hook)
    return cases + 2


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
        m.put(BASE + 0x14e8, 0)
        m.raw |= TX
        m.interrupt()
        m.dispatch()
        m.call('WifiMacPacketCheckStatus')
        sent += 1
        assert len(m.transmitted) == sent
    return len(values) + 4


def check_rates(m, txdesc, sent):
    power = m.address('s_Power')
    # A different power in each entry, so that the entry read is seen
    m.cpu.mem_write(power, bytes((7 * i + 3) & 0x3f for i in range(86)))
    table = [struct.unpack('<bb', bytes(m.cpu.mem_read(power + 2 * i, 2))) for i in range(43)]
    data, _ = frame(False, False, 23)
    m.cpu.mem_write(INPUT, data)
    wire = len(data) + 4
    for rate in range(43):
        # Bits outside those of the HT setup must be kept.
        m.put(BASE + 0x14b0, 0xffffffff)
        m.put(BASE + 0xd60, 0xffffffff)
        before = (m.word(BASE + 0x1488), m.word(BASE + 0x14bc), m.word(BASE + 0x14ac))
        m.call('WifiMacPacketTx', INPUT, len(data), 1, 0, rate, 7, 2)
        if rate not in RESPONSE:
            assert m.cpu.reg_read(UC_RISCV_REG_A0) == 0, f'rate code {rate:#04x} accepted'
            assert (m.word(BASE + 0x1488), m.word(BASE + 0x14bc),
                    m.word(BASE + 0x14ac)) == before
            continue
        assert m.cpu.reg_read(UC_RISCV_REG_A0) == 1, f'rate code {rate:#04x} refused'
        response = RESPONSE[rate]
        ht = rate >= 16
        sgi = rate >= 26
        mcs = rate - (26 if sgi else 16)
        power = rate - 10 if sgi else rate
        assert m.word(BASE + 0x14bc) == 0x00400004 | (response << 6)
        expected = ((table[power][0] & 0xffffffff) | ((table[response][0] << 16) & 0xffffffff) |
                    ((table[response][1] << 24) & 0xffffffff))
        if ht:
            expected |= (table[power][1] << 8) & 0xffffffff
            assert m.word(BASE + 0x1488) == (1 << 25) | ((rate & 31) << 12), hex(m.word(BASE + 0x1488))
            assert m.word(BASE + 0x1494) == mcs | (wire << 8) | 0x07000000 | (sgi << 31), hex(m.word(BASE + 0x1494))
            assert m.word(BASE + 0x14b0) == 0xffe00000
            assert m.word(BASE + 0x14b8) == (mcs << 28) | 0x00400000 | wire
            assert m.word(BASE + 0xd60) == 0x40000000
            queue = 0xc1600000
        else:
            assert m.word(BASE + 0x1488) == wire | (rate << 12)
            assert m.word(BASE + 0x14b0) == 0xffffffff
            assert m.word(BASE + 0x14b8) == 0
            assert m.word(BASE + 0xd60) == 0x7fffffff
            queue = 0xc1200000
        assert m.word(BASE + 0x14ac) == expected, f'rate code {rate:#04x} power'
        assert m.word(BASE + 0xd6c) == ((txdesc & 0xfffff) | queue), hex(m.word(BASE + 0xd6c))
        assert m.word(txdesc) == (0xc0000000 | ((len(data) + 12) << 14) | 2048)
        m.put(BASE + 0xcb8, 1)
        m.put(BASE + 0x14e8, 0)
        m.raw |= TX
        m.interrupt()
        m.dispatch()
        m.call('WifiMacPacketCheckStatus')
        sent += 1
        assert len(m.transmitted) == sent
    return len(RESPONSE)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('elf', type=Path, nargs='+')
    for path in parser.parse_args().elf:
        check(path)
