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
to 7, also check HT-SIG in +1494, +14B0, +14B8, +D60 and +D6C. The expected
words are those the pinned C6 hal_mac_tx_set_ppdu wrote when run under
emulation for one 20 MHz frame on a queue that has set up an A-MPDU before.
DMA/MMIO are observed, not a simulation of radio encryption or AP acceptance.
Requires the dependencies of run_wifi_mac_packet and Python cryptography.
"""
import argparse
from pathlib import Path
import struct

from cryptography.hazmat.primitives.ciphers.aead import AESCCM
from unicorn.riscv_const import UC_RISCV_REG_A0
from run_wifi_mac_packet import Machine, BASE, COUNT, CAPACITY, GUARD, TX


KEY = bytes(range(16))
# Rate code -> response rate code, from C6 mac_tx_get_rts_rate
RESPONSE = {0: 0, 1: 1, 2: 1, 3: 1, 5: 5, 6: 5, 7: 5, 8: 9, 9: 9, 10: 10,
            11: 11, 12: 9, 13: 9, 14: 10, 15: 11,
            16: 11, 17: 10, 18: 10, 19: 9, 20: 9, 21: 9, 22: 9, 23: 9}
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
    print(f'{path.parent.name}: {cases} TX selector/DMA checks, {rates} rate checks, '
          f'{backoffs} backoff checks PASS; RF NOT MODELED')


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
        mcs = rate - 16
        assert m.word(BASE + 0x14bc) == 0x00400004 | (response << 6)
        expected = ((table[rate][0] & 0xffffffff) | ((table[response][0] << 16) & 0xffffffff) |
                    ((table[response][1] << 24) & 0xffffffff))
        if ht:
            expected |= (table[rate][1] << 8) & 0xffffffff
            assert m.word(BASE + 0x1488) == (1 << 25) | (rate << 12), hex(m.word(BASE + 0x1488))
            assert m.word(BASE + 0x1494) == mcs | (wire << 8) | 0x07000000, hex(m.word(BASE + 0x1494))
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
