#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 I-SYST inc.
"""Execute native station association/WPA/CCMP/Ethernet on RV32.

Radio RX/TX, entropy and the SYSTIMER count are fixtures. Production public
Wifi/NetIntrf, station state, WPA, crypto, deadlines and application queue run.
Uses test credentials and independently generated protocol messages. No RF
interoperability or physical IP result is claimed.
"""
import argparse
import hashlib
import hmac
from pathlib import Path
import struct
import subprocess
import tempfile
from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_RISCV, UC_MODE_RISCV32, UC_HOOK_MEM_READ, UC_HOOK_CODE
from unicorn.riscv_const import UC_RISCV_REG_A0, UC_RISCV_REG_A1, UC_RISCV_REG_A2, UC_RISCV_REG_MSTATUS, UC_RISCV_REG_PC, UC_RISCV_REG_RA, UC_RISCV_REG_SP
from cryptography.hazmat.primitives.ciphers.aead import AESCCM
from cryptography.exceptions import InvalidTag
from cryptography.hazmat.primitives.keywrap import aes_key_wrap
from wifi_protocol_peer import packet

ROOT = Path(__file__).resolve().parents[2]
STOP = 0x10f000
MAC = bytes.fromhex('020000000001')
AP = bytes.fromhex('020000000002')
PEER = bytes.fromhex('020000000003')
# MAC transmit results: completion reason in bits 15:12
TX_NO_ACK = 0x5000
TX_KEY_ERROR = 0x40c0
TX_LIFETIME = 0x8000f001
TX_COLLISION = 0x8000f002
TX_ATTEMPTS = 7
HOOKS = ('test_init', 'test_connect', 'test_key', 'test_pump', 'test_done', 'test_tx_result', 'test_receive',
         'test_link', 'test_send', 'test_read', 'test_stop', 'test_disconnect', 'test_scan', 'test_scan_results',
         'test_ip_start', 'test_ip_tick', 'test_ip_ready', 'test_ip_address', 'test_ip_udp_open',
         'test_ip_tcp_open', 'test_ip_udp_send', 'test_ip_tcp_send', 'test_ip_udp_read', 'test_ip_tcp_read', 'test_ip_close')


def build(out, prefix, opt):
    native = ('wifi_station_esp32c6.cpp', 'wifi_sta_frame_esp32c6.cpp',
              'wifi_device_esp32c6.cpp', 'wifi_esp32c6.cpp', 'wifi_evt_esp32c6.cpp', 'wifi_notify_esp32c6.cpp',
              'wifi_log_esp32c6.cpp', 'wifi_reg_esp32c6.cpp',
              'wifi_mac_packet_format.cpp')
    sources = [ROOT / 'RISCV/Espressif/src' / x for x in native] + [ROOT / p for p in (
        'tests/esp32/wifi_native_test.cpp', 'src/net/wifi_wpa.cpp', 'RISCV/src/iatomic.c', 'src/cfifo.c',
        'src/app_evt_handler.cpp', 'src/app_run.cpp', 'src/net/wifi_evt.cpp',
        'src/device.cpp', 'src/device_intrf.cpp', 'src/CppRuntimeOverload.cpp',
        'src/crypto/crypto.cpp', 'src/crypto/crypto_default.cpp',
        'src/crypto/crypto_aes_modes.cpp', 'src/crypto/crypto_aes_soft.cpp',
        'src/crypto/crypto_softsha256.cpp', 'src/crypto/crypto_softsha1.cpp',
        'src/isha1.c', 'src/crypto/crypto_softrng.cpp', 'src/crypto/crypto_uecc.cpp',
        'src/crypto/crypto_p256.cpp', 'micro-ecc/uECC.c')]
    flags = ['-march=rv32imc_zicsr', '-mabi=ilp32', opt, '-g', '-ffunction-sections',
             '-fdata-sections', '-DESP32C6', '-DuECC_ENABLE_VLI_API=1', '-fno-pic', '-fno-pie',
             *['-I' + str(ROOT / p) for p in ('include', 'RISCV/include', 'RISCV/Espressif/include',
                'RISCV/Espressif/ESP32C/ESP32C6/include', 'RISCV/Espressif/ESP32C/ESP32C6/lib/include', 'micro-ecc')]]
    lwip = ROOT.parent / 'external/lwip'
    sources += sorted((lwip / 'src/core').glob('*.c')) + sorted((lwip / 'src/core/ipv4').glob('*.c'))
    sources += [lwip / 'src/netif/ethernet.c', ROOT / 'src/net/ip_lwip.cpp']
    flags = ['-I' + str(ROOT / 'tests/net/hostport'), '-I' + str(ROOT / 'include/net/lwip'),
             '-I' + str(lwip / 'src/include'), *flags]
    objects = []
    for n, src in enumerate(sources):
        obj = out / f'{n}.o'
        compiler = [prefix + 'gcc', '-std=c17'] if src.suffix == '.c' else [prefix + 'g++', '-std=gnu++20', '-fno-exceptions', '-fno-rtti']
        subprocess.run([*compiler, *flags, '-c', src, '-o', obj], check=True)
        objects.append(obj)
    elf = out / 'native.elf'
    subprocess.run([prefix + 'g++', *flags, '-nostartfiles', '-nostdlib',
        '-Wl,--gc-sections,--no-relax,-Ttext=0x10000,-Tdata=0x40810000,-e,test_prepare',
        *['-Wl,-u,' + n for n in HOOKS], *objects, '-Wl,--start-group', '-lc_nano', '-lgcc',
        '-lnosys', '-Wl,--end-group', '-o', elf], check=True)
    return elf


class Machine:
    def __init__(self, path):
        self.cpu = Uc(UC_ARCH_RISCV, UC_MODE_RISCV32)
        self.cpu.mem_map(0x1000, 0x110000)
        self.cpu.mem_map(0x40800000, 0x80000)
        self.cpu.mem_map(0x60000000, 0x100000)
        self.now = 1
        self.cpu.hook_add(UC_HOOK_MEM_READ, self.clock, begin=0x6000a000, end=0x6000a100)
        with path.open('rb') as stream:
            elf = ELFFile(stream)
            for seg in elf.iter_segments():
                if seg['p_type'] == 'PT_LOAD': self.cpu.mem_write(seg['p_vaddr'], seg.data())
            self.symbols = {s.name: s['st_value'] for s in elf.get_section_by_name('.symtab').iter_symbols() if s.name and s['st_shndx'] != 'SHN_UNDEF'}
            array = elf.get_section_by_name('.init_array')
            constructors = array.data() if array else b''
        for offset in range(0, len(constructors), 4):
            self.symbols['ctor'] = struct.unpack_from('<I', constructors, offset)[0]
            self.call('ctor')
        self.call('test_prepare')
        self.cpu.hook_add(UC_HOOK_CODE, self.crypto_tx,
                          begin=self.symbols['test_radio_crypto_tx_hook'],
                          end=self.symbols['test_radio_crypto_tx_hook'])
        self.cpu.hook_add(UC_HOOK_CODE, self.crypto_rx,
                          begin=self.symbols['test_radio_crypto_rx_hook'],
                          end=self.symbols['test_radio_crypto_rx_hook'])

    def clock(self, cpu, access, address, size, value, data):
        if hasattr(self, 'symbols') and 'g_NetTestMs' in self.symbols:
            self.now = max(self.now, struct.unpack('<Q', self.read('g_NetTestMs', 8))[0] * 1000)
        values = {0x6000a004: 1 << 29, 0x6000a040: self.now * 16 >> 32, 0x6000a044: self.now * 16 & 0xffffffff}
        if address in values: cpu.mem_write(address, struct.pack('<I', values[address]))

    def read(self, name, size): return bytes(self.cpu.mem_read(self.symbols[name], size))
    def get(self, name): return struct.unpack('<I', self.read(name, 4))[0]
    def put(self, name, data): self.cpu.mem_write(self.symbols[name], bytes(data))
    def call(self, name, *args):
        before = self.cpu.reg_read(UC_RISCV_REG_MSTATUS)
        self.cpu.reg_write(UC_RISCV_REG_SP, 0x108000)
        self.cpu.reg_write(UC_RISCV_REG_RA, STOP)
        for reg, value in zip((UC_RISCV_REG_A0, UC_RISCV_REG_A1, UC_RISCV_REG_A2), args): self.cpu.reg_write(reg, value)
        self.cpu.emu_start(self.symbols[name], STOP, count=30000000)
        assert self.cpu.reg_read(UC_RISCV_REG_PC) == STOP, (name, hex(self.cpu.reg_read(UC_RISCV_REG_PC)))
        assert self.cpu.reg_read(UC_RISCV_REG_MSTATUS) == before
        assert self.get('test_heap') == 0
        return self.cpu.reg_read(UC_RISCV_REG_A0)
    def receive(self, frame):
        plain = self.rx_plain(frame)
        self.put('test_packet', plain)
        self.call('test_receive', len(plain))
    def advance(self, us):
        self.now += us
        self.call('test_pump')
    def tx(self): return self.read('test_tx', self.get('test_tx_len'))

    def crypto_tx(self, cpu, address, size, context):
        if not self.get('test_tx_ccmp'):
            return
        assert self.get('test_key_mask') & 16 and not self.get('test_key_pending')
        frame = self.tx()
        key = self.read('test_keys', 80)[64:80]
        h = hlen(frame)
        iv = frame[h:h + 8]
        pn = int.from_bytes(iv[:2] + iv[4:], 'little')
        assert pn and iv[2:4] == b'\0\x20'
        encrypted = ccmp(frame[:h], frame[h + 8:], key, pn)
        self.put('test_tx', encrypted)
        self.put('test_tx_len', struct.pack('<I', len(encrypted)))

    def rx_plain(self, frame):
        # Known-key AESCCM models only the MAC boundary. The production
        # station must install the key and enforce PN/address/PMF checks.
        # Separate managed-ELF tests cover the real C6 MMIO/DMA implementation.
        self.put('test_rx_ccmp', struct.pack('<I', 0))
        self.put('test_rx_state', struct.pack('<I', 0))
        self.put('test_rx_match', struct.pack('<I', 1))
        if len(frame) < 40 or not frame[1] & 0x40:
            return frame
        length = 26 if frame[0] & 0x8c == 0x88 else 24
        iv = frame[length:length + 8]
        slot = iv[3] >> 6 if frame[4] & 1 else 4
        if not self.get('test_key_mask') & (1 << slot):
            return frame
        key = self.read('test_keys', 80)[slot * 16:slot * 16 + 16]
        pn = int.from_bytes(iv[:2] + iv[4:], 'little')
        aad = bytes([frame[0] & 0x8f if frame[0] & 12 == 8 else frame[0],
                     (frame[1] & 0xc7) | 0x40]) + frame[4:22] + bytes([frame[22] & 15, 0])
        priority = 0x10 if frame[0] & 12 == 0 else 0
        if length == 26:
            priority = frame[24] & 15
            aad += bytes([priority, 0])
        try:
            body = AESCCM(key, tag_length=8).decrypt(
                bytes([priority]) + frame[10:16] + pn.to_bytes(6, 'big'), frame[length + 8:], aad)
        except InvalidTag:
            self.put('test_rx_state', struct.pack('<I', 0xf4))
            return frame
        self.put('test_rx_ccmp', struct.pack('<I', 1))
        # C6 hardware strips the MIC; only the header, IV and plaintext remain.
        return frame[:length + 8] + body

    def crypto_rx(self, cpu, address, size, context):
        plain = self.rx_plain(self.read('test_radio_rx', self.get('test_radio_len')))
        self.put('test_radio_rx', plain)
        self.put('test_radio_len', struct.pack('<I', len(plain)))


def header(fc, dst=MAC, third=AP, seq=0):
    return struct.pack('<HH', fc, 314) + dst + AP + third + struct.pack('<H', seq << 4)


def hlen(frame):
    # QoS data has the two-byte QoS control field
    return 26 if frame[0] & 0x8c == 0x88 else 24


def rsn(pmf=False, sha256=False):
    return bytes.fromhex('30140100000fac040100000fac040100000fac') + bytes([6 if sha256 else 2]) + struct.pack('<H', 0x80 if pmf else 0)


# Rate element values, 500 kb/s, bit 7 for a basic rate
RATES_B = b'\x82\x84\x8b\x96'
RATES_G = b'\x82\x84\x8b\x96\x0c\x12\x18\x24', b'\x30\x48\x60\x6c'
# MAC rate codes
R1, R2, R5, R11, R6, R9, R12, R18, R24 = 0x00, 0x01, 0x02, 0x03, 0x0b, 0x0f, 0x0a, 0x0e, 0x09
R11S = 0x07  # 11 Mbps, short preamble
M0, M1, M2, M3 = 0x10, 0x11, 0x12, 0x13  # HT MCS 0 to 3
S0, S1, S2, S3 = 0x1a, 0x1b, 0x1c, 0x1d  # HT MCS 0 to 3, short guard interval
CAP = 0x431  # ESS, privacy, short preamble, short slot
# AP elements: HT Capabilities (MCS 0 to 7, short guard interval at 20 MHz)
# and WMM Parameter (AC_BE AIFSN 3)
AP_HT = bytes([45, 26]) + struct.pack('<H', 0x016c) + b'\x17\xff' + bytes(22)
AP_HT_LONG = bytes([45, 26]) + struct.pack('<H', 0x014c) + b'\x17\xff' + bytes(22)
AP_WMM = bytes([221, 24, 0, 0x50, 0xf2, 2, 1, 1, 0x80, 0, 3, 0xa4, 0, 0, 0x27, 0xa4, 0, 0,
                0x42, 0x43, 0x5e, 0, 0x62, 0x32, 0x2f, 0])
# Station elements of an HT association request: SM power save disabled,
# short guard interval; A-MPDU up to 16383 bytes
STA_HT = bytes([45, 26, 0x2c, 0, 1, 0xff]) + bytes(22)
STA_WMM = bytes([221, 7, 0, 0x50, 0xf2, 2, 0, 1, 0])


def beacon(pmf=False, sha256=False, rates=(RATES_B, b''), erp=None, cap=CAP, ht=False, wmm=None):
    body = b'\x00\x04IEEE\x01' + bytes([len(rates[0])]) + rates[0] + b'\x03\x01\x01'
    if erp is not None: body += bytes([42, 1, erp])
    if rates[1]: body += bytes([50, len(rates[1])]) + rates[1]
    body += rsn(pmf, sha256)
    if ht: body += AP_HT
    if ht if wmm is None else wmm: body += AP_WMM
    return header(0x80, bytes([255]) * 6) + bytes(8) + struct.pack('<HH', 100, cap) + body


def ccmp(frame, body, key, pn, keyid=0):
    qos = frame[0] & 0x80 and frame[0] & 8
    priority = frame[24] & 15 if qos else (0x10 if frame[0] & 12 == 0 else 0)
    aad = bytes([frame[0] & 0x8f if frame[0] & 12 == 8 else frame[0], (frame[1] & 0xc7) | 0x40]) + frame[4:22] + bytes([frame[22] & 15, 0])
    if qos: aad += bytes([frame[24] & 15, 0])
    nonce = bytes([priority]) + frame[10:16] + pn.to_bytes(6, 'big')
    c = pn.to_bytes(6, 'little')
    return frame + c[:2] + bytes([0, 0x20 | keyid << 6]) + c[2:] + AESCCM(key, tag_length=8).encrypt(nonce, body, aad)


def plaintext(frame, key):
    h = hlen(frame)
    c = frame[h:h + 8]
    pn = int.from_bytes(c[:2] + c[4:], 'little')
    aad = bytes([frame[0] & 0x8f if frame[0] & 12 == 8 else frame[0], (frame[1] & 0xc7) | 0x40]) + frame[4:22] + bytes([frame[22] & 15, 0])
    priority = 0x10 if frame[0] & 12 == 0 else 0
    if h == 26:
        priority = frame[24] & 15
        aad += bytes([priority, 0])
    return pn, AESCCM(key, tag_length=8).decrypt(bytes([priority]) + frame[10:16] + pn.to_bytes(6, 'big'), frame[h + 8:], aad)


def resent(m, result):
    # A failed transmission is submitted again at once: the same frame with
    # the Retry bit, the sequence number unchanged. The duration follows the
    # rate of each transmission; the test MAC checks it.
    first = m.tx()
    before = m.get('test_tx_count')
    m.call('test_tx_result', result)
    again = m.tx()
    assert m.get('test_tx_count') == before + 1, hex(result)
    assert again[1] == first[1] | 8 and again[:1] + again[4:] == first[:1] + first[4:], hex(result)
    return again


def associate(m, pmf=False, sha256=False, ip_start=False, retry=False, rates=(RATES_B, b''), erp=None, cap=CAP,
              ht=False, wmm=None, ht_response=True, ap_ht=AP_HT):
    assert m.call('test_init') == 1
    if ip_start:
        assert m.call('test_ip_start') == 1
        m.put('test_radio_auto', struct.pack('<I', 0))
        m.call('test_ip_tick', 60000)  # Console credential entry before link-up.
    assert m.call('test_connect') == 1
    m.receive(beacon(pmf, sha256, rates, erp, cap, ht, wmm))
    asked = ht and (ht if wmm is None else wmm)
    # Finish any directed-SSID probe before switching to station receive policy.
    if m.get('test_tx_count'): m.call('test_done', 0)
    m.advance(300001)
    assert m.tx()[0] == 0xb0, m.tx().hex()
    assert m.get('test_tx_rate') == R1  # Management: lowest basic rate.
    if retry:
        resent(m, TX_NO_ACK)
        assert not m.get('test_disconnected')
    m.call('test_done', 0)
    m.receive(header(0xb0) + struct.pack('<HHH', 0, 2, 0))
    assert m.tx()[0] == 0x00
    assert b'IEEE' in m.tx() and rsn(pmf)[2:18] in m.tx()
    # HT Capabilities and WMM Information only when the AP has both
    assert m.tx().endswith(STA_HT + STA_WMM) == asked and (bytes([45, 26]) in m.tx()) == asked
    if retry:
        resent(m, 1 << 12)
        assert not m.get('test_disconnected')
    m.call('test_done', 0)
    log = m.get('test_log_len')
    response = header(0x10) + struct.pack('<HHH', 0x431, 0, 0xc001)
    if asked and ht_response: response += AP_WMM + ap_ht
    m.receive(response)
    text = m.read('test_log_text', m.get('test_log_len'))[log:]
    expected = b'legacy\r\n'
    if asked and ht_response:
        expected = b'HT 20 MHz, WMM, short GI\r\n' if ap_ht[2] & 0x20 else b'HT 20 MHz, WMM\r\n'
    assert b'Wi-Fi associated: AID=1 ' + expected in text, text
    assert m.call('test_link') == 0


def handshake(m, pmf=False, badmic=False, failed_tx=False, sha256=False, qos=False):
    pmk = hashlib.pbkdf2_hmac('sha1', b'password', b'IEEE', 4096, 32)
    anonce = bytes(range(32, 64))
    gtk = bytes(range(0xa0, 0xb0))
    llc = b'\xaa\xaa\x03\0\0\0\x88\x8e'
    # On a WMM association the AP sends EAPOL as QoS data, TID 7, and the
    # station answers with QoS data, TID 0.
    ap = header(0x288, third=AP) + b'\x07\0' if qos else header(0x208, third=AP)
    m.receive(ap + llc + packet(0x008b if sha256 else 0x008a, 1, anonce))
    h = 26 if qos else 24
    assert hlen(m.tx()) == h and (not qos or m.tx()[24:26] == b'\0\0')
    reply = m.tx()[h + 8:]
    assert m.tx()[h:h + 8] == llc, m.tx().hex()
    snonce = reply[17:49]
    seed = min(MAC, AP) + max(MAC, AP) + min(anonce, snonce) + max(anonce, snonce)
    ptk = b''.join(hmac.digest(pmk, b'Pairwise key expansion\0' + seed + bytes([n]), 'sha1') for n in range(4))[:48]
    if sha256:
        ptk = b''.join(hmac.digest(pmk, struct.pack('<H', n) + b'Pairwise key expansion' + seed + struct.pack('<H', 384), 'sha256') for n in (1, 2))[:48]
    def eapol_mic(message):
        if not sha256:
            return hmac.digest(ptk[:16], message, 'sha1')[:16]
        from cryptography.hazmat.primitives.cmac import CMAC
        from cryptography.hazmat.primitives.ciphers import algorithms
        mac = CMAC(algorithms.AES(ptk[:16]))
        mac.update(bytes(message))
        return mac.finalize()
    copy = bytearray(reply); mic = bytes(copy[81:97]); copy[81:97] = bytes(16)
    assert mic == eapol_mic(copy)
    m.call('test_done', 0)
    data = rsn(pmf, sha256) + b'\xdd\x16\x00\x0f\xac\x01\x01\x00' + gtk
    if pmf: data += b'\xdd\x1c\x00\x0f\xac\x09\x04\x00' + bytes(6) + bytes(range(16))
    if len(data) % 8: data += b'\xdd' + bytes((-len(data) - 1) % 8)
    msg = packet(0x13cb if sha256 else 0x13ca, 2, anonce, aes_key_wrap(ptk[16:32], data))
    msg[81:97] = eapol_mic(msg)
    if badmic: msg[81] ^= 1
    before = m.get('test_tx_count')
    m.receive((header(0x288) + b'\x07\0' if qos else header(0x208)) + llc + msg)
    assert m.call('test_link') == 0
    if badmic:
        assert m.get('test_tx_count') == before
        return ptk, gtk
    assert m.get('test_tx_count') == before + 1
    # Validate the actual fourth message before giving its radio completion.
    # A local authorized state alone does not establish an AP accepted M4.
    final = m.tx()
    assert final[:2] == (b'\x88\x01' if qos else b'\x08\x01') and final[h:h + 8] == llc
    reply = bytearray(final[h + 8:])
    mic = bytes(reply[81:97])
    reply[81:97] = bytes(16)
    assert mic == eapol_mic(reply)
    assert struct.unpack('>H', reply[5:7])[0] == (0x030b if sha256 else 0x030a)
    assert struct.unpack('>Q', reply[9:17])[0] == 2
    if failed_tx:
        for _ in range(TX_ATTEMPTS - 1):
            resent(m, TX_NO_ACK)
        before = m.get('test_tx_count')
    m.call('test_done', failed_tx)
    if failed_tx:
        assert m.get('test_tx_count') == before  # Not sent an eighth time.
    assert m.call('test_link') == (not failed_tx), m.read('test_log_text', m.get('test_log_len')).decode()
    return ptk, gtk


def check(elf):
    cases = 0
    for pmf in (False, True):
        m = Machine(elf)
        associate(m, pmf)
        ptk, gtk = handshake(m, pmf)
        assert m.get('test_connected') == 1
        payload = b'\xaa\xaa\x03\0\0\0\x08\x00' + bytes(range(100))
        rx = ccmp(header(0x4208, third=PEER), payload, ptk[32:], 1)
        m.receive(rx)
        assert m.call('test_read') == 114
        assert m.read('test_rx_frame', 114) == MAC + PEER + b'\x08\x00' + bytes(range(100))
        m.receive(rx)
        assert m.call('test_read') == 0  # Duplicate packet number.
        corrupt = bytearray(ccmp(header(0x4208, third=PEER), payload, ptk[32:], 2)); corrupt[-1] ^= 1
        m.receive(corrupt)
        assert m.call('test_read') == 0
        m.receive(ccmp(header(0x4208, third=PEER), payload, ptk[32:], 2))
        assert m.call('test_read') == 114  # Failed MIC did not consume PN.
        m.receive(header(0x208, third=PEER) + payload)
        assert m.call('test_read') == 0  # Cleartext data never enters IP.
        ethernet = PEER + MAC + b'\x08\x00' + bytes(range(100))
        m.put('test_packet', ethernet)
        assert m.call('test_send', len(ethernet)) == len(ethernet)
        pn, plain = plaintext(m.tx(), ptk[32:])
        assert pn == 1 and plain == payload
        m.call('test_done', 0)
        group = bytes.fromhex('ffffffffffff')
        m.receive(ccmp(header(0x4208, dst=group, third=PEER), payload, gtk, 1, 1))
        assert m.call('test_read') == 114
        assert m.call('test_stop') == 1
        m.call('test_pump')
        assert m.call('test_init') == 1 and m.call('test_stop') == 1
        cases += 12
    for badmic, failed in ((True, False), (False, True)):
        m = Machine(elf); associate(m); handshake(m, badmic=badmic, failed_tx=failed)
        m.advance(15000001)
        assert m.call('test_link') == 0 and m.get('test_disconnected') == 1
        assert m.call('test_stop') == 1
        cases += 2
    m = Machine(elf)
    assert m.call('test_init') == 1 and m.call('test_connect') == 1
    m.advance(300001); m.call('test_pump')
    assert m.get('test_disconnected') == 1 and m.get('test_reason') == 201
    assert m.call('test_stop') == 1
    cases += 1
    m = Machine(elf)
    associate(m, retry=True)
    handshake(m)
    assert m.call('test_link') and m.get('test_connected') == 1
    assert m.call('test_stop') == 1
    cases += 1
    print('Authentication/association frames without ACK sent again with the Retry bit PASS')
    retry_check(elf)
    queue_check(elf)
    rate_check(elf)
    ht_check(elf)
    ba_check(elf)
    scan_check(elf)
    m = Machine(elf)
    associate(m, True, True)
    handshake(m, True, sha256=True)
    assert m.call('test_stop') == 1
    print('WPA2-PSK-SHA256/PMF association and key installation PASS')
    management_check(elf)
    rekey_check(elf)
    hardware_key_check(elf)
    ip_check(elf)
    ip_check(elf, ip_start=True)
    ip_check(elf, ht=True)
    dhcp_silence_check(elf)
    rx_diagnostics_check(elf)
    print(f'{cases} native association/WPA/CCMP/Ethernet/cleanup checks PASS; hardware NOT RUN')


def retry_check(elf):
    m = Machine(elf)
    associate(m)
    ptk, _ = handshake(m)
    key = ptk[32:]
    ethernet = PEER + MAC + b'\x08\0' + bytes(range(80))
    payload = b'\xaa\xaa\x03\0\0\0\x08\0' + bytes(range(80))

    def send(pn):
        m.put('test_packet', ethernet)
        assert m.call('test_send', len(ethernet)) == len(ethernet)
        assert m.tx()[1] & 8 == 0
        assert plaintext(m.tx(), key) == (pn, payload)

    # Each failure that the vendor sends again: same packet number and sequence
    # number, Retry bit set, until the frame is acknowledged.
    send(1)
    for result in (TX_NO_ACK, TX_COLLISION, 1 << 12, 2 << 12, 0x4001, 3 << 12):
        assert plaintext(resent(m, result), key) == (1, payload)
    m.call('test_done', 0)
    send(2)
    m.call('test_done', 0)
    # Seven transmissions, then the frame is dropped and the next one starts.
    send(3)
    m.put('test_packet', ethernet)
    assert m.call('test_send', len(ethernet)) == len(ethernet)
    for _ in range(TX_ATTEMPTS - 1):
        assert plaintext(resent(m, TX_NO_ACK), key) == (3, payload)
    before = m.get('test_tx_count')
    m.call('test_tx_result', TX_NO_ACK)
    assert m.get('test_tx_count') == before + 1 and m.tx()[1] & 8 == 0
    assert plaintext(m.tx(), key) == (4, payload)
    m.call('test_done', 0)
    # Not sent again: lifetime expiry and key not found.
    for result, pn in ((TX_LIFETIME, 5), (TX_KEY_ERROR, 6)):
        send(pn)
        before = m.get('test_tx_count')
        m.call('test_tx_result', result)
        assert m.get('test_tx_count') == before
    assert m.call('test_link') == 1
    # A new pairwise key between two transmissions: the frame is sent again
    # with the Retry bit under a packet number of the new key.
    send(7)
    replacement = bytes(range(0xc0, 0xd0))
    m.put('test_packet', replacement)
    assert m.call('test_key', 1, 0) == 0
    first = m.tx()
    before = m.get('test_tx_count')
    m.call('test_tx_result', TX_NO_ACK)
    assert m.get('test_tx_count') == before + 1 and not m.get('test_key_pending')
    again = m.tx()
    assert again[1] == first[1] | 8 and again[22:24] == first[22:24]
    assert plaintext(again, replacement) == (1, payload)
    m.call('test_done', 0)
    m.put('test_packet', ethernet)
    assert m.call('test_send', len(ethernet)) == len(ethernet)
    assert plaintext(m.tx(), replacement) == (2, payload)
    m.call('test_done', 0)
    assert m.call('test_stop') == 1
    print('Frames without ACK sent again: same PN and sequence, Retry bit, 7 transmissions, '
          'no resend after lifetime or key error, new PN after a PTK change PASS')


def scan_check(elf):
    # 30 access points on channel 1, the 24 weakest heard first: the list of
    # 24 keeps the strongest. A beacon heard again updates its entry.
    m = Machine(elf)
    assert m.call('test_init') == 1 and m.call('test_scan') == 1
    rssi = list(range(-90, -66)) + list(range(-66, -60))
    for n, level in enumerate(rssi):
        bssid = bytes([2, 0, 0, 0, 1, n])
        frame = bytearray(beacon())
        frame[10:16] = bssid
        frame[16:22] = bssid
        m.put('test_rx_rssi', struct.pack('<i', level))
        m.receive(bytes(frame))
        if n == 0:
            m.put('test_rx_rssi', struct.pack('<i', -89))
            m.receive(bytes(frame))
    for _ in range(11):
        m.advance(300001)
    assert m.get('test_scan_done') == 1
    count = m.call('test_scan_results')
    assert count == 24, count
    kept = sorted(struct.unpack('<24b', m.read('test_scan_rssi', 24)))
    assert kept == sorted(rssi)[-24:], kept
    names = {m.read('test_scan_bssid', 24 * 6)[i * 6 + 5] for i in range(24)}
    assert names == set(range(6, 30)), sorted(names)
    assert m.call('test_stop') == 1
    print('Scan list of 24 keeps the strongest access points PASS')


def rate_check(elf):
    ethernet = PEER + MAC + b'\x08\0' + bytes(range(80))

    def send(m, rate):
        m.put('test_packet', ethernet)
        assert m.call('test_send', len(ethernet)) == len(ethernet)
        assert m.tx()[0] == 8 and m.get('test_tx_rate') == rate, (hex(m.get('test_tx_rate')), hex(rate))

    def run(m, rate, count):
        for _ in range(count):
            send(m, rate)
            m.call('test_done', 0)

    # 802.11b AP: data at 11 Mbps with the short preamble, EAPOL and
    # management at 1 Mbps. Without the short preamble capability, or with
    # ERP Barker_Preamble_Mode, the long preamble.
    m = Machine(elf)
    associate(m)
    handshake(m)
    send(m, R11S)
    m.call('test_done', 0)
    assert m.call('test_stop') == 1
    for cap, erp in ((CAP & ~0x20, None), (CAP, 4)):
        m = Machine(elf)
        associate(m, erp=erp, cap=cap)
        handshake(m)
        send(m, R11)
        m.call('test_done', 0)
        assert m.call('test_stop') == 1
    # 802.11g AP: start at 12 Mbps. Ten frames acknowledged at once raise the
    # rate; a raised rate not acknowledged at once goes back and the next raise
    # needs twenty frames. Two frames in a row without ACK lower the rate.
    m = Machine(elf)
    associate(m, rates=RATES_G)
    handshake(m)
    assert m.get('test_tx_rate') == R1  # Message 4.
    run(m, R12, 10)
    send(m, R18)
    m.call('test_tx_result', TX_NO_ACK)
    assert m.get('test_tx_rate') == R12  # Second transmission at the old rate.
    m.call('test_done', 0)
    run(m, R12, 19)
    send(m, R12)
    m.call('test_done', 0)
    # The raised rate held: the next raise still needs twenty frames.
    run(m, R18, 20)
    run(m, R24, 1)
    for _ in range(2):
        send(m, R24)
        m.call('test_tx_result', TX_NO_ACK)
        m.call('test_done', 0)
    send(m, R18)
    m.call('test_done', 0)
    # A collision tells nothing about the rate.
    for _ in range(3):
        send(m, R18)
        m.call('test_tx_result', TX_COLLISION)
        m.call('test_done', 0)
    send(m, R18)
    # Transmissions of one frame: two at the rate, two below, then 1 Mbps.
    # The contention window is 15 slots, doubled for each transmission after
    # the first, up to 1023.
    seen = [m.get('test_tx_rate')]
    backoff = [m.get('test_tx_backoff')]
    for _ in range(TX_ATTEMPTS - 1):
        m.call('test_tx_result', TX_NO_ACK)
        seen.append(m.get('test_tx_rate'))
        backoff.append(m.get('test_tx_backoff'))
    assert seen == [R18, R18, R12, R12, R1, R1, R1], [hex(x) for x in seen]
    assert all(b < min(16 << n, 1024) for n, b in enumerate(backoff)), backoff
    assert max(backoff[4:]) >= 16, backoff  # The window grew.
    m.call('test_tx_result', TX_NO_ACK)
    # First transmissions: drawn from 0 to 15 slots.
    first = []
    for _ in range(32):
        m.put('test_packet', ethernet)
        assert m.call('test_send', len(ethernet)) == len(ethernet)
        first.append(m.get('test_tx_backoff'))
        m.call('test_done', 0)
    assert max(first) < 16 and len(set(first)) >= 6, first
    assert m.call('test_stop') == 1
    # ERP protection: OFDM stops at once and starts again when it ends.
    # Barker_Preamble_Mode follows the beacons too.
    m = Machine(elf)
    associate(m, rates=RATES_G, erp=2)
    handshake(m)
    run(m, R11S, 10)
    m.receive(beacon(rates=RATES_G, erp=0))
    run(m, R11S, 10)
    run(m, R12, 1)
    m.receive(beacon(rates=RATES_G, erp=6))
    run(m, R11, 1)
    m.receive(beacon(rates=RATES_G, erp=2))
    run(m, R11S, 1)
    assert m.call('test_stop') == 1
    print('Rates: management and EAPOL at the lowest basic rate, data from 12 Mbps or the best below, '
          'AARF up/down, fallback per transmission, duration per rate, ERP protection, short preamble, '
          'backoff from a doubling window PASS')


def ht_check(elf):
    ethernet = PEER + MAC + b'\x08\0' + bytes(range(80))
    payload = b'\xaa\xaa\x03\0\0\0\x08\0' + bytes(range(80))
    msdu = b'\xaa\xaa\x03\0\0\0\x08\0' + bytes(range(100))

    def send(m, rate, fc=0x88):
        m.put('test_packet', ethernet)
        assert m.call('test_send', len(ethernet)) == len(ethernet)
        assert m.tx()[0] == fc and m.get('test_tx_rate') == rate, (m.tx()[:2].hex(), hex(m.get('test_tx_rate')))

    def run(m, rate, count):
        for _ in range(count):
            send(m, rate)
            m.call('test_done', 0)

    def subframe(da, sa, data, last=False):
        sub = da + sa + struct.pack('>H', len(data)) + data
        return sub if last else sub + bytes((-len(sub)) & 3)

    # HT and WMM: data as QoS data, TID 0, from MCS 1, up one step after ten
    # frames; two transmissions at the rate, two below, then 1 Mbps. The AP
    # receives the short guard interval: the MCS use it. EAPOL and management
    # stay at the lowest basic rate.
    m = Machine(elf)
    associate(m, rates=RATES_G, ht=True)
    ptk, gtk = handshake(m, qos=True)
    key = ptk[32:]
    assert m.get('test_tx_rate') == R1  # Message 4.
    assert struct.unpack('<H', m.tx()[22:24])[0] >> 4 == 1  # QoS sequence: M2 0, M4 1.
    # WMM channel access of the AP: data frames (EAPOL too) AC_BE, AIFSN 3,
    # CW 15 to 1023
    assert m.get('test_tx_aifsn') == 3 and m.get('test_tx_backoff') < 16
    send(m, S1)
    assert m.tx()[1] == 0x41 and m.tx()[24:26] == b'\0\0'
    assert struct.unpack('<H', m.tx()[22:24])[0] >> 4 == 2
    assert plaintext(m.tx(), key) == (1, payload)
    m.call('test_done', 0)
    run(m, S1, 9)
    run(m, S2, 1)  # The raised rate held.
    send(m, S2)
    seen = [m.get('test_tx_rate')]
    for _ in range(TX_ATTEMPTS - 1):
        m.call('test_tx_result', TX_NO_ACK)
        seen.append(m.get('test_tx_rate'))
    assert seen == [S2, S2, S1, S1, R1, R1, R1], [hex(x) for x in seen]
    m.call('test_tx_result', TX_NO_ACK)
    # QoS data from the AP, single and A-MSDU. An A-MSDU subframe for another
    # station is dropped; a frame whose first destination is an LLC header is
    # an MSDU taken for an A-MSDU and is dropped whole.
    pn = 1
    m.receive(ccmp(header(0x4288, third=PEER) + b'\x05\0', payload, key, pn))
    assert m.call('test_read') == len(ethernet)
    peer2 = bytes.fromhex('020000000004')
    other = bytes.fromhex('020000000099')
    body = subframe(MAC, PEER, msdu) + subframe(other, PEER, msdu) + subframe(MAC, peer2, msdu[:50], True)
    pn += 1
    m.receive(ccmp(header(0x4288, third=AP) + b'\x80\0', body, key, pn))
    assert m.call('test_read') == 114 and m.read('test_rx_frame', 114) == MAC + PEER + b'\x08\0' + bytes(range(100))
    assert m.call('test_read') == 56 and m.read('test_rx_frame', 56) == MAC + peer2 + b'\x08\0' + bytes(range(42))
    assert m.call('test_read') == 0
    # An MSDU built so that, read as an A-MSDU, a later subframe is for this
    # station: its first destination is the LLC header.
    first = b'\xaa\xaa\x03\0\0\0\x08\0\x45\0\0\0' + struct.pack('>H', 10) + bytes(10)
    pn += 1
    m.receive(ccmp(header(0x4288, third=AP) + b'\x80\0', first + subframe(MAC, PEER, msdu, True), key, pn))
    assert m.call('test_read') == 0
    # Group A-MSDU, GTK
    m.receive(ccmp(header(0x4288, dst=bytes([255]) * 6, third=AP) + b'\x80\0',
                   subframe(bytes([255]) * 6, PEER, msdu, True), gtk, 1, 1))
    assert m.call('test_read') == 114
    # ADDBA request, immediate block ack, TID 0, buffer size 64, timeout
    # 5000 TU, starting sequence number 1: accepted with buffer size 6, no
    # A-MSDU and no timeout. The MAC takes the agreement for the AP.
    # Management keeps its own sequence numbers.
    m.receive(header(0xd0) + bytes([3, 0, 9, 0x02, 0x10, 0x88, 0x13, 0x10, 0]))
    assert m.tx()[0] == 0xd0 and m.tx()[24:] == bytes([3, 1, 9, 0, 0, 0x82, 0x01, 0, 0]), m.tx()[24:].hex()
    assert struct.unpack('<H', m.tx()[22:24])[0] >> 4 == 2  # Authentication 0, association 1.
    assert m.get('test_tx_rate') == R1
    assert m.get('test_ba_mask') == 1 and m.get('test_ba_tid') == 0 and m.get('test_ba_ssn') == 1
    assert m.read('test_ba_peer', 6) == AP
    # Management frames take AC_VO: AIFSN 2, CW 3 to 7
    backoff = [m.get('test_tx_backoff')]
    for _ in range(TX_ATTEMPTS - 1):
        assert m.get('test_tx_aifsn') == 2
        m.call('test_tx_result', TX_NO_ACK)
        backoff.append(m.get('test_tx_backoff'))
    assert all(b < min(4 << n, 8) for n, b in enumerate(backoff)), backoff
    m.call('test_tx_result', TX_NO_ACK)
    first = []
    for token in range(24):
        m.receive(header(0xd0) + bytes([3, 0, token, 0x02, 0x10, 0, 0, 0x10, 0]))
        assert m.tx()[26] == token and m.get('test_tx_aifsn') == 2
        first.append(m.get('test_tx_backoff'))
        m.call('test_done', 0)
    assert set(first) == {0, 1, 2, 3}, first
    # ERP protection: CCK only
    m.receive(beacon(rates=RATES_G, erp=2, ht=True))
    run(m, R11S, 1)
    m.receive(beacon(rates=RATES_G, erp=0, ht=True))
    run(m, R11S, 10)
    run(m, S1, 1)
    # New WMM parameters in a beacon: AC_BE AIFSN 7, CW 31; AC_VO AIFSN 1,
    # which a station may not use: 2.
    wmm = bytearray(AP_WMM)
    wmm[10:12] = bytes([0x07, 0x55])
    wmm[22:24] = bytes([0x61, 0x32])
    m.receive(beacon(rates=RATES_G, ht=True, wmm=False) + bytes(wmm))
    first = []
    for _ in range(32):
        m.put('test_packet', ethernet)
        assert m.call('test_send', len(ethernet)) == len(ethernet)
        assert m.tx()[0] == 0x88 and m.get('test_tx_aifsn') == 7
        first.append(m.get('test_tx_backoff'))
        m.call('test_done', 0)
    assert max(first) < 32 and max(first) >= 16, first
    m.receive(header(0xd0) + bytes([3, 0, 10, 0x02, 0x10, 0, 0, 0x10, 0]))
    assert m.tx()[0] == 0xd0 and m.get('test_tx_aifsn') == 2
    m.call('test_done', 0)
    assert m.call('test_stop') == 1
    # PMF: the ADDBA request must be protected, and so is the response.
    m = Machine(elf)
    associate(m, True, rates=RATES_G, ht=True)
    before = m.get('test_tx_count')
    m.receive(header(0xd0) + bytes([3, 0, 9, 0x02, 0x10, 0, 0, 0x10, 0]))  # Before the keys
    assert m.get('test_tx_count') == before
    ptk, _ = handshake(m, True, qos=True)
    before = m.get('test_tx_count')
    m.receive(header(0xd0) + bytes([3, 0, 9, 0x02, 0x10, 0, 0, 0x10, 0]))
    assert m.get('test_tx_count') == before
    m.receive(ccmp(header(0x40d0), bytes([3, 0, 9, 0x02, 0x10, 0, 0, 0x10, 0]), ptk[32:], 1))
    assert m.tx()[:2] == b'\xd0\x40' and plaintext(m.tx(), ptk[32:])[1] == bytes([3, 1, 9, 0, 0, 0x82, 1, 0, 0])
    m.call('test_done', 0)
    # DELBA must be protected too
    m.receive(header(0xd0) + bytes([3, 2]) + struct.pack('<HH', 0x0800, 37))
    assert m.get('test_ba_mask') == 1
    m.receive(ccmp(header(0x40d0), bytes([3, 2]) + struct.pack('<HH', 0x0800, 37), ptk[32:], 2))
    assert m.get('test_ba_mask') == 0
    assert m.call('test_stop') == 1
    # AP without the short guard interval: MCS with the long one
    m = Machine(elf)
    associate(m, rates=RATES_G, ht=True, ap_ht=AP_HT_LONG)
    handshake(m, qos=True)
    send(m, M1)
    m.call('test_done', 0)
    assert m.call('test_stop') == 1
    # No HT: AP without WMM, or AP that does not take HT. A-MSDU is dropped.
    for wmm, response in ((False, True), (True, False)):
        m = Machine(elf)
        associate(m, rates=RATES_G, ht=True, wmm=wmm, ht_response=response)
        ptk, _ = handshake(m)
        m.receive(beacon(rates=RATES_G, ht=True, wmm=wmm))
        send(m, R12, 0x08)
        assert m.get('test_tx_aifsn') == 2  # DCF
        m.call('test_done', 0)
        m.receive(ccmp(header(0x4288, third=AP) + b'\x80\0', subframe(MAC, PEER, msdu, True), ptk[32:], 1))
        assert m.call('test_read') == 0
        m.receive(ccmp(header(0x4288, third=PEER) + b'\0\0', payload, ptk[32:], 2))
        assert m.call('test_read') == len(ethernet)
        # No block ack without HT
        m.receive(header(0xd0) + bytes([3, 0, 9, 0x02, 0x10, 0, 0, 0x10, 0]))
        assert m.tx()[24:] == bytes([3, 1, 9, 37, 0, 0x02, 0x10, 0, 0]) and m.get('test_ba_mask') == 0
        m.call('test_done', 0)
        assert m.call('test_stop') == 1
    print('HT and WMM: association elements, QoS data TID 0, MCS rates and short guard interval, '
          'WMM channel access, A-MSDU receive, ADDBA and DELBA, ERP protection, legacy when the AP '
          'has no WMM or does not take HT PASS')


def queue_check(elf):
    # Eight frames wait to be sent, the one being sent included; data frames
    # leave the last one for EAPOL. They go out in order.
    m = Machine(elf)
    associate(m)
    ptk, _ = handshake(m)
    accepted = []
    for n in range(8):
        ethernet = PEER + MAC + b'\x08\0' + bytes([n]) * 60
        m.put('test_packet', ethernet)
        accepted.append(m.call('test_send', len(ethernet)))
    assert accepted == [74] * 7 + [0], accepted
    for n in range(7):
        assert plaintext(m.tx(), ptk[32:])[1] == b'\xaa\xaa\x03\0\0\0\x08\0' + bytes([n]) * 60, n
        m.call('test_done', 0)
    assert not m.get('test_disconnected')
    assert m.call('test_stop') == 1
    print('Transmit queue: seven data frames waiting, sent in order PASS')


def ba_check(elf):
    llc = b'\xaa\xaa\x03\0\0\0\x08\0'
    key = None

    def qos(seq, pn, tid=0, k=None, amsdu=False):
        # QoS data from PEER through the AP, payload byte = sequence number
        if amsdu:
            sub = MAC + PEER + struct.pack('>H', 28) + llc + bytes([seq & 255]) * 20
            return ccmp(header(0x4288, third=AP, seq=seq) + bytes([tid | 0x80, 0]), sub, k or key, pn)
        return ccmp(header(0x4288, third=PEER, seq=seq) + bytes([tid, 0]), llc + bytes([seq & 255]) * 20, k or key, pn)

    def got():
        frames = []
        while True:
            n = m.call('test_read')
            if not n: return frames
            data = m.read('test_rx_frame', n)
            assert n == 34 and data[:14] == MAC + PEER + b'\x08\0', data.hex()
            frames.append(data[14])

    def addba(tid, ssn, token=1, size=64, policy=2):
        m.receive(header(0xd0) + bytes([3, 0, token]) + struct.pack('<HHH', policy | tid << 2 | size << 6, 0, ssn << 4))
        response = m.tx()[24:]
        m.call('test_done', 0)
        return response

    def bar(tid, ssn, control=4):
        m.receive(struct.pack('<HH', 0x0084, 0) + MAC + AP + struct.pack('<HH', control | tid << 12, ssn << 4))

    m = Machine(elf)
    associate(m, rates=RATES_G, ht=True)
    ptk, _ = handshake(m, qos=True)
    key = ptk[32:]
    log = m.get('test_log_len')
    assert addba(0, 100) == bytes([3, 1, 1, 0, 0, 0x82, 0x01, 0, 0])
    assert m.get('test_ba_mask') == 1 and m.get('test_ba_ssn') == 100
    assert b'Wi-Fi block ack: TID 0, buffer size 6\r\n' in m.read('test_log_text', m.get('test_log_len'))[log:]
    # Immediate block ack only
    assert addba(7, 0, token=9, policy=0)[3] == 37 and m.get('test_ba_mask') == 1
    # In order, out of order, sent again
    m.receive(qos(100, 1)); assert got() == [100]
    m.receive(qos(102, 3)); assert got() == []
    m.receive(qos(101, 2)); assert got() == [101, 102]
    m.receive(qos(102, 3)); assert got() == []
    m.receive(qos(104, 5)); m.receive(qos(104, 5)); assert got() == []
    m.receive(qos(103, 4)); assert got() == [103, 104]
    # Nothing kept: nothing to wait for
    m.advance(150000)
    m.receive(qos(105, 6)); assert got() == [105]
    # Past the window (6): it moves to end with 113; 106 and 107 are given up
    m.receive(qos(113, 14)); assert got() == []
    for seq in range(108, 113):
        m.receive(qos(seq, seq - 99))
    assert got() == [108, 109, 110, 111, 112, 113]
    m.receive(qos(106, 7)); assert got() == []
    # Five frames kept, then the missing one: six frames for IP at once
    for seq in range(115, 120):
        m.receive(qos(seq, seq - 99))
    assert got() == []
    m.receive(qos(114, 15)); assert got() == list(range(114, 120))
    # A missing frame is waited for 100 ms
    m.receive(qos(121, 22))
    m.advance(99000); assert got() == []
    m.advance(2000); assert got() == [121]
    # An old frame is dropped and leaves the window as it is
    m.receive(qos(120, 21)); assert got() == []
    m.receive(qos(122, 23)); assert got() == [122]
    # The wait starts again when the window moves with frames still kept
    m.receive(qos(124, 25)); m.receive(qos(126, 27))
    m.advance(60000)
    m.receive(qos(123, 24)); assert got() == [123, 124]
    m.advance(50000); assert got() == []
    m.advance(51000); assert got() == [126]
    # Block ack request: the frames before its starting sequence number are
    # not sent again. Multi-TID and other TIDs are not taken.
    m.receive(qos(128, 29)); assert got() == []
    bar(0, 128, control=6); bar(5, 128); assert got() == []
    bar(0, 128); assert got() == [128]
    bar(0, 100); assert got() == []  # Behind the window
    # Replay check in sequence order: a later frame with an earlier packet
    # number is dropped. A frame whose packet number is already used is
    # dropped before the window, which it does not move.
    m.receive(qos(130, 40)); m.receive(qos(129, 41)); assert got() == [129]
    m.receive(qos(131, 30)); assert got() == []
    m.receive(qos(131, 42)); assert got() == [131]
    # A-MSDU in the window
    m.receive(qos(133, 44, amsdu=True)); m.receive(qos(132, 43)); assert got() == [132, 133]
    # TIDs without an agreement and group frames are not ordered
    m.receive(qos(10, 44, tid=5)); m.receive(qos(9, 45, tid=5)); assert got() == [10, 9]
    # Second agreement (TID 5); a third TID is refused; a new request for TID
    # 0 gives IP its kept frames, then starts again from its sequence number.
    assert addba(5, 20, token=2, size=4) == bytes([3, 1, 2, 0, 0, 0x16, 0x01, 0, 0])
    assert m.get('test_ba_mask') == 3
    assert addba(6, 0, token=3) == bytes([3, 1, 3, 37, 0]) + struct.pack('<HHH', 2 | 6 << 2 | 64 << 6, 0, 0)[:4]
    m.receive(qos(135, 46)); assert got() == []
    starts = m.get('test_ba_starts')
    assert addba(0, 300, token=5) == bytes([3, 1, 5, 0, 0, 0x82, 0x01, 0, 0])
    assert got() == [135] and m.get('test_ba_starts') == starts + 1 and m.get('test_ba_ssn') == 300
    m.receive(qos(301, 48)); assert got() == []
    # DELBA of the AP as initiator: kept frames go to IP, the agreement ends.
    # One for an agreement of the station (initiator 0) is not for this one.
    m.receive(header(0xd0) + bytes([3, 2]) + struct.pack('<HH', 0x0000, 37))
    assert m.get('test_ba_mask') == 3
    log = m.get('test_log_len')
    m.receive(header(0xd0) + bytes([3, 2]) + struct.pack('<HH', 0x0800, 37))
    assert got() == [45] and m.get('test_ba_mask') == 2
    assert b'Wi-Fi block ack ended: TID 0\r\n' in m.read('test_log_text', m.get('test_log_len'))[log:]
    # A new pairwise key: frames kept with the old one give nothing
    m.receive(qos(22, 50, tid=5)); assert got() == []
    newkey = bytes(range(0x40, 0x50))
    m.put('test_packet', newkey)
    assert m.call('test_key', 1, 0) == 0
    m.call('test_pump')
    m.receive(qos(20, 1, tid=5, k=newkey)); assert got() == [20]
    m.receive(qos(21, 2, tid=5, k=newkey)); assert got() == [21]
    m.receive(qos(23, 3, tid=5, k=newkey)); assert got() == [23]
    # An old sequence number with an unused packet number: dropped by the
    # window, which stays
    m.receive(qos(10, 4, tid=5, k=newkey)); assert got() == []
    m.receive(qos(24, 5, tid=5, k=newkey)); assert got() == [24]
    # Leaving the AP ends the agreements
    assert m.call('test_stop') == 1
    assert m.get('test_ba_mask') == 0
    # The MAC refuses the agreement: the request is refused
    m = Machine(elf)
    associate(m, rates=RATES_G, ht=True)
    ptk, _ = handshake(m, qos=True)
    m.put('test_ba_fail', struct.pack('<I', 1))
    assert addba(0, 0)[3] == 37 and m.get('test_ba_mask') == 0
    assert m.call('test_stop') == 1
    print('Block ack: ADDBA, receive window order, duplicates, window move, 100 ms wait, block ack request, '
          'replay check in order, A-MSDU, two agreements, new request, DELBA, new pairwise key, '
          'agreements ended on leaving PASS')


def rx_diagnostics_check(elf):
    m = Machine(elf)
    associate(m)
    ptk, _ = handshake(m)
    payload = b'\xaa\xaa\x03\0\0\0\x08\x00' + bytes(range(100))
    valid = ccmp(header(0x4208, third=PEER), payload, ptk[32:], 1)
    # A frame discarded before CCMP must not consume the valid packet's
    # sequence number.
    for position, mask in ((1, 0x80), (4, 2), (10, 2), (0, 0x40)):
        frame = bytearray(valid[:24])
        frame[position] ^= mask
        m.receive(ccmp(bytes(frame), payload, ptk[32:], 1))
        assert m.call('test_read') == 0
    m.receive(valid)
    assert m.call('test_read') == 114
    assert m.read('test_rx_frame', 114) == MAC + PEER + b'\x08\x00' + bytes(range(100))
    assert m.call('test_stop') == 1
    print('Early RX discards leave the valid packet accepted PASS')


def hardware_key_check(elf):
    m = Machine(elf)
    associate(m)
    ptk, gtk = handshake(m)
    assert m.get('test_key_mask') == 0x12 and m.get('test_key_installs') == 2
    assert m.read('test_keys', 80)[64:] == ptk[32:]
    assert m.read('test_keys', 80)[16:32] == gtk
    ethernet = PEER + MAC + b'\x08\0' + bytes(range(80))
    payload = b'\xaa\xaa\x03\0\0\0\x08\0' + bytes(range(80))
    m.put('test_packet', ethernet)
    assert m.call('test_send', len(ethernet)) == len(ethernet)
    assert plaintext(m.tx(), ptk[32:]) == (1, payload)
    m.put('test_packet', ptk[32:])
    assert m.call('test_key', 1, 0) == 0
    assert not m.get('test_key_pending') and m.get('test_key_installs') == 2
    # Queued frames have no PN yet. A replacement PTK must encrypt them
    # under its own fresh PN only after the old-key TX completion.
    m.put('test_packet', ethernet)
    assert m.call('test_send', len(ethernet)) == len(ethernet)
    replacement = bytes(range(0xc0, 0xd0))
    m.put('test_packet', replacement)
    assert m.call('test_key', 1, 0) == 0
    m.call('test_pump')
    assert m.get('test_key_pending') == 16
    assert plaintext(m.tx(), ptk[32:]) == (1, payload)
    m.call('test_done', 0)
    assert not m.get('test_key_pending') and m.get('test_key_installs') == 3
    assert plaintext(m.tx(), replacement) == (1, payload)
    m.call('test_done', 0)
    m.put('test_packet', replacement)
    assert m.call('test_key', 1, 0) == 0
    m.put('test_packet', ethernet)
    assert m.call('test_send', len(ethernet)) == len(ethernet)
    assert plaintext(m.tx(), replacement) == (2, payload)
    m.call('test_done', 0)
    # A successful-looking DMA buffer without MAC authentication or without
    # interface0 match must not consume the receive PN or deliver plaintext.
    encrypted = ccmp(header(0x4208, third=PEER), payload, replacement, 1)
    good = m.rx_plain(encrypted)
    for field in ('test_rx_ccmp', 'test_rx_match'):
        m.rx_plain(encrypted)
        m.put(field, struct.pack('<I', 0))
        m.put('test_packet', good)
        m.call('test_receive', len(good))
        assert not m.call('test_read')
    m.receive(encrypted)
    assert m.call('test_read') == len(ethernet)
    # QoS receive PN spaces are independent; duplicates within one TID fail.
    for tid in (1, 7, 15):
        qos = header(0x4288, third=PEER) + bytes([tid, 0])
        packet = ccmp(qos, payload, replacement, 1)
        m.receive(packet)
        assert m.call('test_read') == len(ethernet)
        m.receive(packet)
        assert not m.call('test_read')
    assert m.call('test_stop') == 1
    assert m.get('test_key_mask') == m.get('test_key_pending') == 0
    assert m.read('test_keys', 80) == bytes(80)
    assert m.read('test_newkeys', 80) == bytes(80)
    print('Hardware key handoff, queued-TX rekey PNs, identical PTK reinstall, RX trust/TIDs and key cleanup PASS')


class IpPeer:
    def __init__(self, m, ptk, gtk):
        import wifi_protocol_peer as ip
        ip.MAC = MAC
        ip.PEER_MAC = PEER
        self.peer = ip.Peer()
        self.m = m
        self.key = ptk[32:]
        self.gtk = gtk
        self.pn = 0
        m.cpu.hook_add(UC_HOOK_CODE, self.tx, begin=m.symbols['test_radio_tx_hook'], end=m.symbols['test_radio_tx_hook'])
        # The radio fixture already executed during association. Invalidate
        # Unicorn translations so the new code hook also sees later TX.
        m.cpu.ctl_flush_tb()

    def tx(self, cpu, address, size, data):
        frame = self.m.tx()
        if frame[0] not in (0x08, 0x88): return
        pn, body = plaintext(frame, self.key)
        assert body[:6] == bytes.fromhex('aaaa03000000')
        reply = self.peer.reply(frame[16:22] + MAC + body[6:])
        if reply:
            self.pn += 1
            group = bool(reply[0] & 1)
            rx = ccmp(header(0x4208, reply[:6], reply[6:12]),
                      bytes.fromhex('aaaa03000000') + reply[12:],
                      self.gtk if group else self.key, self.pn, 1 if group else 0)
            assert self.m.get('test_radio_len') == 0
            self.m.put('test_radio_rx', rx)
            self.m.put('test_radio_len', struct.pack('<I', len(rx)))

    def pump(self, ms):
        for _ in range((ms + 9) // 10): self.m.call('test_ip_tick', 10)


def ip_check(elf, ip_start=False, ht=False):
    m = Machine(elf)
    associate(m, ip_start=ip_start, rates=RATES_G if ht else (RATES_B, b''), ht=ht)
    ptk, gtk = handshake(m, qos=ht)
    peer = IpPeer(m, ptk, gtk)
    peer.peer.dhcp_broadcast = not ip_start
    if ip_start:
        # The first DISCOVER may have left while completing the handshake,
        # before this peer was attached. Let normal DHCP retries recover.
        m.put('test_radio_auto', struct.pack('<I', 1))
    else:
        assert m.call('test_ip_start') == 1
    for i in range(1500):
        peer.pump(10)
        if i % 100 == 0:
            m.receive(beacon(rates=RATES_G if ht else (RATES_B, b''), ht=ht))
        if m.call('test_ip_ready'): break
    assert m.call('test_ip_ready') == 1, m.read('test_log_text', m.get('test_log_len')).decode()
    assert m.call('test_ip_address') == 1 and m.read('test_ip_data', 4) == bytes((192, 168, 1, 50))
    assert peer.peer.offers and peer.peer.acks
    assert m.call('test_ip_udp_open') == 1
    for size in (1, 63, 128, 511, 1472):
        data = bytes(i % 256 for i in range(size))
        m.put('test_packet', data)
        assert m.call('test_ip_udp_send', size) == size
        peer.pump(100)
        assert m.call('test_ip_udp_read') == size
        assert m.read('test_ip_data', size) == data
    for dns in (0, 1):
        assert m.call('test_ip_tcp_open', dns) == 1
        data = bytes(range(128))
        m.put('test_packet', data)
        assert m.call('test_ip_tcp_send', len(data)) == len(data)
        peer.pump(100)
        assert m.call('test_ip_tcp_read') == len(data)
        assert m.read('test_ip_data', len(data)) == data
    assert m.call('test_ip_close') == 1
    print(f'Native encrypted path -> lwIP: DHCP, ARP, DNS, 5 UDP and 2 TCP echoes PASS; IP before association={ip_start}, '
          f'broadcast DHCP={peer.peer.dhcp_broadcast}, HT={ht}')


def dhcp_silence_check(elf):
    m = Machine(elf)
    associate(m)
    ptk, gtk = handshake(m)
    peer = IpPeer(m, ptk, gtk)
    peer.peer.dhcp = False
    assert m.call('test_ip_start') == 1
    for _ in range(35):
        m.receive(beacon())
        peer.pump(1000)
    assert not m.call('test_ip_ready') and m.call('test_link')
    assert m.call('test_ip_close') == 1
    print('Silent DHCP server: no address, link stays up PASS')


def management_check(elf):
    from cryptography.hazmat.primitives.cmac import CMAC
    from cryptography.hazmat.primitives.ciphers import algorithms
    m = Machine(elf)
    associate(m, True)
    ptk, gtk = handshake(m, True)
    # An unprotected disconnect cannot tear down a PMF association. Complete
    # the station's encrypted SA Query using the independently built response.
    m.receive(header(0xc0) + b'\x06\0')
    assert m.call('test_link') == 1
    _, request = plaintext(m.tx(), ptk[32:])
    assert request[:2] == b'\x08\0'
    m.call('test_done', 0)
    m.receive(ccmp(header(0x40d0), b'\x08\x01' + request[2:], ptk[32:], 1))
    m.advance(1100000)
    assert m.call('test_link') == 1
    m.receive(ccmp(header(0x40c0), b'\x03\0', ptk[32:], 2))
    assert m.call('test_link') == 0 and m.get('test_reason') == 3
    assert m.call('test_stop') == 1
    # BIP-CMAC group management uses the installed IGTK, not the data GTK.
    m = Machine(elf)
    associate(m, True)
    handshake(m, True)
    frame = header(0xc0, bytes([255]) * 6) + b'\x03\0' + b'\x4c\x10\x04\0' + b'\x01' + bytes(5) + bytes(8)
    mac = CMAC(algorithms.AES(bytes(range(16))))
    mac.update(frame[:2] + frame[4:22] + frame[24:])
    good = frame[:-8] + mac.finalize()[:8]
    bad = bytearray(good); bad[-1] ^= 1
    m.receive(bad)
    assert m.call('test_link') == 1
    m.receive(good)
    assert m.call('test_link') == 0 and m.get('test_reason') == 3
    assert m.call('test_stop') == 1
    print('PMF SA Query, pairwise CCMP management and group BIP-CMAC PASS')


def rekey_check(elf):
    m = Machine(elf)
    associate(m)
    ptk, gtk = handshake(m)
    llc = bytes.fromhex('aaaa03000000888e')
    newkey = bytes(range(0xb0, 0xc0))
    data = bytes.fromhex('dd16000fac010200') + newkey
    msg = packet(0x1382, 3, bytes(32), aes_key_wrap(ptk[16:32], data), ptk[:16])
    m.receive(ccmp(header(0x4208), llc + msg, ptk[32:], 1))
    _, reply = plaintext(m.tx(), ptk[32:])
    assert reply[:8] == llc and struct.unpack_from('!H', reply, 13)[0] == 0x302
    m.call('test_done', 0)
    assert m.call('test_link') == 1
    payload = bytes.fromhex('aaaa030000000800') + bytes(range(80))
    group = ccmp(header(0x4208, bytes([255]) * 6, PEER), payload, newkey, 1, 2)
    m.receive(group)
    assert m.call('test_read') == 94
    # A later authenticated group exchange carrying the same key must retain
    # the already-consumed receive packet number.
    msg = packet(0x1382, 4, bytes(32), aes_key_wrap(ptk[16:32], data), ptk[:16])
    m.receive(ccmp(header(0x4208), llc + msg, ptk[32:], 2))
    m.call('test_done', 0)
    m.receive(group)
    assert m.call('test_read') == 0
    m.receive(ccmp(header(0x4208, bytes([255]) * 6, PEER), payload, newkey, 2, 2))
    assert m.call('test_read') == 94
    # Pairwise key renewal: a new handshake under the current key. Messages 2
    # and 4 go out protected; the completion of message 4 reads it from the
    # frame in the transmit queue and installs the new key.
    pmk = hashlib.pbkdf2_hmac('sha1', b'password', b'IEEE', 4096, 32)
    anonce = bytes(range(64, 96))
    m.receive(ccmp(header(0x4208), llc + packet(0x008a, 5, anonce), ptk[32:], 3))
    _, reply = plaintext(m.tx(), ptk[32:])
    assert reply[:8] == llc
    snonce = reply[8 + 17:8 + 49]
    seed = min(MAC, AP) + max(MAC, AP) + min(anonce, snonce) + max(anonce, snonce)
    renewed = b''.join(hmac.digest(pmk, b'Pairwise key expansion\0' + seed + bytes([n]), 'sha1') for n in range(4))[:48]
    m.call('test_done', 0)
    data = rsn() + data
    data += b'\xdd' + bytes((-len(data) - 1) % 8)
    msg = packet(0x13ca, 6, anonce, aes_key_wrap(renewed[16:32], data), renewed[:16])
    m.receive(ccmp(header(0x4208), llc + msg, ptk[32:], 4))
    _, reply = plaintext(m.tx(), ptk[32:])
    assert reply[:8] == llc and struct.unpack('>Q', reply[8 + 9:8 + 17])[0] == 6
    m.call('test_done', 0)
    m.call('test_pump')
    assert m.read('test_keys', 80)[64:80] == renewed[32:] and m.call('test_link') == 1
    m.receive(ccmp(header(0x4208, third=PEER), payload, renewed[32:], 1))
    assert m.call('test_read') == 94
    assert m.call('test_disconnect') == 1
    m.call('test_pump')
    assert m.call('test_link') == 0
    assert m.tx()[0] == 0xc0
    m.call('test_done', 0)
    m.call('test_pump')
    # Reconnect without releasing the radio or initializing the station again.
    assert m.call('test_connect') == 1
    m.receive(beacon())
    m.call('test_done', 0)
    m.advance(300001)
    m.call('test_done', 0)
    m.receive(header(0xb0) + struct.pack('<HHH', 0, 2, 0))
    m.call('test_done', 0)
    m.receive(header(0x10) + struct.pack('<HHH', 0x431, 0, 0xc001))
    handshake(m)
    assert m.get('test_connected') == 2
    assert m.call('test_stop') == 1
    print('Encrypted GTK renewal, repeated key installation, PTK renewal and reconnect PASS')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prefix', default='riscv-none-elf-')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix='wifi-native-') as temporary:
        out = args.output or Path(temporary)
        out.mkdir(parents=True, exist_ok=True)
        for opt in ('-O0', '-Os'):
            print(opt, flush=True)
            check(build(out, args.prefix, opt))


if __name__ == '__main__': main()
