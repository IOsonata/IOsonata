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
# Station counters read with test_frame_stat
STAT = ('refused', 'held', 'wait', 'wait_full', 'long', 'long_full', 'tx_data', 'end')
HOOKS = ('test_init', 'test_connect', 'test_key', 'test_pump', 'test_done', 'test_tx_result', 'test_receive',
         'test_send_now', 'test_complete', 'test_tx_ready', 'test_frame_stat',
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
        # Microseconds added at each reading of the clock, so that a wait on
        # it sees the time move as on the board
        self.tick = 0
        # [readings left, function, arguments]: the MAC interrupt at that
        # reading of the clock, in the middle of the foreground (interrupt)
        self.irq = None
        self.irq_due = None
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
        if address == 0x6000a004:
            # A reading starts with the update request: the time moves, and
            # the interrupt may come
            self.now += self.tick
            if self.irq:
                self.irq[0] -= 1
                if self.irq[0] == 0:
                    self.irq_due, self.irq = (self.irq[1], tuple(self.irq[2:])), None
                    cpu.emu_stop()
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
        pc = self.symbols[name]
        while True:
            self.cpu.emu_start(pc, STOP, count=30000000)
            pc = self.cpu.reg_read(UC_RISCV_REG_PC)
            if pc == STOP or not self.irq_due:
                break
            self.interrupt()
        assert pc == STOP, (name, hex(pc))
        assert self.cpu.reg_read(UC_RISCV_REG_MSTATUS) == before
        assert self.get('test_heap') == 0
        return self.cpu.reg_read(UC_RISCV_REG_A0)

    def interrupt(self):
        # The handler runs on the stack below the foreground, which then goes
        # on where it stopped
        name, args = self.irq_due
        self.irq_due = None
        context = self.cpu.context_save()
        self.cpu.reg_write(UC_RISCV_REG_SP, (self.cpu.reg_read(UC_RISCV_REG_SP) - 1024) & ~15)
        self.cpu.reg_write(UC_RISCV_REG_RA, STOP)
        for reg, value in zip((UC_RISCV_REG_A0, UC_RISCV_REG_A1, UC_RISCV_REG_A2), args): self.cpu.reg_write(reg, value)
        self.cpu.emu_start(self.symbols[name], STOP, count=30000000)
        assert self.cpu.reg_read(UC_RISCV_REG_PC) == STOP, (name, hex(self.cpu.reg_read(UC_RISCV_REG_PC)))
        self.cpu.context_restore(context)

    def stat(self, name): return self.call('test_frame_stat', STAT.index(name))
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
    if erp is not None and erp & 2:
        expected = expected[:-2] + b', AP protection\r\n'
    assert b'Wi-Fi associated: AID=1 ' + expected in text, text
    assert m.call('test_link') == 0


def handshake(m, pmf=False, badmic=False, failed_tx=False, sha256=False, qos=False, m4_done=True):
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
    if not m4_done:
        return ptk, gtk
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
    burst_check(elf)
    eapol_wait_check(elf)
    rate_check(elf)
    ht_check(elf)
    ba_check(elf)
    ampdu_check(elf)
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
    # ERP protection: OFDM frames go after an RTS at the highest DSSS or CCK
    # basic rate, 11 Mbps here, with the short preamble unless
    # Barker_Preamble_Mode asks for the long one. The data rate stays.
    m = Machine(elf)
    associate(m, rates=RATES_G, erp=2)
    assert m.get('test_protect') == 0x100 | R11S
    handshake(m)
    run(m, R12, 1)
    log = m.get('test_log_len')
    m.receive(beacon(rates=RATES_G, erp=0))
    assert m.read('test_log_text', m.get('test_log_len'))[log:] == b'Wi-Fi AP protection off\r\n'
    assert m.get('test_protect') == 0
    run(m, R12, 1)
    m.receive(beacon(rates=RATES_G, erp=6))
    assert m.get('test_protect') == 0x100 | R11
    run(m, R12, 1)
    m.receive(beacon(rates=RATES_G, erp=2))
    assert m.get('test_protect') == 0x100 | R11S
    assert m.call('test_stop') == 1
    # Only 1 Mbps basic: the RTS at 1 Mbps
    m = Machine(elf)
    associate(m, rates=(b'\x82\x04\x0b\x16\x0c\x12\x18\x24', b'\x30\x48\x60\x6c'), erp=2)
    assert m.get('test_protect') == 0x100 | R1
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
    # ERP protection: MCS stay, after an RTS at 11 Mbps
    m.receive(beacon(rates=RATES_G, erp=2, ht=True))
    assert m.get('test_protect') == 0x100 | R11S
    run(m, S2, 1)
    m.receive(beacon(rates=RATES_G, erp=0, ht=True))
    assert m.get('test_protect') == 0
    run(m, S2, 1)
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


def eapol_wait_check(elf):
    # The completion of an EAPOL message comes in the MAC interrupt; the
    # supplicant takes it in the foreground. Until then the message stays at
    # the head of the queue and the transmitter stays held: the fourth message
    # acknowledged authorizes the link only at the next foreground pass.
    m = Machine(elf)
    associate(m)
    handshake(m, m4_done=False)
    assert m.call('test_tx_ready') == 0
    m.call('test_complete', 0)
    assert m.call('test_link') == 0 and m.call('test_tx_ready') == 0
    assert m.get('test_key_pending') == 0
    m.call('test_pump')
    assert m.call('test_link') == 1 and m.call('test_tx_ready') == 1
    assert m.call('test_stop') == 1
    print('EAPOL completion: supplicant result at the next foreground pass, transmitter held until then PASS')


def queue_check(elf):
    # Eight frames wait to be sent, the one being sent included; data frames
    # leave the last one for EAPOL. They go out in order.
    m = Machine(elf)
    associate(m)
    ptk, _ = handshake(m)

    def put(n, call='test_send'):
        ethernet = PEER + MAC + b'\x08\0' + bytes([n]) * 60
        m.put('test_packet', ethernet)
        return m.call(call, len(ethernet))

    def payload():
        return plaintext(m.tx(), ptk[32:])[1]

    def log():
        return m.read('test_log_text', m.get('test_log_len'))

    accepted = [put(n) for n in range(7)]
    assert accepted == [74] * 7, accepted
    # The eighth waits for a block while the first one is in the MAC. None
    # is freed: it is refused after 5 ms.
    m.tick = 100
    start = m.now
    assert put(7) == 0
    assert 5000 <= m.now - start < 6000, m.now - start
    assert [m.stat(s) for s in ('wait', 'wait_full', 'refused')] == [1, 1, 1]
    m.advance(2000001)
    assert b'Wi-Fi queue check: 0 received held, 1 to send waited (1 without room), 1 refused: FAIL\r\n' in log(), log()
    # The completion comes in the MAC interrupt during the wait: the frame
    # takes the block it frees, and the next one goes to the MAC
    m.irq = [3, 'test_complete', 0]
    start = m.now
    assert put(7) == 74
    assert m.irq is None and m.now - start < 1000, m.now - start
    assert [m.stat(s) for s in ('wait', 'wait_full', 'refused')] == [2, 1, 1]
    for n in range(1, 8):
        assert payload() == b'\xaa\xaa\x03\0\0\0\x08\0' + bytes([n]) * 60, n
        m.call('test_done', 0)
    # Nothing in the MAC (the frames wait for keys): a full queue refuses at
    # once, there is no completion to wait for
    m.put('test_key_pending', struct.pack('<I', 16))
    assert [put(n, 'test_send_now') for n in range(10, 17)] == [74] * 7
    start = m.now
    assert put(17, 'test_send_now') == 0 and m.now == start
    assert [m.stat(s) for s in ('wait', 'wait_full', 'refused')] == [2, 1, 2]
    m.put('test_key_pending', struct.pack('<I', 0))
    m.call('test_pump')
    for n in range(10, 17):
        assert payload() == b'\xaa\xaa\x03\0\0\0\x08\0' + bytes([n]) * 60, n
        m.call('test_done', 0)
    assert not m.get('test_disconnected')
    assert m.call('test_stop') == 1
    print('Transmit queue: seven data frames waiting, sent in order; a frame for a full queue waits '
          'up to 5 ms for the MAC interrupt to free a block, takes it when freed, refused without '
          'a wait when nothing is in the MAC PASS')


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
    # Console: five frames to IP, 104 dropped as kept twice, 102 sent again
    # after its release dropped by its packet number
    m.advance(2100000)
    text = m.read('test_log_text', m.get('test_log_len'))
    rx = text[text.rindex(b'Wi-Fi RX: '):]
    assert rx.split(b'\r\n')[0].endswith(b'IP 5 in, 0 out; dropped 0 behind window, 1 twice, 1 old PN'), rx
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


def spacing_bytes(rate, code):
    # Smallest subframe for the minimum MPDU start spacing code at an HT rate
    if not code:
        return 0
    sgi = rate >= 0x1a
    kbps = (6500, 13000, 19500, 26000, 39000, 52000, 58500, 65000)[rate - (0x1a if sgi else 0x10)]
    if sgi:
        kbps = (kbps * 10 + 8) // 9
    return (((125 << code) * kbps + 7999999) // 8000000 + 3) & ~3


def block_ack_duration(rate):
    # SIFS, then the 32-byte block ack at the response rate: OFDM 6, 12 or
    # 24 Mbps (preamble, signal extension) for an HT rate, 1 Mbps for 1 Mbps
    if rate == R1:
        return 10 + 192 + 256
    mcs = rate - (0x1a if rate >= 0x1a else 0x10)
    bits = 24 if mcs == 0 else 48 if mcs < 3 else 96
    return 10 + 20 + 6 + 4 * -(-(256 + 22) // bits)


def ampdu_check(elf):
    m = key = None

    def ethernet(n, size=60):
        return PEER + MAC + b'\x08\0' + bytes([n & 255]) * size

    def send(n, size=60):
        m.put('test_packet', ethernet(n, size))
        assert m.call('test_send', 14 + size) == 14 + size, n

    def seq(frame):
        return struct.unpack('<H', frame[22:24])[0] >> 4

    def payload():
        return plaintext(m.tx(), key)[1][8]

    def fifo():
        return struct.unpack('<II', m.read('test_tx_memory', 8))

    def empty():
        return fifo()[0] == fifo()[1]

    def align(slot=0):
        # Single frames until the head of the queue is at that place of its
        # memory: at 0 an A-MPDU can take the whole queue
        while fifo()[1] % 8 != slot:
            send(0x55)
            m.call('test_done', 0)

    def sends():
        return m.get('test_ampdu_sends')

    def mpdus():
        count = m.get('test_ampdu_count')
        lengths = struct.unpack('<8I', m.read('test_ampdu_len', 32))[:count]
        data = m.read('test_ampdu', sum(lengths))
        out, pos = [], 0
        for n in lengths:
            f = data[pos:pos + n]
            pos += n
            pn, body = plaintext(f, key)
            assert f[0] == 0x88 and f[24:26] == b'\0\0' and body[:8] == b'\xaa\xaa\x03\0\0\0\x08\0'
            assert struct.unpack('<H', f[2:4])[0] == block_ack_duration(m.get('test_tx_rate'))
            out.append((seq(f), pn, body[8], f[1] & 8, len(body)))
        return out

    def block_ack(ssn, *acked):
        bitmap = sum(1 << ((s - ssn) & 0xfff) for s in acked)
        m.put('test_tx_ba_valid', struct.pack('<I', 1))
        m.put('test_tx_ba_ssn', struct.pack('<I', ssn))
        m.put('test_tx_ba_low', struct.pack('<I', bitmap & 0xffffffff))
        m.put('test_tx_ba_high', struct.pack('<I', bitmap >> 32))
        m.call('test_tx_result', 0)

    def all_acked():
        got = mpdus()
        block_ack(got[0][0], *[g[0] for g in got])

    def logged(start):
        return m.read('test_log_text', m.get('test_log_len'))[start:]

    def addba_response(token=1, status=0, size=64, protect=None):
        body = bytes([3, 1, token]) + struct.pack('<HHH', status, 2 | size << 6, 0)
        m.receive(ccmp(header(0x40d0), body, key, protect) if protect else header(0xd0) + body)

    def connect(ht=True, pmf=False):
        nonlocal m, key
        m = Machine(elf)
        associate(m, pmf, rates=RATES_G, ht=ht)
        ptk, _ = handshake(m, pmf, qos=ht)
        key = ptk[32:]

    def start(size=64, pmf=False):
        connect(pmf=pmf)
        # One frame alone: no request. A frame queued behind it: the ADDBA
        # request goes before that frame, from its sequence number.
        send(0)
        assert m.tx()[0] == 0x88 and seq(m.tx()) == 2 and m.get('test_tx_rate') == S1
        send(1)
        send(2)
        m.call('test_done', 0)
        request = plaintext(m.tx(), key)[1] if pmf else m.tx()[24:]
        assert m.tx()[0] == 0xd0 and request == bytes([3, 0, 1, 0x02, 0x02, 0, 0, 0x30, 0]), request.hex()
        assert m.get('test_tx_rate') == R1 and m.get('test_tx_aifsn') == 2
        m.call('test_done', 0)
        assert m.tx()[0] == 0x88 and seq(m.tx()) == 3  # Alone until the response
        log = m.get('test_log_len')
        if pmf:
            addba_response(size=size)  # Unprotected under PMF: not taken
            assert b'A-MPDU' not in logged(log)
            addba_response(size=size, protect=1)
        else:
            addba_response(size=size)
        assert (b'Wi-Fi A-MPDU send: TID 0, buffer size %d\r\n' % min(size, 8)) in logged(log), logged(log)
        m.call('test_done', 0)
        assert seq(m.tx()) == 4  # The only one waiting: alone
        m.call('test_done', 0)
        assert sends() == 0 and empty()

    # Agreement of buffer size 64, 8 taken. Behind a frame being sent, the
    # five frames that wait go in one A-MPDU: QoS data in sequence order,
    # packet numbers in that order, the duration of a block ack at the rate,
    # the spacing of the AP (4 us, code 5) at the rate, AC_BE.
    start()
    log = m.get('test_log_len')
    align()
    send(10)
    for n in range(11, 16):
        send(n)
    first = seq(m.tx()) + 1
    m.call('test_done', 0)
    assert sends() == 1 and m.get('test_ampdu_count') == 5
    got = mpdus()
    assert [g[0] for g in got] == list(range(first, first + 5))
    assert [g[2] for g in got] == list(range(11, 16)) and not any(g[3] for g in got)
    assert all(got[i + 1][1] == got[i][1] + 1 for i in range(4))
    assert m.get('test_ampdu_spacing') == spacing_bytes(m.get('test_tx_rate'), 5)
    assert m.get('test_tx_aifsn') == 3 and m.get('test_tx_backoff') < 16
    block_ack(first, *range(first, first + 5))
    assert empty() and sends() == 1
    # Console: each of the first A-MPDUs with its block ack, then the counters
    assert (b'Wi-Fi A-MPDU 1: 5 MPDUs from %d, block ack %d 000000000000001f\r\n' % (first, first)) in logged(log), logged(log)
    assert b'Wi-Fi TX: ' in logged(0) and b'Wi-Fi TX rate ' in logged(0), logged(0)
    # Part acknowledged: the others again, with the Retry bit, their sequence
    # and packet numbers; the acknowledged ones not again
    align()
    send(20)
    for n in range(21, 25):
        send(n)
    s = seq(m.tx()) + 1
    m.call('test_done', 0)
    got = mpdus()
    assert [g[0] for g in got] == [s, s + 1, s + 2, s + 3]
    block_ack(s, s, s + 2)
    again = mpdus()
    assert sends() == 3
    assert [g[:3] for g in again] == [g[:3] for g in got[1::2]] and all(g[3] for g in again)
    block_ack(s + 1, s + 1, s + 3)
    assert empty()
    assert (b'Wi-Fi A-MPDU 2: 4 MPDUs from %d, block ack %d 0000000000000005\r\n' % (s, s)) in logged(log)
    assert (b'Wi-Fi A-MPDU 3: 2 MPDUs from %d, block ack %d 0000000000000005\r\n' % (s + 1, s + 1)) in logged(log)
    # Not answered: all again with the Retry bit. A block ack for other
    # sequence numbers acknowledges none of them: after two transmissions at
    # the rate, the frames go at the rate below (AARF ladder): in an A-MPDU at
    # MCS 1 below MCS 2, alone at 11 Mbps below MCS 1.
    align()
    send(30)
    for n in range(31, 34):
        send(n)
    s = seq(m.tx()) + 1
    m.call('test_done', 0)
    got = mpdus()
    rate = m.get('test_tx_rate')
    m.call('test_tx_result', TX_NO_ACK)
    assert (b'Wi-Fi A-MPDU 4: 3 MPDUs from %d, no block ack, result %08x\r\n' % (s, TX_NO_ACK)) in logged(log), logged(log)
    again = mpdus()
    assert sends() == 5 and [g[:2] for g in again] == [g[:2] for g in got] and all(g[3] for g in again)
    block_ack(s + 100, s + 100)
    if rate == S2:
        assert sends() == 6 and m.get('test_tx_rate') == S1 and [g[:2] for g in mpdus()] == [g[:2] for g in got]
        all_acked()
    else:
        for n in range(3):
            assert sends() == 5 and seq(m.tx()) == s + n and m.tx()[1] & 8 and m.get('test_tx_rate') == R11S
            m.call('test_done', 0)
    assert empty()
    # Given up after seven transmissions: the AP gets a block ack request
    # from the next sequence number, at the lowest basic rate on AC_BE. It is
    # sent again when not answered.
    align()
    send(40)
    send(41)
    send(42)
    s = seq(m.tx()) + 1
    m.call('test_done', 0)
    block_ack(s, s + 1)  # Only the second one
    for n in range(TX_ATTEMPTS - 1):
        assert m.tx()[0] == 0x88 and seq(m.tx()) == s and payload() == 41
        if n == TX_ATTEMPTS - 2:
            send(43)  # Waits behind: the request starts from it
        m.call('test_tx_result', TX_NO_ACK)
    bar = m.tx()
    assert len(bar) == 20 and bar[:4] == struct.pack('<HH', 0x0084, block_ack_duration(R1)), bar.hex()
    assert bar[4:16] == AP + MAC and bar[16:20] == struct.pack('<HH', 4, (s + 2) << 4), bar.hex()
    assert m.get('test_tx_rate') == R1 and m.get('test_tx_aifsn') == 3 and not m.get('test_tx_ccmp')
    m.call('test_tx_result', TX_NO_ACK)
    assert m.tx() == bar
    m.call('test_done', 0)
    assert seq(m.tx()) == s + 2 and payload() == 43
    m.call('test_done', 0)
    assert empty()
    # Lifetime expired before the A-MPDU went: its MPDUs are given up, and
    # the block ack request starts after them
    align()
    send(45)
    send(46)
    send(47)
    s = seq(m.tx()) + 1
    m.call('test_done', 0)
    assert [g[2] for g in mpdus()] == [46, 47]
    m.call('test_tx_result', TX_LIFETIME)
    assert m.tx()[0] == 0x84 and m.tx()[16:20] == struct.pack('<HH', 4, (s + 2) << 4), m.tx().hex()
    m.call('test_done', 0)
    assert empty()
    # Longest A-MPDU: the vendor limit at the rate, here above MCS 1 after the
    # frames acknowledged (9600 bytes at MCS 2, more above it). With 1500
    # bytes of IP each MPDU takes a subframe of 1560 bytes: the six that wait,
    # 9358 bytes, above the 8000 of the console check. Not answered, it fails
    # the check; the same MPDUs again in a full block ack pass it.
    assert b'Wi-Fi A-MPDU check: 0 over 8000 bytes, 0 with every MPDU in the block ack: not reached\r\n' in logged(0)
    align()
    send(50)
    for n in range(51, 57):
        send(n, 1500)
    m.call('test_done', 0)
    assert m.get('test_tx_rate') in (S2, S3, 0x1e, 0x1f, 0x20, 0x21)
    got = mpdus()
    assert [g[2] for g in got] == list(range(51, 57)) and got[0][4] == 1508
    before = sends()
    m.call('test_tx_result', TX_NO_ACK)
    assert [g[:2] for g in mpdus()] == [g[:2] for g in got] and sends() == before + 1
    assert (m.stat('long'), m.stat('long_full')) == (1, 0)
    log = m.get('test_log_len')
    m.advance(2000001)
    assert b'Wi-Fi A-MPDU check: 1 over 8000 bytes, 0 with every MPDU in the block ack: FAIL\r\n' in logged(log), logged(log)
    all_acked()
    assert empty() and (m.stat('long'), m.stat('long_full')) == (2, 1)
    log = m.get('test_log_len')
    m.advance(2000001)
    assert b'Wi-Fi A-MPDU check: 2 over 8000 bytes, 1 with every MPDU in the block ack: PASS\r\n' in logged(log), logged(log)
    # The A-MPDU ends where the queue memory wraps
    align(5)
    send(60)
    for n in range(61, 66):
        send(n)
    m.call('test_done', 0)
    assert [g[2] for g in mpdus()] == [61, 62]
    all_acked()
    assert [g[2] for g in mpdus()] == [63, 64, 65]
    all_acked()
    assert empty()
    # A DELBA of the AP as initiator is for the agreement in which the AP
    # sends: this one stays
    m.receive(header(0xd0) + bytes([3, 2]) + struct.pack('<HH', 0x0800, 37))
    before = sends()
    send(66)
    send(67)
    send(68)
    m.call('test_done', 0)
    assert sends() == before + 1
    all_acked()
    # The AP ends the agreement (DELBA as recipient, initiator bit clear):
    # frames go one by one, and the station does not ask again
    log = m.get('test_log_len')
    m.receive(header(0xd0) + bytes([3, 2]) + struct.pack('<HH', 0x0000, 37))
    assert b'Wi-Fi A-MPDU send ended: TID 0\r\n' in logged(log)
    before = sends()
    for n in range(70, 74):
        send(n)
    for n in range(70, 74):
        assert m.tx()[0] == 0x88 and payload() == n
        m.call('test_done', 0)
    assert sends() == before
    assert m.call('test_stop') == 1
    # Buffer size 2: at most two MPDUs, and none past the window from the
    # oldest one not acknowledged
    start(size=2)
    align()
    send(80)
    for n in range(81, 86):
        send(n)
    m.call('test_done', 0)
    got = mpdus()
    assert [g[2] for g in got] == [81, 82]
    block_ack(got[0][0], got[1][0])
    assert sends() == 1 and payload() == 81 and m.tx()[1] & 8
    m.call('test_done', 0)
    assert [g[2] for g in mpdus()] == [83, 84]
    all_acked()
    assert payload() == 85
    m.call('test_done', 0)
    assert empty() and m.call('test_stop') == 1
    # Longest A-MPDU at MCS 1: 4800 bytes, half the vendor limit at that rate:
    # three subframes of 1560 bytes
    start()
    send(50)
    for n in range(51, 57):
        send(n, 1500)
    head = fifo()[1] + 1
    m.call('test_done', 0)
    assert m.get('test_tx_rate') == S1 and head % 8 <= 5
    assert [g[2] for g in mpdus()] == [51, 52, 53]
    all_acked()
    assert [g[2] for g in mpdus()] == [54, 55, 56]
    all_acked()
    assert empty()
    # Rate: an A-MPDU at the rate counts as acknowledged when the block ack
    # has half of it or more, as not when no block ack came. Two not
    # answered in a row lower the rate: MCS 1 to 11 Mbps, and frames then go
    # alone.
    send(100)
    send(101)
    send(102)
    m.call('test_done', 0)
    assert [g[2] for g in mpdus()] == [101, 102]
    m.call('test_tx_result', TX_NO_ACK)
    assert [g[2] for g in mpdus()] == [101, 102] and sends() == 4
    send(103)
    send(104)
    all_acked()
    assert [g[2] for g in mpdus()] == [103, 104] and sends() == 5 and m.get('test_tx_rate') == S1
    m.call('test_tx_result', TX_NO_ACK)
    assert sends() == 5 and payload() == 103 and m.tx()[1] & 8 and m.get('test_tx_rate') == R11S
    m.call('test_done', 0)
    assert payload() == 104 and m.get('test_tx_rate') == R11S
    m.call('test_done', 0)
    assert empty() and m.call('test_stop') == 1
    # Refused, or not answered in a second: frames one by one, no new request
    for status in (37, None):
        connect()
        send(0)
        send(1)
        m.call('test_done', 0)
        assert m.tx()[0] == 0xd0
        m.call('test_done', 0)
        log = m.get('test_log_len')
        if status:
            addba_response(token=2)  # Another dialog token: not the answer
            assert b'A-MPDU' not in logged(log)
            addba_response(status=status)
            assert b'Wi-Fi A-MPDU send refused: status 37\r\n' in logged(log)
        else:
            m.advance(1000001)
            addba_response()  # Too late
            assert b'A-MPDU' not in logged(log)
        m.call('test_done', 0)
        for n in range(10, 14):
            send(n)
        for n in range(10, 14):
            assert m.tx()[0] == 0x88 and payload() == n
            m.call('test_done', 0)
        assert sends() == 0 and m.call('test_stop') == 1
    # PMF: the request is protected, and so must be the response
    start(pmf=True)
    align()
    for n in range(90, 93):
        send(n)
    m.call('test_done', 0)
    assert [g[2] for g in mpdus()] == [91, 92]
    assert m.call('test_stop') == 1
    # The queue drains while it fills, with no foreground pass in between: a
    # frame entering an empty queue goes to the MAC at once, a failed one goes
    # again from its completion, and the frames queued while one is in flight
    # go as one A-MPDU from its completion
    start()
    align()

    def send_now(n):
        m.put('test_packet', ethernet(n))
        assert m.call('test_send_now', 74) == 74, n

    count = m.get('test_tx_count')
    send_now(0x60)
    assert m.get('test_tx_count') == count + 1 and payload() == 0x60 and m.tx()[1] & 8 == 0
    m.call('test_complete', TX_NO_ACK)
    assert m.get('test_tx_count') == count + 2 and payload() == 0x60 and m.tx()[1] & 8
    for n in range(0x61, 0x67):
        send_now(n)
    assert m.get('test_tx_count') == count + 2
    assert m.call('test_tx_ready') == 0  # Held by the frame in flight
    m.call('test_complete', 0)
    assert m.get('test_tx_count') == count + 3 and sends() == 1
    assert [g[2] for g in mpdus()] == list(range(0x61, 0x67))
    # The transmitter is given back when the queue is empty, which is reported
    reports = m.get('test_tx_empty')
    assert m.call('test_tx_ready') == 0
    all_acked()
    assert empty() and m.call('test_tx_ready') == 1 and m.get('test_tx_empty') == reports + 1
    assert m.call('test_stop') == 1
    # No HT: no request
    connect(ht=False)
    for n in range(3):
        send(n)
    for n in range(3):
        assert m.tx()[0] == 0x08 and plaintext(m.tx(), key)[1][8] == n
        m.call('test_done', 0)
    assert m.call('test_stop') == 1
    print('A-MPDU send: ADDBA request on a burst, A-MPDU of the frames waiting, block ack, part '
          'acknowledged, not answered, block ack request after a frame given up, longest A-MPDU, '
          'queue wrap, DELBA, buffer size, refused, no response, PMF, queue draining while it '
          'fills, no HT PASS')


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

    def deliver(self, frame):
        # An Ethernet frame of the peer to the station, as the AP sends it
        self.pn += 1
        self.m.receive(ccmp(header(0x4208, frame[:6], frame[6:12]),
                            bytes.fromhex('aaaa03000000') + frame[12:], self.key, self.pn))


def ip_connect(m, peer):
    # DHCP, then the address of the peer resolved by a UDP echo
    assert m.call('test_ip_start') == 1
    for i in range(1500):
        peer.pump(10)
        if i % 100 == 0:
            m.receive(beacon())
        if m.call('test_ip_ready'): break
    assert m.call('test_ip_ready') == 1, m.read('test_log_text', m.get('test_log_len')).decode()
    assert m.call('test_ip_udp_open') == 1
    m.put('test_packet', b'arp')
    assert m.call('test_ip_udp_send', 3) == 3
    peer.pump(100)
    assert m.call('test_ip_udp_read') == 3


def burst_check(elf):
    # Eight echo requests arrive close together, as from ping -l 8, while the
    # reply to the first one is in the MAC. Seven replies fill the transmit
    # queue; the eighth request stays in the interface, counted as held, until
    # the completion in the MAC interrupt frees a block and reports it. Its
    # reply then goes too: none is refused.
    import wifi_protocol_peer as ip
    m = Machine(elf)
    associate(m)
    ptk, gtk = handshake(m)
    peer = IpPeer(m, ptk, gtk)
    ip_connect(m, peer)
    # The MAC completes only when told; a wait in the station sees the time
    # move
    m.put('test_radio_auto', struct.pack('<I', 0))
    m.tick = 100
    sent = m.stat('tx_data')
    for n in range(8):
        peer.deliver(ip.echo_request(n, bytes([n]) * 64))
    assert [r[0] for r in peer.peer.replies] == [0]
    assert m.stat('tx_data') == sent + 7 and m.stat('held') == 1 and m.stat('refused') == 0
    # The completion frees a block: the kept request goes to IP at its next
    # pass, and its reply is queued before the queue drains
    m.call('test_complete', 0)
    assert [r[0] for r in peer.peer.replies] == [0, 1]
    m.call('test_pump')
    assert m.stat('tx_data') == sent + 8
    while m.call('test_tx_ready') == 0:
        m.call('test_complete', 0)
        m.call('test_pump')
    assert peer.peer.replies == [(n, bytes([n]) * 64) for n in range(8)]
    assert [m.stat(s) for s in ('held', 'wait', 'refused')] == [1, 0, 0]
    log = m.get('test_log_len')
    m.advance(2000001)
    text = m.read('test_log_text', m.get('test_log_len'))[log:]
    assert b'Wi-Fi queue check: 1 received held, 0 to send waited (0 without room), 0 refused: PASS\r\n' in text, text
    m.put('test_radio_auto', struct.pack('<I', 1))
    assert m.call('test_ip_close') == 1
    print('Echo burst through lwIP: seven replies fill the queue, the eighth request held until the '
          'MAC interrupt frees a block, eight replies, none refused PASS')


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
