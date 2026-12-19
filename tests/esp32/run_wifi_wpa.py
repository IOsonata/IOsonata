#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 I-SYST inc.
"""Run the production C6 WPA2 port and pinned supplicant on RV32.

Uses known test credentials to check EAPOL interoperability against Python
hashlib/hmac and cryptography's AES key wrap. Radio commands and the hardware
alarm are fixtures; fixed pools, supplicant, crypto, the Wi-Fi timer adapter
and ownership code are production.
No radio, physical association or full firmware build is claimed.
"""
import argparse
import hashlib
import hmac
from pathlib import Path
import struct
import subprocess
import tempfile
from cryptography.hazmat.primitives.keywrap import aes_key_wrap
from run_wifi_station import Machine as StationMachine, STOP
from unicorn.riscv_const import (UC_RISCV_REG_A0, UC_RISCV_REG_A1, UC_RISCV_REG_A2,
                                UC_RISCV_REG_MSTATUS, UC_RISCV_REG_PC,
                                UC_RISCV_REG_RA, UC_RISCV_REG_SP)


class Machine(StationMachine):
    def call(self, name, *args):
        before = self.cpu.reg_read(UC_RISCV_REG_MSTATUS)
        self.cpu.reg_write(UC_RISCV_REG_SP, 0x108000)
        self.cpu.reg_write(UC_RISCV_REG_RA, STOP)
        for reg, value in zip((UC_RISCV_REG_A0, UC_RISCV_REG_A1, UC_RISCV_REG_A2), args):
            self.cpu.reg_write(reg, value)
        self.cpu.emu_start(self.symbols[name], STOP, count=30000000)
        pc = self.cpu.reg_read(UC_RISCV_REG_PC)
        assert pc == STOP, (name, hex(pc))
        assert self.cpu.reg_read(UC_RISCV_REG_MSTATUS) == before
        assert self.get('test_heap') == 0
        return self.cpu.reg_read(UC_RISCV_REG_A0)

import wifi_wpa_build as wpa

ROOT = wpa.ROOT
HOOKS = ('test_heap', 'test_crypto_calls', 'test_init', 'test_attach', 'test_connect', 'test_associated', 'test_rx',
         'test_done', 'test_disconnected', 'test_stop', 'test_free', 'test_status',
         'test_timeout', 'test_cancel', 'test_advance', 'test_alarm', 'test_clock_restart',
         'test_request_prepare', 'test_request')


def build(out, prefix, package, opt):
    sources = wpa.sources(package) + [ROOT / p for p in (
        'tests/esp32/wifi_wpa_test.cpp', 'tests/esp32/wifi_request_test.cpp',
        'RISCV/Espressif/src/wifi_crypto_esp32c6.cpp',
        'RISCV/Espressif/src/wifi_timer_esp32c6.cpp',
        'RISCV/Espressif/src/wifi_mem_esp32c6.cpp', 'RISCV/src/iatomic.c',
        'src/device.cpp', 'src/device_intrf.cpp', 'src/CppRuntimeOverload.cpp',
        'src/crypto/crypto.cpp', 'src/crypto/crypto_default.cpp',
        'src/crypto/crypto_aes_modes.cpp', 'src/crypto/crypto_aes_soft.cpp',
        'src/crypto/crypto_softsha256.cpp', 'src/crypto/crypto_softsha1.cpp',
        'src/isha1.c', 'src/crypto/crypto_softrng.cpp', 'src/crypto/crypto_uecc.cpp',
        'src/crypto/crypto_p256.cpp', 'micro-ecc/uECC.c')]
    flags = ['-march=rv32imc_zicsr', '-mabi=ilp32', opt, '-g', '-ffunction-sections',
             '-fdata-sections', '-DuECC_ENABLE_VLI_API=1', '-fno-pic', '-fno-pie',
             *['-I' + str(ROOT / p) for p in ('include', 'RISCV/include',
                'RISCV/Espressif/ESP32C/ESP32C6/lib/include', 'micro-ecc')]]
    objects = []
    for n, src in enumerate(sources):
        obj = out / f'{n}.o'
        extra = wpa.flags(package, src) if src in wpa.sources(package) or src.name in ('wifi_wpa_test.cpp', 'wifi_request_test.cpp') else []
        compiler = [prefix + 'gcc', '-std=c17'] if src.suffix == '.c' else [
            prefix + 'g++', '-std=gnu++23', '-fno-exceptions', '-fno-rtti']
        subprocess.run([*compiler, *extra, *flags, '-c', src, '-o', obj], check=True)
        objects.append(obj)
    elf = out / 'wpa.elf'
    link = subprocess.run([prefix + 'g++', *flags, '-nostartfiles', '-nostdlib',
        '-Wl,--gc-sections,--no-relax,-Ttext=0x10000,-Tdata=0x40810000,-e,test_prepare',
        *['-Wl,-u,' + n for n in HOOKS], *objects, '-Wl,--start-group', '-lc_nano',
        '-lgcc', '-lnosys', '-Wl,--end-group', '-o', elf], capture_output=True, text=True)
    if link.returncode: raise RuntimeError(link.stderr)
    return elf


def packet(info, replay, nonce, data=b'', kck=None):
    body = struct.pack('!BHHQ', 2, info, 16, replay) + nonce + bytes(16 + 8 + 8 + 16) + struct.pack('!H', len(data)) + data
    msg = bytearray(struct.pack('!BBH', 2, 3, len(body)) + body)
    if kck:
        msg[81:97] = hmac.digest(kck, msg, 'sha1')[:16]
    return msg


def receive(m, msg):
    m.cpu.mem_write(m.symbols['test_packet'], bytes(msg))
    return m.call('test_rx', len(msg))


def check(elf):
    cases = 0
    pmk = hashlib.pbkdf2_hmac('sha1', b'password', b'IEEE', 4096, 32)
    mac = bytes.fromhex('020000000001')
    bssid = bytes.fromhex('020000000002')
    anonce = bytes(range(32, 64))
    gtk = bytes(range(0xa0, 0xb0))
    for failure in ('none', 'tx', 'key', 'mic', 'pmf'):
        m = Machine(elf)
        m.put('test_pmf', failure == 'pmf')
        capacity = m.call('test_free')
        assert m.call('test_init') == 0
        assert m.call('test_attach') == 1
        result = m.call('test_connect')
        assert result == 0, (result, m.call('test_status'), m.get('test_logs'))
        assert m.call('test_associated') == 0
        assert receive(m, packet(0x008a, 1, anonce)) == 1
        assert m.get('test_tx_count') == 1 and m.get('test_keys') == m.get('test_auth') == 0
        reply = m.read('test_tx', m.get('test_tx_len'))
        assert reply[:14] == bssid + mac + b'\x88\x8e'
        snonce = reply[14 + 17:14 + 49]
        seed = min(mac, bssid) + max(mac, bssid) + min(anonce, snonce) + max(anonce, snonce)
        ptk = b''.join(hmac.digest(pmk, b'Pairwise key expansion\0' + seed + bytes([n]), 'sha1') for n in range(4))[:48]
        eapol = bytearray(reply[14:]); mic = bytes(eapol[81:97]); eapol[81:97] = bytes(16)
        assert mic == hmac.digest(ptk[:16], eapol, 'sha1')[:16]
        rsn = m.read('test_rsn', m.get('test_rsn_len'))
        data = rsn + b'\xdd\x16\x00\x0f\xac\x01\x01\x00' + gtk
        if failure == 'pmf':
            data += b'\xdd\x1c\x00\x0f\xac\x09\x04\x00' + bytes(6) + bytes(range(16))
        if len(data) % 8:
            data += b'\xdd' + bytes((-len(data) - 1) % 8)
        msg = packet(0x13ca, 2, anonce, aes_key_wrap(ptk[16:32], data), ptk[:16])
        if failure == 'mic':
            msg[81] ^= 1
            assert receive(m, msg) == 0xffffffff
            assert m.get('test_tx_count') == 1 and m.get('test_keys') == m.get('test_auth') == 0
            assert m.call('test_stop') == 0 and m.call('test_free') == capacity
            cases += 1
            continue
        assert receive(m, msg) == 1
        assert m.get('test_tx_count') == 2
        assert m.get('test_keys') == m.get('test_auth') == 0
        if failure == 'key': m.put('test_fail_key', 1)
        m.call('test_done', failure == 'tx')
        if failure in ('none', 'pmf'):
            assert m.get('test_auth') == 1 and m.get('test_keys') == 2
            keys = m.read('test_key_data', 32)
            assert keys[:16] == ptk[32:48] and keys[16:] == gtk
            if failure == 'pmf':
                assert m.get('test_igtk_count') == 1 and m.read('test_igtk', 16) == bytes(range(16))
        else:
            assert m.get('test_auth') == 0 and m.get('test_keys') == 0
            if failure == 'key': assert m.call('test_status') == (-5 & 0xffffffff) and m.get('test_deauth')
        m.call('test_disconnected')
        assert m.call('test_stop') == 0
        assert m.call('test_free') == capacity
        cases += 1
    for auth, cipher in ((1, 3), (3, 3), (9, 3), (4, 3), (5, 2)):
        m = Machine(elf)
        capacity = m.call('test_free')
        assert m.call('test_init') == 0 and m.call('test_attach') == 1
        m.put('test_auth_mode', auth); m.put('test_cipher', cipher)
        assert m.call('test_connect') == 0xffffffff
        assert m.get('test_tx_count') == m.get('test_keys') == m.get('test_auth') == 0
        assert m.call('test_stop') == 0 and m.call('test_free') == capacity
        cases += 1
    for failure in (1, 2, 3):
        m = Machine(elf)
        capacity = m.call('test_free')
        m.put('test_fail_reg', failure)
        result = m.call('test_init')
        if failure == 3:
            assert result == 0 and m.call('test_attach') == 0
        else:
            assert result != 0
        m.put('test_fail_reg', 0)
        assert m.call('test_stop') == 0 and m.call('test_free') == capacity
        assert m.call('test_init') == 0 and m.call('test_attach') == 1
        assert m.call('test_stop') == 0 and m.call('test_free') == capacity
        cases += 1
    m = Machine(elf)
    capacity = m.call('test_free')
    assert m.call('test_init') == 0 and m.call('test_attach') == 1
    m.put('test_fail_reg', 4)
    assert m.call('test_stop') != 0 and m.call('test_free') < capacity
    m.put('test_fail_reg', 0)
    assert m.call('test_stop') == 0 and m.call('test_free') == capacity
    cases += 1
    m = Machine(elf)
    assert m.call('test_init') == 0
    assert m.call('test_timeout', 7200) == 0 and m.get('test_timer_period') == 0xffffffff
    m.call('test_advance', 4295)
    assert m.get('test_timeout_count') == 0 and m.get('test_timer_period') == 2905000000
    m.call('test_advance', 2904)
    assert m.get('test_timeout_count') == 0
    m.call('test_advance', 1)
    assert m.get('test_timeout_count') == 1 and m.call('test_alarm') == 0
    assert m.call('test_timeout', 1) == 0 and m.call('test_cancel') == 1
    m.call('test_advance', 2)
    assert m.get('test_timeout_count') == 1 and m.call('test_alarm') == 0
    for _ in range(16): assert m.call('test_timeout', 100) == 0
    assert m.call('test_timeout', 100) == 0xffffffff
    assert m.call('test_status') == (-6 & 0xffffffff)
    assert m.call('test_stop') == 0 and m.call('test_alarm') == 0
    cases += 4
    # Short expiry and wildcard cancellation must preserve both callback args.
    # Repeated WPA sessions share the real timer adapter, then release the clock.
    m = Machine(elf)
    for _ in range(3):
        assert m.call('test_init') == 0
        assert m.call('test_timeout', 1) == 0
        m.call('test_advance', 0)
        before = m.get('test_timeout_count')
        m.call('test_advance', 1)
        assert m.get('test_timeout_count') == before + 1
        assert m.call('test_alarm') == 0
        for _ in range(16):
            assert m.call('test_timeout', 5) == 0
        assert m.call('test_cancel') == 16
        assert m.call('test_alarm') == 0
        m.call('test_advance', 6)
        assert m.get('test_timeout_count') == before + 1
        assert m.call('test_stop') == 0
    assert m.call('test_clock_restart') == 1
    assert m.call('test_init') == 0 and m.call('test_timeout', 1) == 0
    m.call('test_advance', 1)
    assert m.get('test_timeout_count') == 4
    assert m.call('test_stop') == 0 and m.call('test_alarm') == 0
    cases += 4
    print(f'WPA2 handshake, profile, ownership and protocol timeout: {cases} cases PASS')
    return cases


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prefix', default='riscv-none-elf-')
    parser.add_argument('--package', type=Path, default=ROOT.parent / 'external/esp32-wifi')
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix='wifi-wpa-') as tmp:
        for opt in ('-O0', '-Os'):
            elf = build(Path(tmp), args.prefix, args.package, opt)
            print(opt, flush=True)
            check(elf)
            check_requests(elf)


def check_requests(elf):
    cases = 0

    def fresh():
        machine = Machine(elf)
        machine.call('test_request_prepare')
        return machine

    m = fresh()
    assert m.call('test_request', 0) == 0
    config = m.read('test_request_config', 184)
    assert config[:32] == b'IEEE' + bytes(28)
    assert config[32:96] == b'password' + bytes(56)
    assert struct.unpack_from('<I', config, 96)[0] == 1  # All-channel scan.
    assert config[100:108] == bytes.fromhex('010200000000070b')
    assert config[116] == 129 and struct.unpack_from('<I', config, 120)[0] == 3
    assert config[128:130] == b'\x01\x01'  # PMF capable and required.
    assert struct.unpack('<6I', m.read('test_request_calls', 24))[:2] == (1, 1)
    cases += 1
    for offset, data in ((0, bytes(33)), (0, b'X' * 33), (33, b'short\0'),
                         (33, b'X' * 64 + b'\0'), (33, b'pass\x01word\0'),
                         (104, b'\x0f'), (98, bytes(6)), (98, b'\x03')):
        m = fresh()
        m.cpu.mem_write(m.symbols['test_network'] + offset, data)
        assert m.call('test_request', 0) == 0x102
        assert m.read('test_request_calls', 24) == bytes(24)
        cases += 1
    m = fresh()
    assert m.call('test_request', 4) == 0x102
    m.cpu.mem_write(m.symbols['test_network'] + 33, b'0123456789abcdef' * 4 + b'\0')
    assert m.call('test_request', 0) == 0
    assert m.read('test_request_config', 96)[32:] == b'0123456789abcdef' * 4
    cases += 1
    m = fresh()
    m.put('test_request_error', 0x103)
    assert m.call('test_request', 0) == 0x103
    assert struct.unpack('<6I', m.read('test_request_calls', 24))[:2] == (1, 0)
    assert m.call('test_request', 1) == m.call('test_request', 2) == 0x103
    cases += 1
    for failure, capacity in ((0, 2), (0x104, 2), (0, 0)):
        m = fresh()
        m.put('test_scan_error', failure)
        m.cpu.mem_write(m.symbols['test_record_count'], struct.pack('<H', capacity))
        assert m.call('test_request', 3) == failure
        count = struct.unpack('<H', m.read('test_record_count', 2))[0]
        assert count == (1 if failure else capacity)
        assert struct.unpack('<6I', m.read('test_request_calls', 24))[-1] == 1
        assert m.get('test_scan_count') == 0
        if count:
            record = m.read('test_records', 48)
            assert record[:33] == b'A' * 32 + b'\0'
            assert record[33:41] == bytes.fromhex('02000000000001d8')
            assert struct.unpack_from('<I', record, 44)[0] == 4  # Portable WPA2-PSK value.
        cases += 1
    print(f'Station request serialization, input rejection and scan release: {cases} cases PASS')


if __name__ == '__main__':
    main()
