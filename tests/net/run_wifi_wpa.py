#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 I-SYST inc.
"""WPA2-Personal key exchange against an independent access point model.

Builds src/net/wifi_wpa.cpp with the software crypto engines for the Linux
host, O0 and O2 with sanitizers, and drives it through wifi_wpa_host.cpp. The
access point side is written here with hashlib, hmac and cryptography. The
random source is a counting fixture. No radio and no access point product is
involved. Set UECC_ROOT if micro-ecc is not in the default location.
"""
import hashlib
import hmac
import os
from pathlib import Path
import struct
import subprocess
import tempfile
from cryptography.hazmat.primitives.ciphers import algorithms
from cryptography.hazmat.primitives.cmac import CMAC
from cryptography.hazmat.primitives.keywrap import aes_key_wrap

ROOT = Path(__file__).resolve().parents[2]
ENV = dict(os.environ, ASAN_OPTIONS='detect_leaks=0:abort_on_error=1')
STA = bytes.fromhex('020000000001')
AP = bytes.fromhex('020000000002')
SSID = b'IEEE'
PASSWORD = 'password'
IDLE, HANDSHAKE, READY, FAILED = range(4)
PAIRWISE, GROUP, IGTK = range(3)
LABEL = b'Pairwise key expansion'


def build(out, opt):
    uecc = Path(os.environ.get('UECC_ROOT', ROOT / 'micro-ecc'))
    common = [opt, '-g', '-fsanitize=address,undefined', '-fno-pie', '-DuECC_ENABLE_VLI_API=1',
              '-I' + str(ROOT / 'include'), '-I' + str(uecc)]
    objects = []
    for source in (uecc / 'uECC.c', ROOT / 'src/isha1.c'):
        obj = out / (source.stem + opt + '.o')
        subprocess.run(['gcc', '-std=c11', *common, '-c', str(source), '-o', str(obj)], check=True)
        objects.append(str(obj))
    sources = [ROOT / p for p in (
        'tests/net/wifi_wpa_host.cpp', 'src/net/wifi_wpa.cpp', 'src/device.cpp', 'src/device_intrf.cpp',
        'src/crypto/crypto.cpp',
        'src/crypto/crypto_default.cpp', 'src/crypto/crypto_aes_modes.cpp', 'src/crypto/crypto_aes_soft.cpp',
        'src/crypto/crypto_softsha256.cpp', 'src/crypto/crypto_softsha1.cpp', 'src/crypto/crypto_softrng.cpp',
        'src/crypto/crypto_p256.cpp', 'src/crypto/crypto_uecc.cpp')]
    binary = out / ('wifi_wpa' + opt)
    subprocess.run(['g++', '-std=gnu++17', '-Wall', '-Wextra', '-Werror', '-fno-exceptions', '-fno-rtti',
                    *common, '-no-pie', *map(str, sources), *objects, '-o', str(binary)], check=True)
    subprocess.run(['gcc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-fsyntax-only',
                    '-I' + str(ROOT / 'include'), '-include', 'net/wifi_wpa.h', '-x', 'c', os.devnull], check=True)
    return binary


class Station:
    """One run of the harness. Each command returns the frames sent, the keys installed and the state."""

    def __init__(self, binary):
        self.process = subprocess.Popen([str(binary)], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                        text=True, env=ENV)
        self.state = IDLE
        self.reason = 0
        self.random = 0
        self.rsn = b''

    def command(self, text):
        self.process.stdin.write(text + '\n')
        self.process.stdin.flush()
        sent, keys = [], []
        while True:
            line = self.process.stdout.readline().split()
            assert line, 'harness stopped: ' + text[:60]
            if line[0] == 'tx':
                sent.append(bytes.fromhex(line[1]))
            elif line[0] == 'key':
                keys.append((int(line[1]), int(line[2]), bytes.fromhex(line[3]), bytes.fromhex(line[4])))
            elif line[0] == 'start':
                self.started = line[1] == '1'
                self.rsn = bytes.fromhex(line[2]) if len(line) > 2 else b''
            elif line[0] == 'state':
                self.state, self.reason, self.random = map(int, line[1:4])
                return sent, keys

    def start(self, ap_rsn, sha256=False, pmf=False, required=False, password=PASSWORD, ssid=SSID):
        self.command('S %s %s %s %s %s %d%d%d' % (STA.hex(), AP.hex(), ssid.hex() or '-', password,
                                                 ap_rsn.hex() or '-', sha256, pmf, required))
        return self.started

    def rx(self, frame):
        return self.command('R ' + bytes(frame).hex())

    def done(self, frame, acked=True):
        return self.command('D %s %d' % (bytes(frame).hex(), acked))

    def close(self):
        self.process.stdin.close()
        assert self.process.wait(timeout=20) == 0


def rsn(sha256=False, pmf=False, group=4, pairwise=4):
    return (bytes.fromhex('30140100000fac') + bytes([group]) + bytes.fromhex('0100000fac') + bytes([pairwise]) +
            bytes.fromhex('0100000fac') + bytes([6 if sha256 else 2]) + struct.pack('<H', 0x80 if pmf else 0))


def pmk(password=PASSWORD, ssid=SSID):
    if len(password) == 64:
        return bytes.fromhex(password)
    return hashlib.pbkdf2_hmac('sha1', password.encode(), ssid, 4096, 32)


def ptk(key, anonce, snonce, sha256):
    seed = min(STA, AP) + max(STA, AP) + min(anonce, snonce) + max(anonce, snonce)
    if sha256:
        return b''.join(hmac.digest(key, struct.pack('<H', n) + LABEL + seed + struct.pack('<H', 384), 'sha256')
                        for n in (1, 2))[:48]
    return b''.join(hmac.digest(key, LABEL + b'\0' + seed + bytes([n]), 'sha1') for n in range(3))[:48]


def mic(kck, frame, sha256):
    if sha256:
        mac = CMAC(algorithms.AES(kck))
        mac.update(bytes(frame))
        return mac.finalize()
    return hmac.digest(kck, bytes(frame), 'sha1')[:16]


def frame(info, replay, nonce=bytes(32), data=b'', kck=None, sha256=False, rsc=bytes(8), keylen=16, version=2):
    body = (struct.pack('!BHHQ', 2, info | (3 if sha256 else 2), keylen, replay) + nonce + bytes(16) + rsc +
            bytes(8) + bytes(16) + struct.pack('!H', len(data)) + data)
    message = bytearray(struct.pack('!BBH', version, 3, len(body)) + body)
    if kck:
        message[81:97] = mic(kck, message, sha256)
    return message


def wrapped(kek, data):
    if len(data) % 8:
        data += b'\xdd' + bytes((-len(data) - 1) % 8)
    return aes_key_wrap(kek, data)


def gtk_kde(key, keyid=1):
    return bytes.fromhex('dd16000fac01') + bytes([keyid, 0]) + key


def igtk_kde(key, keyid=4, ipn=bytes(6)):
    return bytes.fromhex('dd1c000fac09') + struct.pack('<H', keyid) + ipn + key


def check_reply(reply, info, replay, keys, sha256, data=b''):
    """Fields and MIC of a frame the station sent."""
    assert reply[:2] == b'\x01\x03' and struct.unpack('!H', reply[2:4])[0] == len(reply) - 4
    assert reply[4] == 2 and struct.unpack('!H', reply[5:7])[0] == info | (3 if sha256 else 2), reply[:8].hex()
    assert reply[7:9] == bytes(2) and struct.unpack('!Q', reply[9:17])[0] == replay
    assert reply[49:81] == bytes(32)
    assert struct.unpack('!H', reply[97:99])[0] == len(data) and reply[99:] == data
    clear = bytearray(reply)
    clear[81:97] = bytes(16)
    assert reply[81:97] == mic(keys[:16], clear, sha256)


def handshake(s, sha256=False, pmf=False, required=False, password=PASSWORD, anonce=bytes(range(32, 64)),
              replay=1, secure=False):
    """Complete 4-way handshake. Returns the key set and the group key."""
    ap_rsn = rsn(sha256, pmf)
    if not secure:
        assert s.start(ap_rsn, sha256, pmf, required, password)
        cap = (0xc0 if required else 0x80) if pmf else 0
        expected = rsn(sha256)[:20] + struct.pack('<H', cap) + (bytes.fromhex('0000000fac06') if pmf else b'')
        expected = bytes([48, len(expected) - 2]) + expected[2:]
        assert s.rsn == expected, s.rsn.hex()
        assert s.state == HANDSHAKE
    sent, keys = s.rx(frame(0x88, replay, anonce, sha256=sha256))
    assert len(sent) == 1 and not keys
    m2 = sent[0]
    snonce = m2[17:49]
    keyset = ptk(pmk(password), anonce, snonce, sha256)
    clear = bytearray(m2)
    clear[81:97] = bytes(16)
    assert m2[81:97] == mic(keyset[:16], clear, sha256)
    assert struct.unpack('!H', m2[5:7])[0] == (0x108 | (0x200 if secure else 0) | (3 if sha256 else 2))
    assert m2[:2] == b'\x01\x03' and m2[7:9] == bytes(2) and m2[99:] == s.rsn
    assert struct.unpack('!Q', m2[9:17])[0] == replay
    assert s.done(m2) == ([], [])
    gtk = bytes(range(0xa0, 0xb0))
    igtk = bytes(range(0x10, 0x20))
    data = ap_rsn + gtk_kde(gtk) + (igtk_kde(igtk, 4, bytes(range(1, 7))) if pmf else b'')
    rsc = bytes.fromhex('0102030405060000')
    m3 = frame(0x13c8, replay + 1, anonce, wrapped(keyset[16:32], data), keyset[:16], sha256, rsc)
    sent, keys = s.rx(m3)
    assert len(sent) == 1 and not keys and s.state == (READY if secure else HANDSHAKE)
    check_reply(sent[0], 0x308, replay + 1, keyset, sha256)
    sent2, keys = s.done(sent[0])
    assert not sent2
    expected = [(PAIRWISE, 0, keyset[32:], bytes(6)), (GROUP, 1, gtk, rsc[:6])]
    if pmf:
        expected.append((IGTK, 4, igtk, bytes(range(1, 7))))
    assert keys == expected, keys
    assert s.state == READY and s.reason == 0
    return keyset, gtk


def scenarios(binary):
    for sha256 in (False, True):
        for pmf, required in ((False, False), (True, False), (True, True)):
            s = Station(binary)
            keyset, _ = handshake(s, sha256, pmf, required)
            # Group key renewal, then a second one for key 2 with a counter
            newkey = bytes(range(0xb0, 0xc0))
            data = gtk_kde(newkey, 2) + (igtk_kde(bytes(range(0x30, 0x40)), 5) if pmf else b'')
            g1 = frame(0x1380, 3, data=wrapped(keyset[16:32], data), kck=keyset[:16], sha256=sha256,
                       rsc=bytes.fromhex('0900000000000000'))
            sent, keys = s.rx(g1)
            assert keys[0] == (GROUP, 2, newkey, bytes.fromhex('090000000000'))
            assert len(keys) == (2 if pmf else 1) and (not pmf or keys[1][:3] == (IGTK, 5, bytes(range(0x30, 0x40))))
            assert len(sent) == 1
            check_reply(sent[0], 0x300, 3, keyset, sha256)
            assert s.rx(g1) == ([], []), 'replayed group message'
            # Renewal of the pairwise keys on the protected link
            second, _ = handshake(s, sha256, pmf, required, anonce=bytes(range(64, 96)), replay=4, secure=True)
            assert second != keyset and s.random == 2
            s.close()
    print('4-way handshake, group key renewal and pairwise key renewal PASS')

    # Passphrase given as the 64 hex digits of the PMK
    s = Station(binary)
    handshake(s, password=pmk().hex())
    s.close()

    # Message 4 not acknowledged: the keys wait for the repeated message 3
    s = Station(binary)
    assert s.start(rsn())
    anonce = bytes(range(32))
    (m2,), _ = s.rx(frame(0x88, 1, anonce))
    keyset = ptk(pmk(), anonce, m2[17:49], False)
    data = wrapped(keyset[16:32], rsn() + gtk_kde(bytes(16)))
    (m4,), keys = s.rx(frame(0x13c8, 2, anonce, data, keyset[:16]))
    assert s.done(m4, False) == ([], []) and s.state == HANDSHAKE
    assert s.rx(frame(0x13c8, 2, anonce, data, keyset[:16])) == ([], []), 'replayed message 3'
    (again,), keys = s.rx(frame(0x13c8, 3, anonce, data, keyset[:16]))
    assert not keys and s.done(m4) == ([], []), 'result of the first message 4 after a repeat'
    sent, keys = s.done(again)
    assert len(keys) == 2 and s.state == READY
    s.close()

    # Repeated message 1 with the same ANonce keeps SNonce and the key set
    s = Station(binary)
    assert s.start(rsn())
    (first,), _ = s.rx(frame(0x88, 1, anonce))
    (second,), _ = s.rx(frame(0x88, 1, anonce))
    assert first == second and s.random == 1
    # A frame refused by the driver is sent again when the access point repeats
    s.command('T 0')
    sent, _ = s.rx(frame(0x13c8, 2, anonce, data, keyset[:16]))
    assert len(sent) == 1 and s.done(sent[0]) == ([], []) and s.state == HANDSHAKE
    s.command('T 1')
    (m4,), _ = s.rx(frame(0x13c8, 3, anonce, data, keyset[:16]))
    # The driver refusing a key fails the exchange
    s.command('K 0')
    sent, keys = s.done(m4)
    assert len(keys) == 1 and s.state == FAILED and s.reason == 1
    assert s.rx(frame(0x88, 9, anonce)) == ([], []), 'frame after a failure'
    s.close()
    print('Hex PMK, unacknowledged message 4, repeats and driver refusals PASS')

    # Frames that must be ignored without a reply and without a state change
    for sha256 in (False, True):
        s = Station(binary)
        assert s.start(rsn(sha256), sha256)
        (m2,), _ = s.rx(frame(0x88, 1, anonce, sha256=sha256))
        keyset = ptk(pmk(), anonce, m2[17:49], sha256)
        data = wrapped(keyset[16:32], rsn(sha256) + gtk_kde(bytes(16)))
        good = frame(0x13c8, 2, anonce, data, keyset[:16], sha256)
        ignored = []
        bad = bytearray(good); bad[81] ^= 1; ignored.append(('MIC', bad))
        bad = bytearray(good); bad[120] ^= 1; ignored.append(('changed key data', bad))
        ignored.append(('ANonce', frame(0x13c8, 2, bytes(32), data, keyset[:16], sha256)))
        ignored.append(('clear key data', frame(0x03c8, 2, anonce, data, keyset[:16], sha256)))
        ignored.append(('key length', frame(0x13c8, 2, anonce, data, keyset[:16], sha256, keylen=32)))
        ignored.append(('no Ack', frame(0x1348, 2, anonce, data, keyset[:16], sha256)))
        ignored.append(('request', frame(0x1bc8, 2, anonce, data, keyset[:16], sha256)))
        ignored.append(('error', frame(0x17c8, 2, anonce, data, keyset[:16], sha256)))
        ignored.append(('other version', frame(0x13c8, 2, anonce, data, keyset[:16], not sha256)))
        ignored.append(('group message before the keys', frame(0x1380, 2, data=data, kck=keyset[:16], sha256=sha256)))
        bad = bytearray(good); bad[4] = 254; ignored.append(('descriptor', bad))
        bad = bytearray(good); bad[1] = 0; ignored.append(('EAPOL type', bad))
        bad = bytearray(good); bad[98] += 8; ignored.append(('key data length', bad))
        bad = bytearray(good); bad[3] += 8; ignored.append(('body length', bad))
        ignored.append(('short', good[:98]))
        ignored.append(('empty', b''))
        # Valid MIC over key data that does not unwrap
        bad = bytearray(frame(0x13c8, 2, anonce, data[:-8] + bytes(8), keyset[:16], sha256))
        ignored.append(('unwrap', bad))
        long = wrapped(keyset[16:32], rsn(sha256) + gtk_kde(bytes(16)) + b'\xdd\xfe' + bytes(254) * 2)
        assert len(long) > 512
        ignored.append(('long key data', frame(0x13c8, 2, anonce, long, keyset[:16], sha256)))
        for name, message in ignored:
            assert s.rx(message) == ([], []) and s.state == HANDSHAKE, name
        # The authenticated frame that did not unwrap used counter 2
        assert s.rx(good) == ([], [])
        sent, _ = s.rx(frame(0x13c8, 3, anonce, data, keyset[:16], sha256))
        assert len(sent) == 1, 'the good message 3 after the ignored ones'
        s.close()
    print('Ignored frames PASS')

    # Message 3 content that ends the exchange
    cases = (('other RSN element', False, rsn(pairwise=2) + gtk_kde(bytes(16)), 17),
             ('RSN element missing', False, gtk_kde(bytes(16)), 17),
             ('group key missing', False, rsn(), 1),
             ('group key length', False, rsn() + bytes.fromhex('dd26000fac010100') + bytes(32), 1),
             ('IGTK missing', True, rsn(pmf=True) + gtk_kde(bytes(16)), 1),
             ('IGTK identifier', True, rsn(pmf=True) + gtk_kde(bytes(16)) + igtk_kde(bytes(16), 3), 1))
    for name, pmf, data, reason in cases:
        s = Station(binary)
        assert s.start(rsn(pmf=pmf), pmf=pmf)
        (m2,), _ = s.rx(frame(0x88, 1, anonce))
        keyset = ptk(pmk(), anonce, m2[17:49], False)
        sent, keys = s.rx(frame(0x13c8, 2, anonce, wrapped(keyset[16:32], data), keyset[:16]))
        assert not sent and not keys and s.state == FAILED and s.reason == reason, name
        s.command('X')
        assert s.state == IDLE
        s.close()
    print('Message 3 failures PASS')

    # Associations the key exchange refuses to start
    s = Station(binary)
    assert not s.start(rsn(), password='1234567')
    assert not s.start(rsn(), password='z' * 64)
    assert not s.start(rsn(), password='a' * 65)
    assert not s.start(rsn(), ssid=b'')
    assert not s.start(rsn(), ssid=bytes(33))
    assert not s.start(rsn(group=2))
    assert not s.start(rsn(pairwise=2))
    assert not s.start(rsn(sha256=True))
    assert not s.start(rsn(), sha256=True)
    assert not s.start(rsn(), pmf=True)
    assert not s.start(rsn(), required=True)
    assert not s.start(rsn()[:-1])
    assert not s.start(b'')
    assert s.state == IDLE and s.rx(frame(0x88, 1, anonce)) == ([], [])
    assert s.start(rsn()) and s.state == HANDSHAKE
    s.close()
    print('Refused associations PASS')

    # RSN elements read by WifiRsnParse through the start checks
    s = Station(binary)
    assert s.start(bytes.fromhex('301c0100000fac040200000fac04000fac020200000fac02000fac060000'))
    assert not s.start(bytes.fromhex('30020100')), 'defaults select IEEE 802.1X'
    assert not s.start(bytes.fromhex('30020200')), 'version'
    assert not s.start(bytes.fromhex('30140100000fac040000000fac040100000fac020000')), 'empty list'
    assert not s.start(bytes.fromhex('30140100000fac040900000fac040100000fac020000')), 'list past the end'
    assert not s.start(bytes.fromhex('30160100000fac040100000fac040100000fac0200000100')), 'PMKID past the end'
    assert s.start(bytes.fromhex('301a0100000fac040100000fac040100000fac0280000000000fac06'), pmf=True)
    assert not s.start(bytes.fromhex('301a0100000fac040100000fac040100000fac0280000000000fac0b'), pmf=True)
    s.close()
    print('RSN element reading PASS')


def main():
    with tempfile.TemporaryDirectory(prefix='wifi-wpa-') as temporary:
        for opt in ('-O0', '-O2'):
            print(opt, flush=True)
            scenarios(build(Path(temporary), opt))


if __name__ == '__main__':
    main()
