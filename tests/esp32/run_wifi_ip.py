#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 I-SYST inc.
"""Run the C6 public station, notifications, frame driver and lwIP together.

The independent packet peer speaks DHCP, ARP, DNS, TCP, UDP and ICMP. Radio commands and
hardware clocks use the existing station fixtures; RF association is not run.
Production public API, owner, frame buffers, event translation and IP are used.
"""
import argparse
from pathlib import Path
import struct
import tempfile
from unicorn import UC_HOOK_CODE

import run_wifi_station as station

ROOT = station.ROOT
HOOKS = ('test_ip_start', 'test_ip_tick', 'test_ip_link', 'test_ip_receive',
         'test_ip_state', 'test_ip_address', 'test_ip_udp_open',
         'test_ip_udp_send', 'test_ip_udp_read', 'test_ip_udp_connected',
         'test_ip_close', 'test_ip_tcp_open', 'test_ip_tcp_send', 'test_ip_tcp_read',
         'test_ip_tx_hook', 'test_ip_radio_count', 'test_ip_radio_frames', 'test_ip_radio_lengths')
MAC = bytes.fromhex('020304050607')
PEER_MAC = bytes.fromhex('020000000002')
IP = bytes((192, 168, 1, 50))
PEER_IP = bytes((192, 168, 1, 10))


def checksum(data):
    data += bytes(len(data) % 2)
    value = sum(struct.unpack('!' + 'H' * (len(data) // 2), data))
    while value >> 16:
        value = (value & 65535) + (value >> 16)
    return value ^ 65535


def ipv4(protocol, payload, broadcast=False):
    header = bytearray(struct.pack('!BBHHHBBH4s4s', 0x45, 0, 20 + len(payload),
                                  1, 0, 64, protocol, 0, PEER_IP,
                                  bytes([255] * 4) if broadcast else IP))
    struct.pack_into('!H', header, 10, checksum(header))
    return (bytes([255] * 6) if broadcast else MAC) + PEER_MAC + b'\x08\x00' + header + payload


def udp(source, destination, data, broadcast=False):
    return ipv4(17, struct.pack('!HHHH', source, destination, len(data) + 8, 0) + data,
                broadcast)


def tcp(source, destination, sequence, ack, flags, data=b''):
    packet = bytearray(struct.pack('!HHIIBBHHH', source, destination, sequence, ack,
                                  5 << 4, flags, 8192, 0, 0) + data)
    pseudo = PEER_IP + IP + struct.pack('!BBH', 0, 6, len(packet))
    struct.pack_into('!H', packet, 16, checksum(pseudo + packet))
    return ipv4(6, packet)


class Peer:
    def __init__(self, machine):
        self.m = machine
        self.dhcp = True
        self.offers = 0
        self.acks = 0
        self.releases = 0
        self.echoes = 0
        self.pings = 0
        self.dns = 0
        self.tcp_echoes = 0
        self.tcp_sequence = {}
        self.blocking = False
        self.m.cpu.hook_add(UC_HOOK_CODE, self.transmitted,
                            begin=self.m.symbols['test_ip_tx_hook'],
                            end=self.m.symbols['test_ip_tx_hook'])

    def transmitted(self, cpu, address, size, user_data):
        if self.blocking:
            self.exchange(deferred=True)

    def blocking_call(self, name, *args):
        self.blocking = True
        try:
            return self.m.call(name, *args)
        finally:
            self.blocking = False

    def receive(self, frame):
        self.m.cpu.mem_write(self.m.symbols['test_ip_packet'], bytes(frame))
        before = self.m.get('test_rx_released')
        assert self.m.call('test_ip_receive', len(frame)) == 0
        assert self.m.get('test_rx_released') == before + 1

    def reply(self, frame):
        assert frame[6:12] == MAC
        if frame[12:14] == b'\x08\x06':
            if frame[20:22] == b'\x00\x01' and frame[38:42] == PEER_IP:
                return MAC + PEER_MAC + b'\x08\x06' + bytes.fromhex('0001080006040002') + \
                    PEER_MAC + PEER_IP + MAC + IP
            return None
        assert frame[12:14] == b'\x08\x00' and checksum(frame[14:34]) == 0
        if frame[23] == 1:
            assert frame[34:36] == b'\x00\x00' and checksum(frame[34:]) == 0
            assert frame[38:] == b'\x12\x34\x00\x01C6 station'
            self.pings += 1
            return None
        if frame[23] == 6:
            source, destination, sequence, ack, offset, flags = struct.unpack_from('!HHIIBB', frame, 34)
            assert destination == 2469
            assert checksum(IP + PEER_IP + struct.pack('!BBH', 0, 6, len(frame) - 34) + frame[34:]) == 0
            data = frame[34 + (offset >> 4) * 4:]
            if flags & 2:
                self.tcp_sequence[source] = 10000 + source
                return tcp(2469, source, self.tcp_sequence[source], sequence + 1, 0x12)
            if data:
                self.tcp_echoes += 1
                reply = tcp(2469, source, self.tcp_sequence[source] + 1, sequence + len(data), 0x18, data)
                self.tcp_sequence[source] += len(data)
                return reply
            return None
        assert frame[23] == 17
        source, destination, size, _ = struct.unpack_from('!4H', frame, 34)
        data = frame[42:34 + size]
        if destination == 2469:
            self.echoes += 1
            return udp(2469, source, data)
        if destination == 53:
            self.dns += 1
            assert data[2:6] == b'\x01\x00\x00\x01'
            reply = data[:2] + bytes.fromhex('81800001000100000000') + data[12:]
            reply += bytes.fromhex('c00c000100010000003c0004') + PEER_IP
            return udp(53, source, reply)
        assert destination == 67 and source == 68
        if not self.dhcp:
            return None
        assert data[:3] == b'\x01\x01\x06' and data[28:34] == MAC
        assert data[236:240] == bytes.fromhex('63825363')
        options = {}
        offset = 240
        while offset < len(data) and data[offset] != 255:
            kind = data[offset]
            offset += 1
            if kind:
                length = data[offset]
                options[kind] = data[offset + 1:offset + 1 + length]
                offset += length + 1
        kind = options[53][0]
        if kind == 7:  # DHCP RELEASE during IpClose has no server reply.
            self.releases += 1
            return None
        assert kind in (1, 3), kind
        self.offers += kind == 1
        self.acks += kind == 3
        response = bytearray(240)
        response[:4] = b'\x02\x01\x06\x00'
        response[4:8] = data[4:8]
        response[16:20] = IP
        response[20:24] = PEER_IP
        response[28:44] = data[28:44]
        response[236:240] = data[236:240]
        response += bytes((53, 1, 2 if kind == 1 else 5, 54, 4)) + PEER_IP
        response += b'\x33\x04' + struct.pack('!I', 3600)
        response += bytes.fromhex('0104ffffff000304c0a801010604') + PEER_IP + b'\xff'
        return udp(67, 68, response, True)

    def exchange(self, deferred=False):
        for _ in range(32):
            count = self.m.get('test_ip_count')
            if not count:
                return
            sizes = struct.unpack('<16I', self.m.read('test_ip_lengths', 64))
            frames = self.m.read('test_ip_tx', 16 * 1514)
            self.m.put('test_ip_count', 0)
            for i in range(count):
                reply = self.reply(frames[i * 1514:i * 1514 + sizes[i]])
                if reply and self.m.get('test_rx'):
                    if deferred:
                        count = self.m.get('test_ip_radio_count')
                        assert count < 16
                        self.m.cpu.mem_write(self.m.symbols['test_ip_radio_frames'] + count * 1514, bytes(reply))
                        self.m.cpu.mem_write(self.m.symbols['test_ip_radio_lengths'] + count * 4,
                                             struct.pack('<I', len(reply)))
                        self.m.put('test_ip_radio_count', count + 1)
                    else:
                        self.receive(reply)
        raise AssertionError('packet exchange did not settle')

    def pump(self, milliseconds):
        self.exchange()
        for _ in range((milliseconds + 9) // 10):
            self.m.call('test_ip_tick', 10)
            self.exchange()

    def ready(self):
        for _ in range(6000):
            self.pump(10)
            if self.m.call('test_ip_state') & 1:
                assert self.m.call('test_ip_address') == 1
                assert self.m.read('test_ip_data', 4) == IP
                return
        raise AssertionError('DHCP did not become ready within 60 modeled seconds')


def check(elf):
    m = station.Machine(elf)
    peer = Peer(m)
    assert m.call('test_ip_start') == 1 and m.call('test_ip_state') == 12
    peer.pump(100)
    assert peer.offers == peer.acks == 0
    for cycle in range(3):
        assert m.call('test_ip_link', 1) == 0
        peer.ready()
        assert m.call('test_ip_state') == 31
        assert peer.offers and peer.acks
        # Reply delivery requires foreground radio work while Init waits.
        # Run both numeric TCP and DNS+TCP; neither gets direct RX injection.
        for dns in (0, 1):
            assert peer.blocking_call('test_ip_tcp_open', dns) == 1, \
                'TCP/DNS open stalled with pending foreground radio replies'
            data = bytes((i * 7 + cycle) & 255 for i in range(257))
            m.cpu.mem_write(m.symbols['test_ip_packet'], data)
            assert peer.blocking_call('test_ip_tcp_send', len(data)) == len(data)
            peer.pump(100)
            assert m.call('test_ip_tcp_read') == len(data)
            assert m.read('test_ip_data', len(data)) == data
        assert m.call('test_ip_udp_open') == 1
        for size in (1, 63, 64, 127, 128, 511, 1472):
            data = bytes((i * 13 + cycle) & 255 for i in range(size))
            m.cpu.mem_write(m.symbols['test_ip_packet'], data)
            assert m.call('test_ip_udp_send', size) == size
            peer.pump(100)
            assert m.call('test_ip_udp_read') == size
            assert m.read('test_ip_data', size) == data
        ping = bytearray(b'\x08\x00\x00\x00\x12\x34\x00\x01C6 station')
        struct.pack_into('!H', ping, 2, checksum(ping))
        peer.receive(ipv4(1, ping))
        peer.pump(100)
        assert peer.pings == cycle + 1
        assert m.call('test_ip_link', 0) == 0
        peer.pump(100)
        assert m.call('test_ip_state') == 12
        assert m.call('test_ip_udp_connected') == 0
        assert m.call('test_ip_udp_send', 1) == 0
    # Association without a DHCP server must not publish an IP address.
    peer.dhcp = False
    assert m.call('test_ip_link', 1) == 0
    peer.pump(30000)
    assert m.call('test_ip_state') == 30
    peer.dhcp = True
    peer.ready()
    assert m.call('test_ip_close') == 1 and m.call('test_ip_state') == 0
    peer.exchange()  # The radio has unregistered RX; late replies are dropped.
    assert m.call('test_ip_start') == 1
    assert m.call('test_ip_link', 1) == 0
    peer.ready()
    assert m.call('test_ip_close') == 1 and m.call('test_ip_state') == 0
    peer.exchange()
    events = struct.unpack('<5I', m.read('test_ip_events', 20))
    assert events[0] == 2 and events[3] == 5 and events[4] == 3
    assert peer.echoes == 21 and peer.dns >= 1 and peer.tcp_echoes == 6
    print('C6 public station -> notifications -> frames -> lwIP: DHCP, 21 UDP echoes, '
          'DNS, 6 TCP echoes with deferred radio RX, 3 ICMP replies, reconnect, '
          'DHCP recovery and close/reinit PASS', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prefix', default='riscv-none-elf-')
    parser.add_argument('--package', type=Path, default=ROOT.parent / 'external/esp32-wifi')
    parser.add_argument('--lwip', type=Path, default=ROOT.parent / 'external/lwip')
    args = parser.parse_args()
    sources = sorted((args.lwip / 'src/core').glob('*.c'))
    sources += sorted((args.lwip / 'src/core/ipv4').glob('*.c'))
    sources += [args.lwip / 'src/netif/ethernet.c', ROOT / 'src/net/ip_lwip.cpp',
                ROOT / 'tests/esp32/wifi_ip_test.cpp',
                ROOT / 'RISCV/Espressif/src/wifi_device_esp32c6.cpp',
                ROOT / 'RISCV/Espressif/src/wifi_request_esp32c6.cpp']
    flags = ['-I' + str(ROOT / 'tests/net/hostport'),
             '-I' + str(ROOT / 'include/net/lwip'), '-I' + str(args.lwip / 'src/include')]
    with tempfile.TemporaryDirectory(prefix='c6-wifi-ip-') as tmp:
        for opt in ('-O0', '-Os'):
            elf = station.build(Path(tmp), args.prefix, args.package, opt,
                                extra_sources=sources, extra_flags=flags, extra_roots=HOOKS)
            print(opt, flush=True)
            check(elf)


if __name__ == '__main__':
    main()
