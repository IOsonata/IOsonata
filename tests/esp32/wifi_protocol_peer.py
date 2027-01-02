# SPDX-License-Identifier: MIT
# Copyright (c) 2026 I-SYST inc.
"""Independent test peer for known-credential EAPOL and ordinary IP packets."""
import struct
import hmac

MAC = bytes.fromhex('020304050607')
PEER_MAC = bytes.fromhex('020000000002')
IP = bytes((192, 168, 1, 50))
PEER_IP = bytes((192, 168, 1, 10))


def checksum(data):
    # Pad the checksum input without extending a caller's packet buffer.
    if len(data) & 1:
        data = data + b'\0'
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


# Identifier of the echo requests of echo_request, and of the replies to them
ECHO_ID = 0x4945


def echo_request(sequence, data):
    message = bytearray(struct.pack('!BBHHH', 8, 0, 0, ECHO_ID, sequence) + data)
    struct.pack_into('!H', message, 2, checksum(message))
    return ipv4(1, bytes(message))


def tcp(source, destination, sequence, ack, flags, data=b''):
    packet = bytearray(struct.pack('!HHIIBBHHH', source, destination, sequence, ack,
                                  5 << 4, flags, 8192, 0, 0) + data)
    pseudo = PEER_IP + IP + struct.pack('!BBH', 0, 6, len(packet))
    struct.pack_into('!H', packet, 16, checksum(pseudo + packet))
    return ipv4(6, packet)


class Peer:
    def __init__(self):
        for name in ('offers', 'acks', 'releases', 'echoes', 'pings', 'dns', 'tcp_echoes'):
            setattr(self, name, 0)
        self.replies = []  # (sequence, data) of the replies of the station to echo_request
        self.naks = []  # Addresses refused on DHCPREQUEST
        self.dhcp = True
        self.dhcp_broadcast = True
        self.tcp_sequence = {}

    def reply(self, frame):
        assert frame[6:12] == MAC
        if frame[12:14] == b'\x08\x06':
            if frame[20:22] == b'\x00\x01' and frame[38:42] == PEER_IP:
                return MAC + PEER_MAC + b'\x08\x06' + bytes.fromhex('0001080006040002') + \
                    PEER_MAC + PEER_IP + MAC + IP
            return None
        assert frame[12:14] == b'\x08\x00' and checksum(frame[14:34]) == 0
        if frame[23] == 1 and struct.unpack_from('!H', frame, 38)[0] == ECHO_ID:
            assert frame[34:36] == b'\x00\x00' and checksum(frame[34:]) == 0 and frame[26:30] == IP
            self.replies.append((struct.unpack_from('!H', frame, 40)[0], frame[42:]))
            return None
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
        source, destination, size, udp_checksum = struct.unpack_from('!4H', frame, 34)
        assert size == len(frame) - 34
        assert struct.unpack_from('!H', frame, 16)[0] == len(frame) - 14
        assert udp_checksum != 0
        assert checksum(frame[26:34] + struct.pack('!BBH', 0, 17, size) + frame[34:]) == 0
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
        response = bytearray(240)
        response[:4] = b'\x02\x01\x06\x00'
        response[4:8] = data[4:8]
        response[28:44] = data[28:44]
        response[236:240] = data[236:240]
        if kind == 3 and options.get(50, IP) != IP:
            self.naks.append(options[50])
            response += bytes((53, 1, 6, 54, 4)) + PEER_IP + b'\xff'
            return udp(67, 68, response, True)
        self.offers += kind == 1
        self.acks += kind == 3
        response[16:20] = IP
        response[20:24] = PEER_IP
        response += bytes((53, 1, 2 if kind == 1 else 5, 54, 4)) + PEER_IP
        response += b'\x33\x04' + struct.pack('!I', 3600)
        response += bytes.fromhex('0104ffffff000304c0a801010604') + PEER_IP + b'\xff'
        return udp(67, 68, response, self.dhcp_broadcast)


def packet(info, replay, nonce, data=b'', kck=None):
    body = struct.pack('!BHHQ', 2, info, 16, replay) + nonce + bytes(16 + 8 + 8 + 16) + struct.pack('!H', len(data)) + data
    msg = bytearray(struct.pack('!BBH', 2, 3, len(body)) + body)
    if kck:
        msg[81:97] = hmac.digest(kck, msg, 'sha1')[:16]
    return msg
