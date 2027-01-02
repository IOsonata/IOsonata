#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2027 I-SYST inc.
"""Run the nRF7120 Wi-Fi examples through the DK UART and GRTC register model.

Build WifiScan, WifiStationDemo, WifiHttpServer, CoapDemo, MqttDemo and
MqttTlsDemo in Debug and Release. With --tls-dir, run only MqttTlsDemo.
Requires Unicorn 2, pyelftools and cryptography. No serial adapter or LAN is used.
"""
import argparse
import json
from pathlib import Path
import ssl
import struct
import time
from unittest.mock import patch

from run_nrf71_wifi import POWER, RX_BELL, SCAN, TX_BELL
from run_nrf71_wifi_station import Station, NETWORK, TIME, ON, OFF, DEAUTH, ap, peer

# Secure GPIO, UARTE20 and GRTC addresses in the nRF7120 and nRF7120E MDK.
PORT4 = 0x500D8800
UART = 0x500C6000
RX_START, RX_STOP, RX_FLUSH, TX_START = UART + 0x28, UART + 0x2C, UART + 0x1C, UART + 0x50
RX_END, RX_TIMEOUT, RX_IDLE, TX_END = UART + 0x14C, UART + 0x124, UART + 0x174, UART + 0x168
RX_PTR, RX_COUNT, RX_AMOUNT = UART + 0x704, UART + 0x708, UART + 0x70C
TX_PTR, TX_COUNT, TX_AMOUNT = UART + 0x73C, UART + 0x740, UART + 0x744
GRTC = 0x500E2000
COMPARE, PENDING, CC = GRTC + 0x100, GRTC + 0x32C, GRTC + 0x520


class Broker:
	"""One MQTT 3.1.1 session with the subscription and echo of MqttDemo."""

	def __init__(self):
		self.topic = None
		self.publish_number = 1
		self.subscribed = False
		self.published = False
		self.acked = False

	def respond(self, packet):
		# Each operation in this example waits for the previous reply.
		assert 2 <= len(packet) < 128 and packet[1] == len(packet) - 2
		body = packet[2:]
		if packet[0] == 0x10:
			assert self.topic is None and body.startswith(b'\0\x04MQTT\x04\x02\0<\0\x16iosnet')
			client = body[12:]
			assert len(client) == 22
			topic = b'iosonata/demo/' + client[6:] + b'/echo'
			self.topic = struct.pack('!H', len(topic)) + topic
			return b'\x20\x02\0\0'
		if packet[0] == 0x82:
			assert self.topic and body[2:] == self.topic + b'\x01'
			self.subscribed = True
			return b'\x90\x03' + body[:2] + b'\x01'
		if packet[0] == 0x32:
			assert self.subscribed and body.startswith(self.topic)
			pos = len(self.topic)
			assert body[pos + 2:] == b'IOsonata MQTT %08x' % self.publish_number
			self.published = True
			# PUBACK and a QoS 1 copy with the broker's packet identifier.
			ack = b'\x40\x02' + body[pos:pos + 2]
			return ack + packet[:pos + 2] + b'\x45\x67' + body[pos + 2:]
		assert self.published and packet == b'\x40\x02\x45\x67'
		self.acked = True
		return b''


class TlsBroker(Broker):
	def __init__(self, directory):
		super().__init__()
		context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
		context.minimum_version = ssl.TLSVersion.TLSv1_3
		context.set_ecdh_curve('prime256v1')
		context.load_cert_chain(directory / 'server.pem', directory / 'server.key')
		context.num_tickets = 0
		self.incoming = ssl.MemoryBIO()
		self.outgoing = ssl.MemoryBIO()
		self.server = context.wrap_bio(self.incoming, self.outgoing, server_side=True)
		self.ready = False

	def respond(self, data):
		self.incoming.write(data)
		try:
			if not self.ready:
				self.server.do_handshake()
				assert self.server.version() == 'TLSv1.3'
				assert self.server.cipher()[0] == 'TLS_AES_128_GCM_SHA256'
				self.ready = True
			while True:
				packet = self.server.read()
				assert packet
				response = super().respond(packet)
				if response:
					assert self.server.write(response) == len(response)
		except ssl.SSLWantReadError:
			pass
		return self.outgoing.read()


def check_packet(frame):
	assert frame[:12] == peer.PEER_MAC + peer.MAC
	assert int.from_bytes(frame[16:18], 'big') == len(frame) - 14
	assert frame[26:34] == peer.IP + peer.PEER_IP
	assert peer.checksum(frame[14:34]) == 0
	pseudo = frame[26:34] + struct.pack('!BBH', 0, frame[23], len(frame) - 34)
	assert peer.checksum(pseudo + frame[34:]) == 0


class HttpPeer(peer.Peer):
	"""HTTP client on the LAN. A request may stop partway through its header."""

	def __init__(self):
		super().__init__()
		self.port = 3023

	def reply(self, frame):
		if frame[12:14] != b'\x08\x00' or frame[23] != 6:
			return super().reply(frame)
		check_packet(frame)
		src, dst, seq, ack, offset, flags = struct.unpack_from('!HHIIBB', frame, 34)
		assert src == 80 and dst == self.port and ack == self.seq
		if flags == 0x12:
			assert self.ack == 0
			self.ack = seq + 1
			return None
		assert flags in (16, 17, 24, 25) and seq == self.ack
		data = frame[34 + (offset >> 4) * 4:]
		self.response.extend(data)
		self.ack += len(data)
		if flags & 1:
			self.ack += 1
			self.done = True
			self.seq += 1
			return peer.tcp(self.port, 80, self.seq - 1, self.ack, 17)
		if data:
			return peer.tcp(self.port, 80, self.seq, self.ack, 16)
		return None

	def request(self, board, request, status=200):
		self.port += 1
		self.seq = 101
		self.ack = 0
		self.done = False
		self.response = bytearray()
		board.receive(peer.tcp(self.port, 80, self.seq - 1, 0, 2))
		board.radio()
		assert self.ack
		body = request + b' HTTP/1.0\r\n'
		if status is not None:
			body += b'Content-Length: 0\r\n\r\n'
		board.receive(peer.tcp(self.port, 80, self.seq, self.ack, 24, body))
		self.seq += len(body)
		board.radio()
		board.tick()
		if status is None:
			assert not self.done and not self.response
			return
		for _ in range(10):
			if self.done:
				break
			board.tick()
		assert self.done and self.response.startswith(b'HTTP/1.1 %d ' % status), self.response
		head, data = self.response.split(b'\r\n\r\n', 1)
		if status == 204:
			assert not data
		else:
			assert b'Content-Length: %d' % len(data) in head.split(b'\r\n')
		return data


class Network(peer.Peer):
	def __init__(self, name, directory):
		super().__init__()
		self.name = name
		self.udp_port = None
		self.port = 8883 if directory else 1883
		self.broker = TlsBroker(directory) if directory else Broker()
		self.sequence = 56000
		self.expected = None

	def reply(self, frame):
		if frame[12:14] != b'\x08\x00' or frame[23] not in (6, 17):
			return super().reply(frame)
		src, dst = struct.unpack_from('!HH', frame, 34)
		if dst in (53, 67):
			if dst == 53:
				labels = self.name.split(b'.')
				query = b''.join(bytes([len(label)]) + label for label in labels)
				assert frame[54:] == query + b'\0\0\x01\0\x01'
			return super().reply(frame)
		check_packet(frame)
		if frame[23] == 17:
			assert dst == 5683
			request = frame[42:]
			assert request[:2] == b'\x48\x01'
			assert request[12:] == b'\x3d\x11' + self.name + b'\x84test'
			assert self.udp_port is None
			self.udp_port = src
			# Piggyback 2.05 Content with the request message ID and token.
			return peer.udp(dst, src, b'\x68\x45' + request[2:12] + b'\xffIOsonata')
		assert dst == self.port
		seq, ack, offset, flags = struct.unpack_from('!IIBB', frame, 38)
		if flags == 2:
			assert self.expected is None
			self.expected = seq + 1
			self.sequence += 1
			return peer.tcp(dst, src, self.sequence - 1, self.expected, 0x12)
		assert flags in (16, 24) and seq == self.expected and ack == self.sequence
		data = frame[34 + (offset >> 4) * 4:]
		if not data:
			return None
		response = self.broker.respond(data)
		self.expected += len(data)
		answer = peer.tcp(dst, src, self.sequence, self.expected, 24 if response else 16, response)
		self.sequence += len(response)
		return answer


class Example(Station):
	def __init__(self, mode, name='WifiStationDemo'):
		super().__init__(mode, example=name)
		self.lan = peer.Peer()
		self.rx_index = 0
		self.hold_tx = False
		self.now = 0
		self.period = 0
		if name not in ('WifiStationDemo', 'WifiScan'):
			self.period = 10000 if name == 'WifiHttpServer' else 20000
			# Supply the test AP in emulated flash only.
			self.cpu.mem_write(self.sym['_ZL8s_NetCfg'] + 20, bytes(self.cpu.mem_read(NETWORK, 108)))
		self.run(self.sym['main'], self.sym['AppRun'])
		assert self.read(UART + 0x524) == 0x10000000
		assert self.read(4 * (16 + 198)) == self.sym['SERIAL20_IRQHandler']
		self.drain()
		if name == 'WifiScan':
			assert self.commands[-1] == (3, SCAN)
			return
		self.sta = self.read(self.sym['_ZL10s_pIpIntrf'])
		assert not self.call('IpReady')
		if name == 'MqttTlsDemo' and not self.read(self.sym['g_NetDemoTlsTrustAnchorCount']):
			assert not self.sta and not self.read(POWER)
		else:
			assert self.sta and self.commands[-1] == (3, SCAN)
		assert self.read(4 * (16 + 228)) == self.sym['GRTC_2_IRQHandler']

	def transmit(self, index, frame, buf):
		if index == 0 or self.hold_tx:
			super().transmit(index, frame, buf)
			return
		# A blocking DNS or TCP connect can consume these events from the
		# IP service before the foreground returns to the event queue.
		self.reply(2, self.tx_done(index))
		response = self.lan.reply(frame)
		if response:
			self.receive(response)

	def receive(self, *frames):
		records = []
		for frame in frames:
			index = self.rx_index
			self.rx_index = (index + 1) % len(self.buffers)
			records.append(self.rx_info(index, frame[14:], frame[12:14], 0, frame[6:12], frame[:6]))
		self.reply(2, self.rx_event(records))

	def radio(self):
		for _ in range(16):
			if not self.read(RX_BELL):
				return
			self.interrupt()
			self.drain()
		raise AssertionError('Wi-Fi mailbox did not drain')

	def tick(self):
		# TimerInit selects GRTC group 2. IP uses compare 4 every 10 ms.
		# Compare 5 serves HTTP every 10 ms or MQTT and CoAP every 20 ms.
		self.now += 10000
		for i in range(4):
			self.write(TIME + 16 * i, self.now)
		pend = 0
		for channel in (4, 5):
			if self.read(CC + 16 * channel) == self.now:
				self.write(COMPARE + 4 * channel, 1)
				pend |= 1 << channel
		assert pend & 16
		assert bool(pend & 32) == bool(self.period and self.now % self.period == 0)
		self.write(PENDING, pend)
		self.call('GRTC_2_IRQHandler')
		self.write(PENDING, 0)
		assert not self.read(COMPARE + 16) and not self.read(COMPARE + 20)
		self.drain()
		self.radio()

	def output(self):
		data = bytearray()
		for _ in range(160):
			if not self.read(TX_START):
				return bytes(data)
			self.write(TX_START, 0)
			length = self.read(TX_COUNT)
			assert 0 < length <= 32
			data.extend(self.cpu.mem_read(self.read(TX_PTR), length))
			self.write(TX_AMOUNT, length)
			self.write(TX_END, 1)
			self.call('SERIAL20_IRQHandler')
			assert not self.read(TX_END)
			self.drain()
		raise AssertionError('UARTE20 transmit FIFO did not drain')

	def enter(self, data):
		while data:
			assert self.read(RX_START)
			self.write(RX_START, 0)
			size = self.read(RX_COUNT)
			assert size == 8
			block, data = data[:size], data[size:]
			self.cpu.mem_write(self.read(RX_PTR), block)
			if len(block) < size:
				# Short commands reach the FIFO after frame timeout and flush.
				self.write(RX_IDLE, 1)
				self.call('SERIAL20_IRQHandler')
				assert self.read(RX_STOP)
				self.write(RX_STOP, 0)
				self.write(RX_TIMEOUT, 1)
				self.call('SERIAL20_IRQHandler')
				assert self.read(RX_FLUSH)
				self.write(RX_FLUSH, 0)
			self.write(RX_AMOUNT, len(block))
			self.write(RX_END, 1)
			self.call('SERIAL20_IRQHandler')
			assert not self.read(RX_END)
		self.drain()

	def wait(self, marker, ticks=30):
		data = self.output()
		for _ in range(ticks):
			if marker in data:
				return data
			self.tick()
			data += self.output()
		assert marker in data, (marker, data)
		return data

	def join(self):
		self.keys.clear()
		self.installed.clear()
		self.associate()
		self.exchange()
		assert not self.call('IpReady')
		self.carrier(ON)
		self.radio()
		assert self.linked()

	def rejoin(self, lan, old_ip):
		# Drop carrier during an active session. Let IP call PollLink through
		# the normal GRTC interrupts while the access point changes channel.
		start = self.now
		self.carrier(OFF)
		assert not self.linked() and not self.call('IpReady')
		log = self.wait(b'Network down')
		# The first scan finds no AP. The next one finds it on channel 6.
		# Allow one IP link check interval (250 ms) at each deadline.
		for delay in (2000000, 4000000):
			scans = self.commands.count((3, SCAN))
			while self.commands.count((3, SCAN)) == scans:
				assert self.now - start < delay + 250000
				self.tick()
			assert delay <= self.now - start <= delay + 250000
			assert self.commands[-1] == (3, SCAN)
			assert not self.call('IpReady')
			if delay == 2000000:
				self.found()
				start = self.now
		self.lan = lan
		self.frequency = 2437
		self.join()
		# The old lease is no longer available. Expect DHCPREQUEST, NAK,
		# then a new DISCOVER, OFFER, REQUEST and ACK.
		addr = b'.'.join(str(octet).encode() for octet in peer.IP)
		log += self.wait(addr, 1300)
		assert self.call('IpReady') and self.lan.naks == [old_ip]
		assert self.lan.offers == self.lan.acks == 1
		return log


def full_scan(mode):
	records = [(b'%032d' % i, 44, -62, 3) for i in range(1, 33)]
	for name in ('WifiScan', 'WifiStationDemo'):
		b = Example(mode, name)
		b.output()
		# Delay DMA completion until the report exceeds the UART FIFO.
		# Allow for bounded UART retries while the FIFO is full.
		b.instruction_limit = 120000000
		b.finish(records)
		b.radio()
		if name == 'WifiScan':
			report = b.output()
			assert report.startswith(b'Scan complete, 32 APs\r\n')
			assert report.endswith(b'Wi-Fi stopped\r\n')
			b.stopped()
		else:
			report = b.wait(b'Network number (1-32')
			assert report.startswith(b'Scan complete: status=0 found=32\r\n')
		rows = report.split(b'\r\n')[1:33]
		assert len(rows) == 32
		for i, (ssid, _, _, _) in enumerate(records):
			if name == 'WifiScan':
				assert rows[i] == b'02:23:45:67:89:ab ch 44 RSSI -62 security 4 ' + ssid
			else:
				assert rows[i] == b'AP %d: %s channel=44 RSSI=-62 security=4' % (i + 1, ssid)
		print(mode, name, '32 complete UART rows with 32-byte SSIDs PASS')


def console(mode):
	b = Example(mode)
	assert b'Wi-Fi station: WPA2-Personal, DHCP' in b.wait(b'Station started')
	b.finish([(b'Other', 6, -49, 3), (ap.SSID, 44, -52, 3)])
	b.radio()
	scan = b.wait(b'0=type SSID')
	assert b'AP 2: IEEE channel=44 RSSI=-52 security=4' in scan
	b.enter(b'2\r\n')
	assert b'Selected SSID: IEEE' in b.wait(b'Password (not echoed)')
	b.enter(b'short\r\n')
	assert b'short' not in b.wait(b'Password rejected')
	b.enter(b.pmk + b'\r\n')
	assert b.pmk not in b.wait(b'Connecting to IEEE')
	for cycle in (1, 2):
		if cycle == 2:
			b.enter(b'd')
			assert b'Disconnected: reason=3' in b.wait(b'IP down')
			assert b.commands[-1] == (3, DEAUTH) and not b.call('IpReady')
			b.enter(b'r')
			b.wait(b'Connecting to IEEE')
		assert b.commands[-1] == (3, SCAN)
		b.join()
		log = b.wait(b'IPv4 192.168.1.50', 1300)
		assert b'Connected: IEEE channel=44' in log and b.call('IpReady')
		assert b.lan.acks == cycle
		b.receive(peer.echo_request(cycle, b'IOsonata'))
		b.radio()
		assert b.lan.replies[-1] == (cycle, b'IOsonata')
	b.enter(b'q')
	assert b'Station stopped' in b.wait(b'Closed; reset to start again')
	assert not b.call('IpReady')
	assert b.read(CC + 4 * 16) == b.now + 100000
	b.stopped()
	print(mode, 'UARTE20 scan, credentials, DHCP and ping before and after reconnect, close PASS')


def burst(b):
	# Three transmit descriptors carry LAN traffic. Withhold TX_DONE while
	# two groups of three echo requests arrive in one BELLBOARD interrupt.
	expected = [(n, bytes([n]) * (63 + n)) for n in range(6)]
	frames = [peer.echo_request(n, data) for n, data in expected]

	def send():
		before = len(b.recycled)
		b.receive(*frames[:3])
		b.receive(*frames[3:])
		b.radio()
		returned = b.recycled[before:]
		assert len(returned) == len(set(returned)) == 6
		assert len(b.tx) == 3 and {index for index, _, _ in b.tx} == {1, 2, 3}

	b.hold_tx = True
	send()
	for n in range(6):
		assert len(b.tx) == min(3, 6 - n)
		index, frame, buf = b.tx.pop(0)
		assert b.cpu.mem_read(buf, len(frame)) == frame
		assert b.lan.reply(frame) is None
		b.sent(index)
	assert not b.tx and b.lan.replies == expected
	# Leave the second burst in flight when the AP disappears.
	send()
	b.hold_tx = False


def http(mode):
	b = Example(mode, 'WifiHttpServer')
	b.lan = HttpPeer()
	assert b'Waiting for the network' in b.output()
	assert b.read(PORT4 + 0x80 + 4 * 8) & 1
	initial = b.read(PORT4)
	b.join()
	b.wait(b'Open http://192.168.1.50/', 1300)
	assert b'Toggle LED' in b.lan.request(b, b'GET /')
	first = json.loads(b.lan.request(b, b'GET /status'))
	assert first['address'] == '192.168.1.50' and first['link_mbps'] == 54
	assert first['requests'] == 1
	b.lan.request(b, b'GET /led', 405)
	assert b.read(PORT4) == initial
	b.lan.request(b, b'POST /led', 204)
	assert b.read(PORT4) == initial ^ (1 << 8)
	# Lose the link with both server connections waiting for more data.
	for _ in range(2):
		b.lan.request(b, b'GET /hello', None)
	burst(b)
	old_ip = peer.IP
	with patch.object(peer, 'IP', bytes((192, 168, 1, 60))):
		log = b.rejoin(HttpPeer(), old_ip)
		assert b'Open http://192.168.1.60/' in log
		assert not b.tx and not b.lan.replies
		b.receive(peer.echo_request(9, b'new lease'))
		b.radio()
		assert b.lan.replies == [(9, b'new lease')]
		status = json.loads(b.lan.request(b, b'GET /status'))
		assert status['address'] == '192.168.1.60' and status['link_mbps'] == 54
		assert status['requests'] == 3 and status['uptime_ms'] > first['uptime_ms']
		b.lan.request(b, b'POST /led', 204)
		assert b.read(PORT4) == initial
	print(mode, 'Six ICMP replies with delayed TX_DONE, link loss with three transmissions pending PASS')
	print(mode, 'WifiHttpServer page, status, P4.08 and new lease PASS')


def tls_startup(mode):
	b = Example(mode, 'MqttTlsDemo')
	log = b.output()
	if b.sta:
		assert b'Native TLS waiting for UTC' in log
		print(mode, 'MqttTlsDemo with CA, UTC prompt on UARTE20 PASS')
	else:
		assert b'Native TLS configuration missing' in log and b'MQTT not started' in log
		assert not b.writes and TX_BELL not in b.events
		print(mode, 'MqttTlsDemo without CA stops before Wi-Fi startup PASS')


def check_mqtt(b, log, tls):
	assert b'MQTT subscribed:' in log
	if tls:
		assert b.lan.broker.ready and b'TLS 1.3, CA/hostname/time verified' in log
		# ProcessTls runs before MqttTest. The next 20 ms callback
		# transmits the PUBACK accepted by TLS in this pass.
		b.tick()
		b.tick()
	assert b.lan.broker.acked


def client(mode, name, directory=None):
	coap = name == 'CoapDemo'
	host = b'californium.eclipseprojects.io' if coap else b'broker.emqx.io'
	b = Example(mode, name)
	assert b.sta, 'Rebuild MqttTlsDemo with the matching test CA header'
	b.lan = Network(host, directory)
	b.join()
	log = b''
	if directory:
		b.wait(b'Native TLS waiting for UTC')
		b.enter(b'time 0\r\n')
		b.wait(b'UTC command rejected')
		for _ in range(1300):
			if b.call('IpReady'):
				break
			b.tick()
		# The address alone must not start the broker connection.
		assert b.call('IpReady') and b.lan.expected is None
		# The TLS implementation uses software P-256 in the application image.
		b.instruction_limit = 300000000
		b.enter(('time %d\r\n' % time.time()).encode('ascii'))
		log = b.wait(b'TLS UTC set from console')
	if coap:
		done = b'CoAP public GET checked 1 code=2.05 bytes=8 failures=0'
	else:
		done = b'MQTT QoS 1 echo checked 1, failures=0'
	log += b.wait(done, 1500)
	assert b'Wi-Fi IPv4' in log and b'FAIL' not in log and b.call('IpReady')
	assert b.lan.acks == 1 and b.lan.dns == (0 if directory else 1)
	if coap:
		assert b.lan.udp_port
	else:
		check_mqtt(b, log, directory is not None)
	print(mode, name, done.decode('ascii'), 'PASS')

	first = b.lan
	old_ip = peer.IP
	with patch.object(peer, 'IP', old_ip[:3] + bytes([60])):
		lan = Network(host, directory)
		lan.broker.publish_number = 2
		log = b.rejoin(lan, old_ip)
		assert b'checked=1 failures=1' in log, log
		if coap:
			assert b'CoAP FAIL: network down' in log
			# Only the first GET and every tenth GET are printed.
			for _ in range(1500):
				if b.read(b.sym['_ZL9s_Checked']) == 2:
					break
				b.tick()
			assert b.read(b.sym['_ZL9s_Checked']) == 2
			assert b.read(b.sym['_ZL10s_Failures']) == 1
			assert lan.udp_port and lan.udp_port != first.udp_port
		else:
			assert b'MQTT FAIL: network down' in log
			log += b.wait(b'MQTT QoS 1 echo checked 2, failures=1', 3500)
			check_mqtt(b, log, directory is not None)
			assert lan.broker.topic == first.broker.topic
	print(mode, name, 'automatic rejoin on channel 6, new lease and second exchange PASS')


if __name__ == '__main__':
	parser = argparse.ArgumentParser(description=__doc__)
	parser.add_argument('--part', choices=('nrf7120e', 'nrf7120'), default='nrf7120e')
	parser.add_argument('--tls-dir', type=Path, help='Run MqttTlsDemo only with the matching local test certificates')
	args = parser.parse_args()
	Example.part = 0x7120E if args.part == 'nrf7120e' else 0x71200
	if args.tls_dir:
		# Same LAN as the broker address in the MqttTlsDemo DK project.
		peer.IP = bytes((10, 5, 5, 50))
		peer.PEER_IP = bytes((10, 5, 5, 51))
	for config in ('Debug', 'Release'):
		if args.tls_dir:
			client(config, 'MqttTlsDemo', args.tls_dir)
		else:
			full_scan(config)
			console(config)
			http(config)
			client(config, 'MqttDemo')
			client(config, 'CoapDemo')
			tls_startup(config)
