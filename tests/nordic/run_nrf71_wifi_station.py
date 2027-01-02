#!/usr/bin/env python3
"""Drive the WifiStationDemo Cortex-M33 images with a firmware and access point model.

Build Debug and Release first. Requires Unicorn 2, pyelftools and cryptography.
The application, driver, WPA2 exchange and IP stack execute from the ELF.
The model supplies radio events, AES block results and a fixed RNG sequence.
"""
import argparse
from pathlib import Path
import struct
import sys

from cryptography.hazmat.primitives.ciphers import Cipher, algorithms, modes
from unicorn import UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE

from run_nrf71_crypto import CM, RNG, PK, ENABLE, CryptoBoard
from run_nrf71_wifi import WifiBoard, STA, CFG, RECORDS, TX, LIMIT, INIT, SCAN, DONE, words, umac

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'net'))
import run_wifi_wpa as ap
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'esp32'))
import wifi_protocol_peer as peer

peer.MAC = ap.STA

KMU, PAGE3, TIME = 0x50049000, 0x5004E58C, 0x500E2720
NETWORK = CFG + 20
AUTH, ASSOC, DEAUTH, NEW_KEY, AUTHORIZE, ABORT = 2, 3, 4, 6, 21, 50
AUTH_REPLY, ASSOC_REPLY, LEAVE, KEY_STATUS = 261, 262, 264, 305
TX_FRAME, TX_DONE, RX_FRAME, ON, OFF = 1, 2, 3, 4, 5
EAPOL, IPV4, BROADCAST = b'\x88\x8e', b'\x08\x00', b'\xff' * 6
PTK, GTK, IGTK = 0x28400010, 0x28400090, 0x28400030
READY = (1, 1, 1, 0, 0)


class Station(WifiBoard):
	def __init__(self, mode, pmf=False, sha256=False, example='WifiStationDemo'):
		super().__init__(mode, example=example)
		self.mac = ap.STA
		self.frequency = 5220
		self.write(0xFFCC00, int.from_bytes(ap.STA[3:], 'big'))
		self.write(0xFFCC04, int.from_bytes(ap.STA[:3], 'big'))
		self.words = 0
		self.fail_after = None
		self.write(CM + 0x400, 0x671)
		self.write(PK + 0x18, 0x01F30200)
		self.cpu.hook_add(UC_HOOK_MEM_READ, self.fifo, begin=RNG + 0x80, end=RNG + 0xFF)
		self.cpu.hook_add(UC_HOOK_MEM_WRITE, self.accelerator, begin=CM, end=PK + 8)
		self.cpu.hook_add(UC_HOOK_MEM_WRITE, self.kmu, begin=KMU, end=KMU + 12)
		self.slots = {128: (b'', 0, 0)}
		self.installed = {}
		self.keys = []
		self.tx = []
		self.pmf = pmf
		self.sha256 = sha256
		self.rsn = ap.rsn(sha256=sha256, pmf=pmf)
		self.pmk = ap.pmk().hex().encode()
		self.cpu.mem_write(NETWORK, ap.SSID)
		self.cpu.mem_write(NETWORK + 33, self.pmk)
		self.cpu.mem_write(NETWORK + 106, bytes([pmf, 4]))

	fifo = CryptoBoard.fifo

	def accelerator(self, cpu, access, addr, size, value, user):
		if addr != CM + 0x38:
			CryptoBoard.task(self, cpu, access, addr, size, value, user)
			return
		assert self.read(ENABLE) & 1 and value == 3
		fetch = self.read(CM)
		blocks = []
		for count, tag in [(4, 0x11), (16, 0x811), (16, 0x21)]:
			ptr, fetch, length, actual = struct.unpack('<4I', cpu.mem_read(fetch, 16))
			assert (length, actual) == (0x20000000 | count, tag)
			blocks.append(bytes(cpu.mem_read(ptr, count)))
		ptr, end, length, tag = struct.unpack('<4I', cpu.mem_read(self.read(CM + 0x10), 16))
		assert (fetch, end, length, tag) == (1, 1, 0x20000010, 0x20)
		config = int.from_bytes(blocks[0], 'little')
		assert config in (0x100, 0x101)
		aes = Cipher(algorithms.AES(blocks[1]), modes.ECB())
		op = aes.decryptor() if config & 1 else aes.encryptor()
		cpu.mem_write(ptr, op.update(blocks[2]) + op.finalize())

	def kmu(self, cpu, access, addr, size, value, user):
		slot = self.read(KMU + 0x500)
		assert 128 <= slot < 180 and self.read(PAGE3) & 2 and value == 1
		if addr == KMU + 12:
			if slot in self.slots:
				self.write(KMU + 0x508, self.slots[slot][2])
				self.write(KMU + 0x110, 1)
			else:
				self.write(KMU + 0x10c, 1)
		elif addr == KMU:
			assert slot not in self.slots
			source = self.read(KMU + 0x504)
			key, policy, dest, metadata = struct.unpack('<16sIII', cpu.mem_read(source, 28))
			assert policy == 1 and metadata in (0x102f, 0x2f, 0x1f)
			if self.fault == 'second' and metadata == 0x2f:
				self.write(KMU + 0x10c, 1)
				return
			self.slots[slot] = (key[::-1], dest, metadata)
			self.write(KMU + 0x100, 1)
		elif addr == KMU + 4:
			key, dest, _ = self.slots[slot]
			assert dest in (PTK, PTK + 16, GTK, GTK + 16, IGTK)
			self.installed[dest] = key
			self.write(KMU + 0x104, 1)
		else:
			assert addr == KMU + 8 and slot != 128
			del self.slots[slot]
			self.write(KMU + 0x108, 1)

	def transmit(self, index, frame, buf):
		self.tx.append((index, frame, buf))

	def station_command(self, kind, cmd, data, size):
		if kind == 0 and cmd == INIT:
			# No outstanding transmit descriptors survive a radio restart.
			self.tx.clear()
		if kind == 2:
			assert cmd == TX_FRAME and size == 67 and self.read(data + 4) == 55
			assert self.cpu.mem_read(data + 48, 1) == b'\x01'
			index = self.cpu.mem_read(data + 9, 1)[0]
			length, buf = struct.unpack('<HI', self.cpu.mem_read(data + 49, 6))
			assert index < 4 and TX <= buf <= LIMIT - length
			frame = bytes(self.cpu.mem_read(buf, length))
			assert self.cpu.mem_read(data + 16, 12) == frame[:12]
			assert self.cpu.mem_read(data + 28, 2) == frame[12:14][::-1]
			self.transmit(index, frame, buf)
			return True
		if kind != 3:
			return False
		if cmd == SCAN and self.read(data + 36) == 1:
			self.db = self.read(data + 40)
			assert TX <= self.db <= LIMIT - 8192
			assert self.read(data + 44) == 8192
			assert self.cpu.mem_read(data + 48, 3) == bytes([0, 0, 1])
			assert self.ssid(data + 51) == ap.SSID
		elif cmd == AUTH:
			assert size == 2123 and self.read(data + 36) == 12 and self.read(data + 40) == self.frequency
			assert self.ssid(data + 583) == ap.SSID and self.cpu.mem_read(data + 1478, 6) == ap.AP
			assert self.cpu.mem_read(data + 1498, 6) == b'\0\x04IEEE'
		elif cmd == ASSOC:
			assert size == 791 and self.read(data + 44) == self.frequency and self.ssid(data + 126) == ap.SSID
			assert self.cpu.mem_read(data + 114, 6) == ap.AP
			assert self.read(data + 108) & (1 << 16)
			length = int.from_bytes(self.cpu.mem_read(data + 159, 2), 'little')
			self.station_rsn = bytes(self.cpu.mem_read(data + 161, length))
			assert self.station_rsn[:2] == bytes([48, length - 2])
			assert self.station_rsn[2:20] == self.rsn[2:20]
		elif cmd == NEW_KEY:
			assert size == 594 and self.read(data + 44) in (0xfac04, 0xfac06)
			index = self.cpu.mem_read(data + 574, 1)[0]
			assert index in (0, 1, 4) and self.read(PAGE3) == 0
			assert self.slots == {128: (b'', 0, 0)}
			if index == 0:
				assert self.cpu.mem_read(data + 575, 6) == ap.AP
			if index == 4:
				self.igtk_cmd = data - 12
			self.keys.append(index)
		elif cmd == AUTHORIZE:
			assert self.keys == ([0, 1, 4] if self.pmf else [0, 1])
			assert self.cpu.mem_read(data + 325, 8) == words(2, 2)
			assert self.cpu.mem_read(data + 429, 6) == ap.AP
		elif cmd == DEAUTH:
			assert self.cpu.mem_read(data + 44, 6) == ap.AP
		elif cmd != ABORT:
			return False
		return True

	def ssid(self, addr):
		return self.cpu.mem_read(addr + 1, self.cpu.mem_read(addr, 1)[0])

	def dispatch(self, kind, payload):
		self.reply(kind, payload)
		self.interrupt()
		self.drain()

	def begin(self, auto=False):
		network = bytes(self.cpu.mem_read(NETWORK, 108))
		if not auto:
			self.cpu.mem_write(NETWORK, bytes(108))
		assert self.call('WifiInit', self.sta, CFG)
		if not auto:
			self.cpu.mem_write(NETWORK, network)
			assert self.call('WifiConnect', self.sta, NETWORK)
		assert self.commands[-1] == (3, SCAN)

	def entry(self, ssid=ap.SSID, addr=ap.AP, freq=5220, rssi=-53, rsn=None, beacon=False):
		ies = bytes([0, len(ssid)]) + ssid + (self.rsn if rsn is None else rsn)
		result = bytearray(106)
		struct.pack_into('<I', result, 44, freq)
		struct.pack_into('<HHIi6sII', result, 80, 100, 0x11, 2, rssi * 100, addr,
						 0 if beacon else len(ies), len(ies) if beacon else 0)
		return bytes(result) + ies

	def found(self, *entries):
		self.cpu.mem_write(self.db, b''.join(entries))
		self.dispatch(3, umac(DONE, 0, 1, len(entries), self.db))

	def management(self, event, status=0):
		code = {AUTH_REPLY: 0xb0, ASSOC_REPLY: 0x10, LEAVE: 0xc0}[event]
		frame = bytes([code]) + bytes(3) + self.mac + ap.AP * 2 + bytes(2)
		if event == AUTH_REPLY:
			frame += struct.pack('<HHH', 0, 2, status)
		elif event == ASSOC_REPLY:
			frame += struct.pack('<HHH', 0x11, status, 1)
		else:
			frame += struct.pack('<H', status)
		self.dispatch(3, umac(event) + bytes(24) + words(len(frame)) + frame)

	def linked(self):
		self.sym['LinkUp'] = self.read(self.sta + 96)
		return self.call('LinkUp', self.sta)

	def associate(self):
		self.found(self.entry(ssid=b'Other'), self.entry(rsn=ap.rsn(pairwise=2), rssi=-30),
				   self.entry(addr=b'\x02\xff\xaa\xbb\xcc\xdd', freq=2412, rssi=-89),
				   self.entry(freq=self.frequency))
		assert self.commands[-1] == (3, AUTH), self.commands
		self.management(AUTH_REPLY)
		assert self.commands[-1] == (3, ASSOC)
		self.management(ASSOC_REPLY)
		assert not self.linked()

	def carrier(self, state):
		self.dispatch(2, words(state, 12, 0))

	def rx_info(self, index, payload, proto, variant, src, dest):
		dest = dest or self.mac
		header = b'\x08\x02\x00\x00' + dest + ap.AP + src + b'\0\0'
		buf = b'\xaa\xaa\x03\0\0\0' + proto + bytes(payload)
		if variant:
			buf = dest + src + struct.pack('!H', len(buf)) + buf
		if variant != 2:
			buf = header + buf
		assert len(buf) <= 2048
		self.cpu.mem_write(self.buffers[index], buf)
		return struct.pack('<HHB12x', index, len(buf), variant)

	def rx_event(self, records):
		count = len(records)
		assert 0 < count <= len(self.buffers)
		desc = struct.pack('<IIhBBBBBBHh', RX_FRAME, 20 + 17 * count, 0, 0, 0, 0,
						   count, 0, 24, self.frequency, -53)
		return desc + b''.join(records)

	def packet(self, payload, proto=EAPOL, variant=0, src=ap.AP, dest=None):
		info = self.rx_info(2, payload, proto, variant, src, dest)
		self.dispatch(2, self.rx_event([info]))
		assert self.recycled[-1] == 2

	def tx_done(self, index, success=True):
		return (words(TX_DONE, 27) + bytes([index, 1]) + bytes(12) +
				words(54000) + bytes([0 if success else 1]))

	def sent(self, index, success=True):
		self.dispatch(2, self.tx_done(index, success))

	def eapol(self):
		index, frame, _ = self.tx.pop(0)
		assert index == 0 and frame[:14] == ap.AP + self.mac + EAPOL
		return frame[14:]

	def exchange(self, retry=False):
		nonce = bytes(range(32, 64))
		self.packet(ap.frame(0x88, 1, nonce, sha256=self.sha256))
		m2 = self.eapol()
		keys = ap.ptk(ap.pmk(), nonce, m2[17:49], self.sha256)
		ap.check_reply(m2, 0x108, 1, keys, self.sha256, self.station_rsn)
		self.sent(0)
		gtk = bytes(range(0xa0, 0xb0))
		igtk = bytes(range(0x10, 0x20))
		data = self.rsn + ap.gtk_kde(gtk)
		if self.pmf:
			data += ap.igtk_kde(igtk)
		m3 = ap.frame(0x13c8, 2, nonce, ap.wrapped(keys[16:32], data), keys[:16], self.sha256)
		self.packet(m3)
		ap.check_reply(self.eapol(), 0x308, 2, keys, self.sha256)
		assert not self.keys and not self.linked()
		if retry:
			self.sent(0, False)
			assert not self.keys and not self.linked()
			self.packet(ap.frame(0x13c8, 3, nonce, ap.wrapped(keys[16:32], data), keys[:16], self.sha256))
			ap.check_reply(self.eapol(), 0x308, 3, keys, self.sha256)
		self.hold = self.pmf
		self.sent(0)
		self.hold = False
		if self.fault:
			return
		assert self.installed[PTK] == keys[32:] and self.installed[GTK] == gtk
		assert self.installed[PTK + 16] == self.installed[GTK + 16] == bytes(16)
		if self.pmf:
			assert self.installed[IGTK] == igtk
			ack = next(a for a, addr in self.acks if addr == self.igtk_cmd)
			self.write(ack, self.igtk_cmd + 4)
			self.sym['PollLink'] = self.read(self.sta + 100)
			self.call('PollLink', self.sta)
			assert igtk in self.cpu.mem_read(self.igtk_cmd, 594)
			for ack, addr in self.acks:
				self.write(ack, addr)
			self.call('PollLink', self.sta)
			assert self.cpu.mem_read(self.igtk_cmd, 594) == bytes(594)
		assert self.commands[-1] == (3, AUTHORIZE), self.commands


def selection(mode):
	b = Station(mode, pmf=True)
	network = bytes(b.cpu.mem_read(NETWORK, 108))
	b.cpu.mem_write(NETWORK, bytes(108))
	assert b.call('WifiInit', STA, CFG)
	before = len(b.commands)
	for offset, value in ((0, bytes(1)), (0, b'x' * 33), (33, b'short\0'), (33, b'Z' * 64),
						  (98, BROADCAST + bytes([44, 1])), (104, bytes([15])), (107, bytes(1))):
		b.cpu.mem_write(NETWORK, network)
		b.cpu.mem_write(NETWORK + offset, value)
		assert not b.call('WifiConnect', STA, NETWORK)
		assert b.status()[3] == 9 and len(b.commands) == before
	b.cpu.mem_write(NETWORK, network)
	b.cpu.mem_write(NETWORK + 98, ap.AP + bytes([44, 1]))
	assert b.call('WifiConnect', STA, NETWORK)
	b.found(b.entry(addr=b'\x02\x10\x11\x12\x13\x14', rssi=-19),
			b.entry(freq=2412, rssi=-23), b.entry(rsn=ap.rsn(), rssi=-31))
	assert b.status()[3] == 11 and not b.linked()
	assert b.call('WifiConnect', STA, NETWORK)
	b.found(b.entry())
	assert b.commands[-1] == (3, AUTH)
	assert b.call('WifiClose', STA)
	b.stopped()
	print(mode, 'credential validation, BSSID, channel and required PMF selection PASS')


def connection(mode):
	b = Station(mode)
	b.cpu.mem_write(NETWORK + 33, ap.PASSWORD.encode().ljust(65, bytes(1)))
	b.begin()
	# PBKDF2 uses 4096 iterations per block with the application SHA-1 code.
	b.instruction_limit = 2200000000
	b.associate()
	b.instruction_limit = 12000000
	b.carrier(ON)
	assert not b.status()[2]
	b.exchange()
	assert b.status() == READY
	assert b.call('WifiDisconnect', STA)
	assert b.commands[-1] == (3, DEAUTH) and not b.status()[2]
	assert b.call('WifiClose', STA)
	b.stopped()
	print(mode, 'passphrase, association, four-way handshake, key transfer and disconnect PASS')


def frames(mode):
	b = Station(mode, pmf=True, sha256=True)
	b.begin()
	b.associate()
	b.packet(b'not admitted', IPV4)
	assert not b.call('DeviceIntrfRx', STA, 0, RECORDS, 1514)
	b.exchange(retry=True)
	assert not b.status()[2] and not b.call('DeviceIntrfTx', STA, 0, RECORDS, 14)
	b.carrier(ON)
	assert b.status() == READY
	packet = ap.AP + ap.STA + IPV4 + bytes(1500)
	b.cpu.mem_write(RECORDS, packet)
	assert not b.call('DeviceIntrfTx', STA, 0, RECORDS, 1515)
	for i in range(3):
		assert b.call('DeviceIntrfTx', STA, 0, RECORDS, 1514) == 1514
		assert b.tx[-1][1] == packet
	assert not b.call('DeviceIntrfTx', STA, 0, RECORDS, 1514)
	assert len({addr for _, _, addr in b.tx}) == 3
	b.cpu.mem_write(RECORDS, bytes(1514))
	for index, frame, buf in b.tx:
		assert b.cpu.mem_read(buf, 1514) == frame
		b.sent(index)
	b.sym['Rate'] = b.read(STA + 40)
	assert b.call('Rate', STA) == 54000000
	for variant in range(3):
		data = bytes([variant]) * 1500
		b.packet(data, IPV4, variant)
		assert b.call('DeviceIntrfRx', STA, 0, RECORDS, 1514) == 1514
		assert b.cpu.mem_read(RECORDS, 1514) == ap.STA + ap.AP + IPV4 + data
	b.packet(b'wrong address', IPV4, dest=ap.AP)
	b.packet(b'bad type', IPV4, variant=3)
	assert not b.call('DeviceIntrfRx', STA, 0, RECORDS, 1514)
	b.carrier(OFF)
	assert not b.status()[2] and not b.call('Rate', STA)
	assert b.call('WifiClose', STA)
	b.stopped()
	print(mode, 'PSK-SHA256, PMF, key cleanup, message 4 retry, transmit limits, MPDU and A-MSDU receive PASS')


def reconnect(mode):
	b = Station(mode)
	b.begin(auto=True)
	b.associate()
	b.carrier(ON)
	b.exchange()
	assert b.status() == READY and b.linked()
	b.management(LEAVE, 4)
	assert not b.linked()
	b.sym['PollLink'] = b.read(STA + 100)
	before = len(b.commands)
	b.write(TIME, 1999999)
	b.call('PollLink', STA)
	assert len(b.commands) == before
	b.write(TIME, 2000000)
	b.call('PollLink', STA)
	assert b.commands[-1] == (3, SCAN)
	b.keys.clear()
	b.installed.clear()
	b.associate()
	b.exchange()
	b.carrier(ON)
	assert b.status() == READY and b.linked()
	b.dispatch(3, umac(KEY_STATUS, 0xffffffff))
	assert b.status()[3] == 16 and not b.linked()
	assert b.call('WifiClose', STA)
	b.stopped()
	print(mode, 'deauthentication, rejoin, firmware key refusal and link loss PASS')


def failures(mode):
	b = Station(mode)
	b.begin(auto=True)
	b.sym['PollLink'] = b.read(STA + 100)
	b.cpu.mem_write(NETWORK, bytes(108))
	b.found(b.entry(rsn=ap.rsn(pairwise=2)))
	assert b.status()[3] == 11 and b.commands[-1] == (3, SCAN)
	for i, seconds in enumerate((2, 6, 14, 30, 62, 122, 182)):
		before = len(b.commands)
		b.write(TIME, seconds * 1000000 - 1)
		b.call('PollLink', STA)
		assert len(b.commands) == before
		b.write(TIME, seconds * 1000000)
		b.call('PollLink', STA)
		assert len(b.commands) == before + 1 and b.commands[-1] == (3, SCAN)
		if i == 0:
			entry = bytearray(b.entry())
			struct.pack_into('<I', entry, 98, 0xffffffff)
			b.found(bytes(entry))
			assert b.status()[3] == 11
		elif i < 6:
			b.found()
	b.found(b.entry(beacon=True))
	b.management(AUTH_REPLY, 13)
	assert b.status()[3] == 12
	b.write(TIME, 242000000)
	b.call('PollLink', STA)
	b.found(b.entry())
	b.management(AUTH_REPLY)
	b.management(ASSOC_REPLY, 17)
	assert b.status()[3] == 13
	b.write(TIME, 302000000)
	b.call('PollLink', STA)
	b.associate()
	b.write(TIME, 312000000)
	b.call('PollLink', STA)
	assert b.status()[3] == 15 and not b.status()[2]
	assert b.call('WifiClose', STA)
	assert b.pmk not in b.cpu.mem_read(0x20000000, 0x60000)
	b.stopped()
	print(mode, 'result bounds, association refusal, timeout, retry from 2 to 60 seconds PASS')


def key_error(mode):
	b = Station(mode)
	b.begin()
	b.associate()
	b.carrier(ON)
	b.fault = 'second'
	b.exchange()
	assert b.status() == (1, 1, 0, 16, 0)
	assert not b.installed and not b.keys and b.slots == {128: (b'', 0, 0)}
	assert b.read(PAGE3) == 0 and (3, AUTHORIZE) not in b.commands
	assert b.call('WifiClose', STA)
	b.stopped()
	print(mode, 'partial KMU transfer, occupied slot and closed port PASS')


def network(mode):
	b = Station(mode)
	b.run(b.sym['main'], b.sym['AppRun'])
	assert b.commands[-1] == (3, SCAN)
	b.sta = b.read(b.sym['_ZL10s_pIpIntrf'])
	assert b.sta and not b.call('IpReady')
	b.finish([])
	b.interrupt()
	b.drain()
	assert b.call('WifiScanResults', b.sta, 0, RECORDS)
	assert b.call('WifiConnect', b.sta, NETWORK)
	b.associate()
	b.exchange()
	assert not b.tx and not b.call('IpReady')
	b.carrier(ON)
	assert b.status() == READY and b.tx
	server = lease(b)
	for i in range(3):
		frame = peer.echo_request(i, b'IOsonata')
		b.packet(frame[14:], IPV4, i)
		while b.tx:
			index, frame, _ = b.tx.pop(0)
			b.sent(index)
			reply = server.reply(frame)
			if reply:
				b.packet(reply[14:], reply[12:14])
		assert server.replies[-1] == (i, b'IOsonata')
	b.management(LEAVE, 3)
	assert not b.call('IpReady') and not b.status()[2]
	b.call('IpClose')
	assert b.call('WifiClose', b.sta)
	b.stopped()
	print(mode, 'WifiStationDemo startup, DHCP, ARP, ICMP echo and loss of link PASS')


def lease(b):
	server = peer.Peer()
	for tick in range(130):
		while b.tx:
			index, frame, _ = b.tx.pop(0)
			b.sent(index)
			reply = server.reply(frame)
			if reply:
				b.packet(reply[14:], reply[12:14], src=reply[6:12], dest=reply[:6])
		if b.call('IpReady'):
			break
		for index in range(4):
			b.write(TIME + index * 16, (tick + 1) * 100000)
		b.call('IpProcess')
		b.drain()
	assert server.offers == 1 and server.acks == 1
	assert b.call('IpAddress', RECORDS) and b.cpu.mem_read(RECORDS, 4) == peer.IP
	return server


def start_client(mode, name):
	b = Station(mode, example=name)
	# Supply the access point model's credentials in the simulated flash.
	# The managed projects keep the network fields empty.
	b.cpu.mem_write(b.sym['_ZL8s_NetCfg'] + 20, bytes(b.cpu.mem_read(NETWORK, 108)))
	b.run(b.sym['main'], b.sym['AppRun'])
	b.sta = b.read(b.sym['_ZL10s_pIpIntrf'])
	assert b.sta and b.commands[-1] == (3, SCAN) and not b.call('IpReady')
	b.associate()
	b.exchange()
	b.carrier(ON)
	assert b.linked()
	return b, lease(b)


def clients(mode):
	for name in ('MqttDemo', 'CoapDemo'):
		b, _ = start_client(mode, name)
		assert b.call('IpReady')
		b.call('IpClose')
		assert b.call('WifiClose', b.sta)
		b.stopped()
	print(mode, 'MQTT and CoAP startup, automatic join and DHCP PASS')


def http(mode):
	b, server = start_client(mode, 'WifiHttpServer')

	def pump():
		b.call('_ZL4PumpmPv', 0, 0)
		b.drain()

	def send(seq, ack, flags, body=b''):
		packet = peer.tcp(3023, 80, seq, ack, flags, body)
		b.packet(packet[14:], IPV4)
		pump()
		while b.tx and b.tx[0][1][12:14] == b'\x08\x06':
			index, frame, _ = b.tx.pop(0)
			b.sent(index)
			reply = server.reply(frame)
			if reply:
				b.packet(reply[14:], reply[12:14])

	pump()
	send(100, 0, 2)
	index, syn, _ = b.tx.pop(0)
	assert syn[47] == 0x12 and syn[42:46] == struct.pack('!I', 101)
	b.sent(index)
	seq = int.from_bytes(syn[38:42], 'big') + 1
	send(101, seq, 16)
	request = b'GET /hello?name=IOsonata HTTP/1.0\r\n\r\n'
	send(101, seq, 24, request)
	reply = bytearray()
	fin = False
	for i in range(8):
		pump()
		while b.tx:
			index, frame, _ = b.tx.pop(0)
			assert frame[23] == 6 and peer.checksum(frame[14:34]) == 0
			assert peer.checksum(frame[26:34] + struct.pack('!BBH', 0, 6, len(frame) - 34) + frame[34:]) == 0
			assert int.from_bytes(frame[38:42], 'big') == seq + len(reply)
			reply += frame[34 + (frame[46] >> 4) * 4:]
			fin = bool(frame[47] & 1)
			b.sent(index)
		if fin:
			break
	assert fin and reply.startswith(b'HTTP/1.1 200 OK\r\n') and reply.endswith(b'\r\n\r\nHello IOsonata\n')
	send(101 + len(request), seq + len(reply) + 1, 17)
	b.call('IpClose')
	assert b.call('WifiClose', b.sta)
	b.stopped()
	print(mode, 'Wi-Fi HTTP server, TCP connection, GET and response checksums PASS')


if __name__ == '__main__':
	parser = argparse.ArgumentParser(description=__doc__)
	parser.add_argument('--part', choices=('nrf7120e', 'nrf7120'), default='nrf7120e')
	Station.part = 0x7120E if parser.parse_args().part == 'nrf7120e' else 0x71200
	for config in ('Debug', 'Release'):
		for test in (selection, connection, frames, reconnect, failures, key_error, network, clients, http):
			test(config)
