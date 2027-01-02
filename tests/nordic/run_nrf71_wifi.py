#!/usr/bin/env python3
"""Exercise the managed WifiScan images with a simulated nRF7120 Wi-Fi core.

Requires Unicorn 2 and pyelftools. Message offsets and IDs are from sdk-nrf
2afeec80, drivers/wifi/nrf71/inc/common/fw_if. The model runs the application
core image. It does not execute LMAC or UMAC ROM or simulate the radio.
"""
import argparse
import struct

from unicorn import UC_HOOK_MEM_WRITE, UC_MEM_WRITE

from run_nrf71_core import Board, P0, SWITCH_PIN, SWITCH_POWER

WICR, READY, PAGE, TIMEOUT = 0x3FD000, 0x5004E400, 0x5004E580, 0x5004E50C
LMAC, UMAC, POWER = 0x48000800, 0x48004800, 0x4800B490
RESET, ASSERT = 0x4809B1A0, 0x4809B1C0
MPC = (0x50041800, 0x50043800)
TX_BELL, RX_BELL, IRQ = 0x40074008, 0x40078100, 120
TX, RX, SPARE, LIMIT = 0x200C0000, 0x200C0800, 0x200C1000, 0x200D0000
RING, TAIL, RING_SIZE = 0x28101000, 0x28100008, 4096
CAPACITY = 2040
BIND = bytes.fromhex('45 6d 31 6c 31 4b 30 72 6e 33 6c 69 34')
MAC = bytes.fromhex('02 23 45 67 89 ab')
STA, CFG, RECORDS, COUNT = 0x20060000, 0x20061000, 0x20062000, 0x20064000
INIT, TUNING, BUFFERS, ADDRESS, IFFLAGS, SCAN = 0, 28, 60, 52, 18, 0
UP, DONE, ABORT = 275, 259, 258


def words(*values):
	return struct.pack('<' + 'I' * len(values), *values)


def umac(event, *values):
	return words(0, 0, event, 0, 1, 0, 0, 0, 0, *values)


class WifiBoard(Board):
	part = 0x7120E

	def __init__(self, mode, fault=None, example='WifiScan'):
		super().__init__(mode, example)
		self.cpu.mem_map(WICR, 0x1000)
		self.cpu.mem_map(0x48000000, 0x100000)
		self.cpu.mem_map(0x28000000, 0x20000)
		self.cpu.mem_map(0x28100000, 0x50000)
		self.cpu.mem_write(WICR, bytes([255]) * 4096)
		self.write(0xFFC31C, self.part)
		self.write(0xFFCC00, 0x6789AB)
		self.write(0xFFCC04, 0x022345)
		self.write(READY, 1)
		self.write(TIMEOUT, 42)
		self.write(RESET, 1)
		self.write(0x50100580, 1 << 4)
		self.cpu.hook_add(UC_HOOK_MEM_WRITE, self.wicr, begin=WICR, end=WICR + 4095)
		self.fault = fault
		self.instruction_limit = 200000000 if fault == 'silent' else 12000000
		self.writes = []
		self.commands = []
		self.buffers = {}
		self.hold = False
		self.acks = []
		self.db = 0
		self.mac = MAC
		self.sta = STA
		self.recycled = []
		self.boot()
		assert self.sym['g_nRF71WifiMem'] == TX
		assert self.read(4 * (16 + IRQ)) == self.sym['BELLBOARD_0_IRQHandler']
		self.cpu.mem_write(CFG + 4, b'00\0')

	def wicr(self, cpu, access, addr, size, value, user):
		assert self.read(PAGE) & 2 and self.read(TIMEOUT) == 1 << 31
		self.writes.append(addr - WICR)

	def event(self, cpu, access, addr, size, value, user):
		super().event(cpu, access, addr, size, value, user)
		if addr == LMAC and value:
			assert self.read(LMAC + 8) == 0x28080000 and self.read(POWER)
			assert self.read(PAGE) == 0 and self.read(TIMEOUT) == 42
			assert self.read(0x500E2510) and self.read(0x50100580) == 0
			for mpc in MPC:
				assert self.read(mpc) & 512 and self.read(mpc + 4) == TX
				assert self.read(mpc + 8) == LIMIT and self.read(mpc + 16) == 3
			assert cpu.mem_read(WICR, 16) == words(0x28080000, 0x28180000, 0x28080172, 0x2818011C)
			assert cpu.mem_read(WICR + 128, 24) == words(TX, 2048, RX, 2048, SPARE, 16384)
			assert cpu.mem_read(self.read(WICR + 256), 16) == words(170, 35, 25, 0)
			self.write(UMAC, 1)
			self.head = 0
			self.write(TAIL, 0)
		elif addr == TX_BELL:
			if self.fault != 'silent':
				self.command()
		elif addr == ASSERT:
			assert not self.read(LMAC) and not self.read(UMAC)

	def post(self, packet):
		start = self.read(RX + 4)
		frame = struct.pack('>Hxx', len(packet)) + packet
		for i, byte in enumerate(frame):
			self.cpu.mem_write(RX + 8 + (start + i) % CAPACITY, bytes([byte]))
		self.write(RX + 4, ((start + len(frame) + 3) & ~3) % CAPACITY)
		self.write(RX_BELL, 1)

	def reply(self, kind, data):
		message = words(12 + len(data), 0, kind) + data
		# Firmware can post TX completion and a reply to that frame before
		# the application has advanced the consumer tail.
		tail = self.read(TAIL)
		remaining = RING_SIZE - self.head
		pad = len(message) > remaining
		start = 0 if pad else self.head
		used = (self.head - tail) % RING_SIZE
		assert used + (remaining if pad else 0) + len(message) < RING_SIZE
		self.head = (start + len(message)) % RING_SIZE
		addr = RING + start
		self.cpu.mem_write(addr, message)
		self.post(words(addr, len(message), 0, TAIL, RING, RING_SIZE, int(pad)))

	def command(self):
		start = self.read(TX)
		end = self.read(TX + 4)
		assert end != start
		length = struct.unpack('>H', self.cpu.mem_read(TX + 8 + start, 2))[0]
		assert end == ((start + length + 7) & ~3) % CAPACITY
		body = bytes(self.cpu.mem_read(TX + 8 + (start + 4 + i) % CAPACITY, 1)[0]
					 for i in range(length))
		self.write(TX, end)
		if length == len(BIND):
			assert body == BIND
			self.post(BIND if self.fault != 'bind' else bytes(length))
			return
		assert length == 28
		addr, size, ack, base, ring, span, pad = struct.unpack('<7I', body)
		assert (base, ring, span, pad) == (0, 0, 0, 0)
		assert TX <= addr < addr + size <= LIMIT and TX <= ack <= LIMIT - 4
		assert not self.read(ack)
		assert self.read(addr) == size and self.read(addr + 4) == 0
		kind = self.read(addr + 8)
		data = addr + 12
		cmd = self.read(data + 8 if kind == 3 else data)
		self.commands.append((kind, cmd))
		if self.hold:
			assert (ack, addr) not in self.acks
			self.acks.append((ack, addr))
		else:
			self.write(ack, addr)
		if self.station_command(kind, cmd, data, size):
			return
		if kind == 0:
			assert self.read(data + 4) == size - 12
			if cmd == INIT:
				assert size == 280 and self.read(data + 42) == self.read(WICR + 256) + 4
				assert self.cpu.mem_read(data + 203, 3) == b'00\x03'
				assert self.read(data + 229) == 32
				assert self.cpu.mem_read(data + 144, 12) == struct.pack('<HH', 2048, 3) * 3
				rf = struct.unpack('<22I', self.cpu.mem_read(data + 46, 88))
				assert all(TX <= a < b < LIMIT for a, b in zip(rf, rf[1:]))
				assert self.cpu.mem_read(rf[2] + 7, 6) == bytes([13, 13, 12] * 2)
				assert self.cpu.mem_read(rf[8], 35) == bytes([31]) * 35
				self.reply(0, words(1, 8))
			else:
				assert cmd == TUNING and size == 260
			return
		assert kind == 3 and self.read(data + 28) == 0
		if cmd == BUFFERS:
			count = self.read(data + 36)
			assert 0 < count <= 9 and size == 52 + 6 * count
			for i in range(count):
				buf, index = struct.unpack('<IH', self.cpu.mem_read(data + 40 + 6 * i, 6))
				assert index < 9 and TX <= buf <= LIMIT - 2048
				self.buffers[index] = buf
				if count == 9:
					assert index == i
				else:
					self.recycled.append(index)
		else:
			assert self.read(data + 16) == 1
			if cmd == ADDRESS:
				assert self.cpu.mem_read(data + 36, 6) == self.mac
			elif cmd == IFFLAGS:
				assert self.read(data + 36) == 1
				self.reply(3, umac(UP, 0xFFFFFFFF if self.fault == 'if' else 0))
			else:
				assert cmd == SCAN and size == 754
				self.db = self.read(data + 40)
				assert TX <= self.db <= LIMIT - 32 * 69
				assert self.read(data + 44) == 32 * 69 and self.read(data + 48) == 1
				assert self.cpu.mem_read(data + 118, 1) == b'\x03'

	def station_command(self, kind, cmd, data, size):
		return False

	def finish(self, records, event=DONE, offset=0):
		for i, (ssid, channel, rssi, security) in enumerate(records):
			rec = self.db + i * 69
			self.cpu.mem_write(rec, struct.pack('<B32s', len(ssid), ssid))
			self.cpu.mem_write(rec + 33, MAC)
			self.write(rec + 43, channel)
			self.write(rec + 48, security)
			self.cpu.mem_write(rec + 56, struct.pack('<Ii', 2, rssi * 100))
		self.reply(3, umac(event, 0, 0, len(records), self.db + offset))

	def interrupt(self):
		assert self.read(RX_BELL)
		self.call('BELLBOARD_0_IRQHandler')
		assert not self.read(RX_BELL)

	def drain(self):
		for i in range(16):
			if not self.call('AppEvtHandlerPending'):
				return
			self.call('AppEvtHandlerExec')
		raise AssertionError('Wi-Fi work did not drain')

	def results(self, capacity):
		self.write(COUNT, capacity)
		assert self.call('WifiScanResults', STA, RECORDS if capacity else 0, COUNT)
		return self.read(COUNT)

	def status(self):
		self.call('WifiStatus', COUNT, self.sta)
		return struct.unpack('<BBBxii', self.cpu.mem_read(COUNT, 12))

	def stopped(self):
		assert not self.read(POWER) and not self.read(LMAC) and not self.read(UMAC)
		assert self.read(0x50100580) == 1 << 4
		assert all(not any(self.cpu.mem_read(mpc, 24)) for mpc in MPC)
		assert not any(self.cpu.mem_read(TX, 62000))
		assert self.read(TIMEOUT) == 42 and self.read(PAGE) == 0


def example(mode):
	b = WifiBoard(mode)
	b.run(b.sym['main'], b.sym['AppRun'])
	assert b.commands[-1] == (3, SCAN)
	assert b.read(0x500C6524) == 0x10000000
	assert (b.read(0x500C6604), b.read(0x500C660C)) == (32, 33)
	b.finish([(b'Test 5G', 44, -62, 9)])
	tail = b.read(TAIL)
	b.interrupt()
	assert b.read(TAIL) == tail and b.read(POWER)
	b.drain()
	assert b.read(TAIL) != tail
	b.stopped()
	print(mode, 'WifiScan boot, interrupt, deferred report and close PASS')


def scan(mode):
	b = WifiBoard(mode)
	assert b.call('WifiInit', STA, CFG), (b.commands, b.writes)
	assert b.commands == [(0, INIT), (0, TUNING), (3, BUFFERS), (3, ADDRESS), (3, IFFLAGS)]
	assert b.status() == (1, 1, 0, 0, 0)
	assert not b.call('WifiInit', STA + 128, CFG)
	assert not b.call('WifiScan', STA + 128)
	assert b.call('WifiScan', STA)
	assert not b.call('WifiScan', STA)
	b.finish([(b'Test 2G', 6, -59, 3), (b'Test 5G', 44, -62, 9)])
	b.interrupt()
	assert b.call('AppEvtHandlerPending')
	b.drain()
	assert b.results(2) == 2
	assert b.cpu.mem_read(RECORDS, 8) == b'Test 2G\0'
	assert b.cpu.mem_read(RECORDS + 33, 6) == MAC
	assert b.cpu.mem_read(RECORDS + 39, 3) == bytes([6, 197, 4])
	assert b.cpu.mem_read(RECORDS + 42 + 39, 3) == bytes([44, 194, 6])
	assert b.call('WifiClose', STA)
	print(mode, 'Wi-Fi initialization and passive scan PASS')


def repeats(mode):
	b = WifiBoard(mode)
	assert b.call('WifiInit', STA, CFG)
	# The command and event queues each wrap after 64 descriptors.
	for i in range(140):
		assert b.call('WifiScan', STA)
		b.finish([(b'x' * 33, 11, -80, 0), (b'y' * 32, 1, -47, 0), (b'z', 44, -71, 1)])
		b.interrupt()
		b.drain()
		assert not b.call('WifiScan', STA)
		if i % 2:
			assert b.results(0) == 0
		else:
			assert b.results(1) == 1
			assert b.cpu.mem_read(RECORDS, 33) == b'y' * 32 + b'\0'
		assert not b.call('WifiScanResults', STA, RECORDS, COUNT)
		assert b.read(COUNT) == 0
	assert b.call('WifiClose', STA)
	b.stopped()
	print(mode, '140 scans, mailbox wrap, result capacity and discard PASS')


def errors(mode):
	b = WifiBoard(mode)
	assert b.call('WifiInit', STA, CFG)
	for code, offset in ((DONE, 4), (ABORT, 0)):
		assert b.call('WifiScan', STA)
		b.finish([], code, offset)
		b.interrupt()
		b.drain()
		assert b.status() == (1, 1, 0, 10, 0)
		assert not b.call('WifiScanResults', STA, 0, COUNT)
	assert b.call('WifiScan', STA)
	b.finish([])
	b.interrupt()
	b.drain()
	assert b.results(1) == 0
	# Never release a firmware ring through a pointer into application RAM.
	b.write(COUNT, 0x12345678)
	b.post(words(RING, 32, 0, COUNT, RING, RING_SIZE, 0))
	b.interrupt()
	b.drain()
	assert b.read(COUNT) == 0x12345678
	assert b.status() == (0, 1, 0, 5, 0)
	assert b.call('WifiClose', STA)
	b.stopped()
	print(mode, 'aborted scan, wrong result address and invalid ring tail PASS')


def queues(mode):
	b = WifiBoard(mode)
	assert b.call('WifiInit', STA, CFG)
	assert b.call('WifiScan', STA)
	# Fill the application queue. Refused Wi-Fi work is retried after the drain.
	for i in range(128):
		if not b.call('AppEvtHandlerQue', 0, 0, b.sym['WifiCheckStatus']):
			break
	assert 0 < i < 127
	b.finish([])
	tail = b.read(TAIL)
	b.interrupt()
	assert b.read(TAIL) == tail
	b.drain()
	assert b.results(0) == 0
	b.hold = True
	for i in range(8):
		assert b.call('WifiScan', STA)
		b.finish([])
		b.interrupt()
		b.drain()
		assert b.results(0) == 0
	assert not b.call('WifiScan', STA)
	ack, addr = b.acks.pop(0)
	b.write(ack, addr + 4)
	assert not b.call('WifiScan', STA)
	b.write(ack, addr)
	assert b.call('WifiScan', STA)
	assert b.acks[-1] == (ack, addr)
	assert b.call('WifiClose', STA)
	b.stopped()
	print(mode, 'queue refusal, late and incorrect command acknowledgements PASS')


def antenna(mode):
	b = WifiBoard(mode)
	b.write(0xFFC340, 0x2C if b.part == 0x7120E else 0x42)  # Erratum 159
	b.write(SWITCH_PIN, 2)  # P0.05 reset value
	assert b.call('WifiInit', STA, CFG)
	assert b.read(SWITCH_POWER) & 3 == 3
	assert b.read(P0 + 8) == 1 << 5 and b.read(SWITCH_PIN) == 3
	assert b.call('WifiClose', STA)

	# MPSL can switch P0.05 between GPIO and ANTSWC during Wi-Fi startup.
	for pin in (0x50000003, 3):
		b.write(SWITCH_PIN, pin)
		b.events.clear()
		assert b.call('WifiInit', STA, CFG)
		assert b.call('WifiClose', STA)
		assert b.read(SWITCH_PIN) == pin and SWITCH_PIN not in b.events
	print(mode, 'Wi-Fi startup and restart preserve the BLE antenna switch PASS')


def restart(mode):
	b = WifiBoard(mode)
	b.write(LMAC, 1)
	b.write(UMAC, 1)
	assert b.call('WifiInit', STA, CFG)
	assert b.events.index(ASSERT) < b.events.index(TX_BELL)
	assert len(b.writes) == 11
	assert b.call('WifiScan', STA)
	b.finish([])
	b.interrupt()
	b.write(RESET, 0)
	assert not b.call('WifiClose', STA)
	assert b.status() == (0, 1, 0, 0, 3)
	assert b.read(POWER) and b.read(TX + 4)
	b.write(RESET, 1)
	assert b.call('WifiClose', STA)
	b.stopped()
	b.writes.clear()
	b.write(0xFFD420, 0x223344)
	b.write(0xFFD424, 0x021133)
	b.mac = bytes.fromhex('02 11 33 22 33 44')
	assert b.call('WifiInit', STA, CFG)
	assert not b.writes
	b.drain()
	assert b.status() == (1, 1, 0, 0, 0)
	assert b.call('WifiClose', STA)
	b.stopped()
	print(mode, 'retained cores, reset timeout, stale work, UICR and unchanged WICR PASS')


def startup_errors(mode):
	for fault, code in (('bind', 4), ('if', 7), ('mram', 2), ('rom', 2), ('ram', 1)):
		b = WifiBoard(mode, fault)
		if fault == 'mram':
			b.write(READY, 0)
		if fault == 'rom':
			b.write(WICR + 8, 0x1F09D0)
		if fault == 'ram':
			for i in range(40):
				b.write(MPC[1] + 32 * i, 256)
			# The first slot is disabled, with an address already assigned.
			b.write(MPC[1], 0)
			b.write(MPC[1] + 4, 0x20080000)
		assert not b.call('WifiInit', STA, CFG), fault
		assert b.status() == (0, 0, 0, code, 0), (fault, b.status())
		if fault == 'ram':
			assert b.read(MPC[1]) == 0 and b.read(MPC[1] + 4) == 0x20080000
			assert not any(b.cpu.mem_read(MPC[0], 24))
		else:
			b.stopped()
		if fault in ('rom', 'mram', 'ram'):
			assert not b.writes and not b.commands
	print(mode, 'bind rejection, interface down, MRAM busy, custom firmware and RAM ownership PASS')


def timeout(mode):
	b = WifiBoard(mode, 'silent')
	# A memory write hook on the conditional BELLBOARD write in Bind can
	# disturb Thumb IT execution in Unicorn 2.1.4. Use MMIO for this page.
	base = TX_BELL & ~4095

	def bell(cpu, offset, size, value, user):
		b.event(cpu, UC_MEM_WRITE, base + offset, size, value, user)

	b.cpu.hook_del(b.peripheral_hook)
	b.cpu.hook_add(UC_HOOK_MEM_WRITE, b.event, begin=0x40000000, end=base - 1)
	b.cpu.hook_add(UC_HOOK_MEM_WRITE, b.event, begin=base + 4096, end=0x5FFFFFFF)
	b.cpu.mem_unmap(base, 4096)
	b.cpu.mmio_map(base, 4096, None, None, bell, None)
	assert not b.call('WifiInit', STA, CFG)
	assert b.status() == (0, 0, 0, 4, 0)
	assert b.events.count(TX_BELL) == 101 and not b.commands
	b.stopped()
	b.fault = None
	assert b.call('WifiInit', STA, CFG)
	assert b.call('WifiClose', STA)
	b.stopped()
	print(mode, 'no bind reply, timeout and restart PASS')


def address(mode):
	b = WifiBoard(mode)
	b.write(0xFFCC00, 0xFFFFFFFF)
	b.write(0xFFCC04, 0xFFFFFFFF)
	b.write(0xFFC304, 0)
	b.write(0xFFC308, 0)
	assert not b.call('WifiInit', STA, CFG)
	assert b.status() == (0, 0, 0, 9, 0)
	assert not b.writes and not b.commands
	b.write(0xFFC304, 0xABFFFFFF)
	b.write(0xFFC308, 0x01010304)
	b.mac = bytes.fromhex('02 03 04 ff ff ff')
	assert b.call('WifiInit', STA, CFG)
	assert b.call('WifiClose', STA)
	b.stopped()
	print(mode, 'invalid MAC and local unicast address from device ID PASS')


def rx_buffers(mode):
	b = WifiBoard(mode)
	assert b.call('WifiInit', STA, CFG)
	# Two groups of beacons in one event.
	first = struct.pack('<IIhBBBBBBHh', 3, 37, 1, 0, 0, 0, 1, 0, 24, 2412, -50)
	b.reply(2, first + struct.pack('<HH13x', 1, 88) + first + struct.pack('<HH13x', 8, 110))
	b.interrupt()
	b.drain()
	assert b.recycled == [1, 8]
	b.reply(2, first + struct.pack('<HH13x', 9, 88))
	b.interrupt()
	b.drain()
	assert b.recycled == [1, 8] and not b.status()[0]
	assert b.call('WifiClose', STA)
	print(mode, 'beacon buffer return and out of range descriptor PASS')


if __name__ == '__main__':
	parser = argparse.ArgumentParser(description=__doc__)
	parser.add_argument('--part', choices=('nrf7120e', 'nrf7120'), default='nrf7120e')
	WifiBoard.part = 0x7120E if parser.parse_args().part == 'nrf7120e' else 0x71200
	for config in ('Debug', 'Release'):
		for test in (example, scan, repeats, errors, queues, antenna, restart, startup_errors,
					 timeout, address, rx_buffers):
			test(config)
