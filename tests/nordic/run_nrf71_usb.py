#!/usr/bin/env python3
"""Run the managed nRF7120 and nRF7120E USBHS images on the Cortex-M33 model.

Requires Unicorn 2, pyelftools and both Debug and Release builds. The model
supplies VREGUSB, PLL24M, DWC2 interrupts and DMA completion. USB signalling
and analog startup times require the DK.
"""
import argparse
import struct

from unicorn import UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE
from unicorn.arm_const import UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_R0

from run_nrf71_core import Board, CLOCK, PIN4, RETURN

VREG = 0x50121000
WRAPPER = 0x5005A000
CORE = 0x50020000
STATUS = VREG + 0x400
DETECT, SETTLE, REMOVE = VREG + 0x104, VREG + 0x10C, VREG + 0x110
VBUS, SETTLED = 1 << 2, 1 << 6
POWER = 1 | VBUS | (1 << 5) | SETTLED
ENABLE, START, OVERRIDE = WRAPPER + 0x400, WRAPPER, WRAPPER + 0x458
XO_START, XO_STOP = CLOCK + 0x24, CLOCK + 0x28
XO_EVENT, XO_RUN, XO_STAT = CLOCK + 0x11C, CLOCK + 0x468, CLOCK + 0x46C
ISER, ICER = 0xE000E100, 0xE000E180
GINTSTS, GINTMSK, DAINT = CORE + 0x14, CORE + 0x18, CORE + 0x818
EP_IN, EP_OUT = CORE + 0x900, CORE + 0xB00
EP_ENABLE = 1 << 31
UART = 0x500C6000
IRQS = {90: 'USBHS_IRQHandler', 289: 'VREGUSB_IRQHandler'}
IMAGES = ('UsbCdcLoopback', 'UsbCdcPrbsTx', 'UsbComboStress', 'UsbCustomBulkLoopback',
		  'UsbDualCdcStress', 'UsbHidKeyboard', 'UsbHidLoopback', 'UsbIntLoopback',
		  'UsbIsoLoopback', 'UsbMscRamDisk', 'UartUsbBridge', 'UsbCdcLoopbackTaktOS',
		  'UsbComboStressTaktOS')


class UsbBoard(Board):
	part = 0x7120E

	def __init__(self, mode, image='UsbCdcLoopback'):
		super().__init__(mode, image)
		self.image = image
		self.clock = True
		self.bounce = False
		self.enabled = set()
		self.phy = False
		self.accesses = 0
		self.pending = {}
		self.write(0xFFC31C, self.part)
		self.write(0xFFC304, 0x1234ABCD)
		self.write(0xFFC308, 0xFEDCBA98)
		self.write(CORE + 0x48, 2 << 3)
		self.write(CORE + 0x4C, 3040 << 16)
		self.cpu.hook_add(UC_HOOK_MEM_WRITE, self.nvic, begin=ISER, end=ICER + 0x7F)
		self.cpu.hook_add(UC_HOOK_MEM_READ, self.core_read, begin=CORE, end=CORE + 0xFFF)

	def nvic(self, cpu, access, addr, size, value, user):
		for irq in IRQS:
			if value & (1 << (irq % 32)):
				if addr == ISER + 4 * (irq // 32):
					self.enabled.add(irq)
				if addr == ICER + 4 * (irq // 32):
					self.enabled.discard(irq)

	def event(self, cpu, access, addr, size, value, user):
		super().event(cpu, access, addr, size, value, user)
		if addr == XO_START:
			self.write(XO_RUN, 1)
			if self.clock:
				self.write(XO_EVENT, 1)
				self.write(XO_STAT, 1 << 16)
		elif addr == XO_STOP:
			self.write(XO_RUN, 0)
			self.write(XO_STAT, 0)
		elif addr == ENABLE:
			if value:
				assert self.read(STATUS) & (VBUS | SETTLED) == VBUS | SETTLED
				assert self.read(XO_STAT) == 1 << 16
			else:
				self.phy = False
				self.pending.clear()
		elif addr == START:
			assert self.read(ENABLE) == 3 and self.read(OVERRIDE) == 3 << 30
			self.phy = True
			if self.bounce:
				# A quick unplug and replug restores STATUS before the next read.
				self.write(REMOVE, 1)
				self.write(DETECT, 1)
				self.write(SETTLE, 1)
		elif CORE <= addr < CORE + 0x1000:
			self.check_power()
			if addr == GINTSTS or EP_IN <= addr < CORE + 0xD00 and addr % 32 == 8:
				self.pending[addr] = self.pending.get(addr, 0) & ~value

	def check_power(self):
		assert self.phy and self.read(ENABLE) == 3 and self.read(XO_STAT)
		assert self.read(STATUS) & (VBUS | SETTLED) == VBUS | SETTLED
		self.accesses += 1

	def core_read(self, cpu, access, addr, size, value, user):
		self.check_power()
		if addr == CORE + 0x10:
			# Reset and FIFO flush complete with the AHB idle.
			self.write(addr, 1 << 31)
		elif addr in self.pending:
			self.write(addr, self.pending[addr])

	def run(self, entry, end=RETURN, stop=None):
		self.stop = None
		self.cpu.reg_write(UC_ARM_REG_LR, RETURN | 1)
		self.cpu.emu_start(entry | 1, end & ~1, count=30000000)
		pc = self.cpu.reg_read(UC_ARM_REG_PC)
		assert self.stop == stop and pc == end & ~1, (self.image, hex(pc), hex(end))

	def start(self, status=POWER):
		self.write(STATUS, status)
		self.boot()
		for irq, name in IRQS.items():
			assert self.read(4 * (16 + irq)) == self.sym[name] != self.sym['DEF_IRQHandler']
		if self.image.endswith('TaktOS'):
			self.run(self.sym['main'], self.sym['TaktOSStartFirst'])
			thread = self.read(self.sym['g_TaktosCtx'] + 4)
			entry = self.read(self.read(thread) + 15 * 4)
			assert entry in (self.sym.get('_ZL9UsbThreadPv'), self.sym.get('_ZL13ServiceThreadPv'))
			# Run the USB worker from its saved entry up to the first enable.
			self.cpu.reg_write(UC_ARM_REG_R0, 0)
			self.run(entry, self.sym['UsbEnable'])
			assert self.call('UsbEnable', 0)
		else:
			end = self.sym.get('AppRun', self.sym['AppEvtHandlerExec'])
			self.run(self.sym['main'], end)
		assert 289 in self.enabled and self.read(VREG + 0x304) == 0x1A
		assert self.read(VREG + 0x48C) == 0 and VREG in self.events
		if status == POWER and self.clock and not self.bounce:
			self.connected()
		else:
			assert not self.phy and not self.accesses and 90 not in self.enabled

	def connected(self):
		assert self.phy and self.accesses and 90 in self.enabled
		assert self.read(OVERRIDE) == 1 << 31
		assert self.read(CORE + 8) & 0x21 == 0x21
		assert self.read(CORE + 0x5C) == (3040 << 16) | 3072
		assert self.read(CORE + 0x804) & 2 == 0
		assert self.read(EP_OUT) & EP_ENABLE

	def cable(self, status, *events):
		self.write(STATUS, status)
		for event in events:
			self.write(event, 1)
		self.call('VREGUSB_IRQHandler')
		assert all(self.read(event) == 0 for event in events)
		assert self.call('AppEvtHandlerPending')
		self.drain()

	def drain(self):
		for count in range(16):
			if not self.call('AppEvtHandlerPending'):
				return
			self.call('AppEvtHandlerExec')
		raise AssertionError('USB events did not drain')

	def irq(self, flags):
		assert 90 in self.enabled and flags & self.read(GINTMSK)
		self.pending[GINTSTS] = flags
		self.call('USBHS_IRQHandler')
		self.pending[GINTSTS] = 0
		self.drain()

	def endpoint(self, base, flags):
		incoming = base < EP_OUT
		ep = (base - (EP_IN if incoming else EP_OUT)) // 32
		bit = 1 << (ep if incoming else ep + 16)
		assert self.read(CORE + 0x81C) & bit
		self.write(DAINT, bit)
		self.pending[base + 8] = flags
		self.irq(1 << (18 if incoming else 19))
		assert self.pending[base + 8] == 0
		self.write(DAINT, 0)

	def complete(self, base, length):
		assert self.read(base) & EP_ENABLE
		size = self.read(base + 16) & 0x7FFFF
		assert size >= length, (hex(base), size, length)
		self.write(base + 16, size - length)
		self.write(base, self.read(base) & ~EP_ENABLE)
		self.endpoint(base, 1)

	def setup(self, kind, request, value, length=0):
		packet = struct.pack('<BBHHH', kind, request, value, 0, length)
		addr = self.read(EP_OUT + 20)
		assert self.read(EP_OUT) & EP_ENABLE
		self.cpu.mem_write(addr, packet)
		self.write(EP_OUT + 20, addr + 8)
		self.write(EP_OUT, self.read(EP_OUT) & ~EP_ENABLE)
		self.endpoint(EP_OUT, (1 << 15) | 1)
		self.endpoint(EP_OUT, 1 << 3)
		assert not self.read(EP_IN) & (1 << 21), packet
		if kind & 0x80 or not length:
			assert self.read(EP_IN) & EP_ENABLE, packet
		else:
			assert self.read(EP_OUT) & EP_ENABLE, packet

	def receive(self, base):
		length = self.read(base + 16) & 0x7FFFF
		addr = self.read(base + 20)
		data = bytes(self.cpu.mem_read(addr, length))
		self.complete(base, length)
		return data

	def descriptor(self, kind, size):
		self.setup(0x80, 6, kind << 8, size)
		data = self.receive(EP_IN)
		while len(data) < size and self.read(EP_IN) & EP_ENABLE:
			packet = self.receive(EP_IN)
			assert packet
			data += packet
		self.complete(EP_OUT, 0)
		assert len(data) == size and data[1] == kind
		return data

	def command(self, kind, request, value):
		self.setup(kind, request, value)
		assert self.receive(EP_IN) == b''


def power(mode):
	b = UsbBoard(mode)
	b.start(0)
	b.cable(1 | VBUS, DETECT)
	assert not b.accesses and XO_START not in b.events
	b.cable(POWER, SETTLE)
	b.connected()
	b.cable(1, REMOVE)
	assert not b.phy and 90 not in b.enabled and not b.read(XO_RUN)
	b.cable(POWER, DETECT, SETTLE)
	b.connected()
	b.cable(POWER, REMOVE, DETECT, SETTLE)
	b.connected()
	assert b.events.count(XO_START) == 3 and b.events.count(XO_STOP) == 2
	print(mode, 'VBUS, supply settling, removal and reattach PASS')

	b = UsbBoard(mode)
	b.write(XO_RUN, 1)
	b.write(XO_STAT, 1 << 16)
	b.start()
	b.cable(1, REMOVE)
	assert XO_START not in b.events and XO_STOP not in b.events and b.read(XO_RUN)
	print(mode, 'existing 24 MHz clock request preserved PASS')

	b = UsbBoard(mode)
	b.clock = False
	b.write(XO_EVENT, 1)
	b.start()
	assert XO_START in b.events and XO_STOP in b.events and not b.read(XO_RUN)
	b.clock = True
	b.cable(POWER, SETTLE)
	b.connected()
	print(mode, '24 MHz timeout and retry PASS')

	b = UsbBoard(mode)
	b.bounce = True
	b.start()
	assert not b.read(XO_RUN) and b.read(REMOVE)
	b.bounce = False
	b.cable(POWER)
	b.connected()
	print(mode, 'cable change during PHY startup PASS')


def configure(b, high):
	b.irq(1 << 12)
	b.write(CORE + 0x808, 0 if high else 2)
	b.irq(1 << 13)
	assert b.call('UsbCtrlrHighSpeed', 0) == high
	device = b.descriptor(1, 18)
	assert device[7] == 64
	b.command(0, 5, 12)
	assert (b.read(CORE + 0x800) >> 4) & 127 == 12
	total = int.from_bytes(b.descriptor(2, 9)[2:4], 'little')
	config = b.descriptor(2, total)
	b.command(0, 9, 1)
	return config


def enumerate_cdc(mode, high):
	b = UsbBoard(mode)
	b.start()
	config = configure(b, high)
	endpoints = {}
	pos = 0
	while pos < len(config):
		size, kind = config[pos:pos + 2]
		assert 2 <= size <= len(config) - pos
		if kind == 5 and config[pos + 3] == 2:
			addr, mps = config[pos + 2], int.from_bytes(config[pos + 4:pos + 6], 'little')
			assert mps == (512 if high else 64)
			endpoints[addr >> 7] = addr & 15
		pos += size
	assert len(endpoints) == 2
	b.command(0x21, 0x22, 1)
	tx = EP_IN + endpoints[1] * 32
	rx = EP_OUT + endpoints[0] * 32
	assert b'IOsonata USB CDC Loopback' in b.receive(tx)
	for count in (1, 7, mps - 1, mps, mps + 1, 2 * mps - 1, 2 * mps, 2 * mps + 1):
		payload = bytes(i % 251 for i in range(count))
		reply = bytearray()
		for offset in range(0, count, mps):
			chunk = payload[offset:offset + mps]
			b.cpu.mem_write(b.read(rx + 20), chunk)
			b.complete(rx, len(chunk))
			b.call('AppCheckStatus')
			b.drain()
			# DMA can split a byte FIFO at an unaligned address or a wrap.
			for packet in range(4):
				if not b.read(tx) & EP_ENABLE:
					break
				reply.extend(b.receive(tx))
			assert not b.read(tx) & EP_ENABLE
			assert reply == payload[:offset + len(chunk)]
		assert reply == payload
	b.irq(1 << 11)
	b.irq(1 << 31)
	b.cable(1, REMOVE)
	assert not b.phy and not b.read(XO_RUN)
	print(mode, 'high speed' if high else 'full speed', 'enumeration and CDC loopback PASS')


def keyboard(b):
	assert b.read(PIN4) & 0xC == 0xC and b.read(PIN4 + 4) & 0xC == 0xC
	assert b.read(PIN4 + 8 * 4) & 1
	for report, output in ((2, 0x500D8804), (0, 0x500D8808)):
		# SET_REPORT, output report 0, one byte of LED state.
		b.setup(0x21, 9, 0x0200, 1)
		b.cpu.mem_write(b.read(EP_OUT + 20), bytes([report]))
		b.events.clear()
		b.complete(EP_OUT, 1)
		assert b.receive(EP_IN) == b''
		assert output in b.events and b.read(output) == 1 << 8


def run(mode):
	power(mode)
	enumerate_cdc(mode, False)
	enumerate_cdc(mode, True)
	for image in IMAGES:
		b = UsbBoard(mode, image)
		b.start()
		if image.endswith('TaktOS'):
			print(mode, image, 'USB thread startup PASS')
			continue
		configure(b, True)
		if image == 'UsbHidKeyboard':
			keyboard(b)
		if image == 'UartUsbBridge':
			assert b.read(UART + 0x500) == 8 and b.read(UART + 0x524) == 0x10000000
			assert (b.read(UART + 0x604), b.read(UART + 0x60C)) == (32, 33)
		print(mode, image, 'configuration PASS')


if __name__ == '__main__':
	parser = argparse.ArgumentParser(description=__doc__)
	parser.add_argument('--part', choices=('nrf7120e', 'nrf7120'), default='nrf7120e')
	UsbBoard.part = 0x7120E if parser.parse_args().part == 'nrf7120e' else 0x71200
	for config in ('Release', 'Debug'):
		run(config)
