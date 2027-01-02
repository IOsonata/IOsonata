#!/usr/bin/env python3
"""Run the managed nRF7120/E BLE examples through controller startup.

Requires the Debug and Release images, Unicorn 2, pyelftools and cryptography.
The firmware runs its linked MPSL and SDC. Model the clocks, crypto peripherals
and NVM timeslots. Stop at AppRun or the first TaktOS context switch.
"""
import argparse

from cryptography.hazmat.primitives.ciphers import Cipher, algorithms, modes
from unicorn import UC_HOOK_CODE, UC_HOOK_MEM_WRITE
from unicorn.arm_const import UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2

from run_nrf71_core import CLOCK, RAM, XO_START
from run_nrf71_crypto import CryptoBoard, PROBE, UART
from run_nrf71_nvm import CONFIG, END, FICR_MRAM, READY, SAVED_CONFIG, START

# nRF7120/E secure application peripherals and interrupt numbers.
GRTC, TEMP, LFRC = 0x500E2000, 0x500D7000, 0x50123000
ECB, AUTOPOWERDOWN = 0x5004B000, 0x5004E524
SWITCH_POWER, P0 = 0x5010F780, 0x5010A000
SWITCH_PIN = P0 + 0x80 + 5 * 4
ISER, IPR = 0xE000E100, 0xE000E400
VECTORS = {28: 'SWI00', 133: 'TIMER10', 138: 'RADIO_0', 229: 'GRTC_3',
		   270: 'CLOCK_POWER', 291: 'LFRC'}
ADVERTISERS = ('BleAdvertiser', 'BlePeriodicAdvertiser', 'UartBleDemo', 'BleSecurityDemo',
			   'BleTestDut', 'UartBleTaktOS', 'BleOta')
SCANNERS = ('BleCentralScanDemo', 'BlePeriodicSync', 'UartBleCentralDemo')
ADDRESS = bytes.fromhex('012143f523e1')


class RadioBoard(CryptoBoard):
	part = 0x2C

	def __init__(self, mode, name):
		super().__init__(mode, name)
		self.write(0xFFC340, self.part)  # FICR.INFO, erratum 159
		self.write(0xFFC3A4, 0xF5432101)
		self.write(0xFFC3A8, 0x6123)
		self.write(FICR_MRAM, 4076)
		self.write(CONFIG, SAVED_CONFIG)
		self.write(READY, 1)
		self.cpu.mem_write(START, b'\xff' * (END - START))
		self.write(AUTOPOWERDOWN, 0x80000016)
		self.ready = 'TaktOSStartFirst' if name == 'UartBleTaktOS' else 'AppRun'
		self.output = bytearray()
		if name == 'BleTestDut':
			self.observe('_ZN4UART2TxEPhm', self.transmit)
		self.enabled = set()
		self.calls = []
		self.grants = 0
		self.cpu.hook_add(UC_HOOK_MEM_WRITE, self.interrupt, begin=ISER, end=ISER + 0x7F)
		self.cpu.hook_add(UC_HOOK_MEM_WRITE, self.ecb, begin=ECB, end=ECB)
		for symbol in self.sym:
			if symbol in ('SysLogPrintf', '_write') or '6printfE' in symbol:
				self.observe(symbol, self.console)
			if symbol in ('MpslInit', 'sdc_init', 'sdc_enable', 'BtSmpInit',
						  'TaktOSStart', 'TaktOSQueueInit', 'TaktOSThreadCreate',
						  '_Z12BtDfuSmpInitRK15__Bt_DfuSmp_Cfg',
						  'mpsl_timeslot_request', 'mpsl_timeslot_session_open',
						  'sdc_hci_cmd_le_set_random_address', 'sdc_hci_cmd_le_set_adv_set_random_address',
						  'sdc_hci_cmd_le_set_ext_adv_enable', 'sdc_hci_cmd_le_set_ext_scan_enable',
						  'sdc_hci_cmd_le_set_periodic_adv_enable'):
				self.observe(symbol, self.command)

	def observe(self, name, fn):
		pc = self.sym[name] & ~1
		self.cpu.hook_add(UC_HOOK_CODE, fn, name, begin=pc, end=pc)

	def event(self, cpu, access, addr, size, value, user):
		super().event(cpu, access, addr, size, value, user)
		if addr == TEMP and value:
			self.write(TEMP + 0x508, 100)  # 25 degrees C
			self.write(TEMP + 0x100, 1)
		elif addr == LFRC and value:
			self.write(LFRC + 0x100, 1)
		elif addr == XO_START and value:
			self.write(CLOCK + 0x100, 1)

	def interrupt(self, cpu, access, addr, size, value, user):
		# ISER is write-one-to-set. TIMER10 and RADIO_0 share one word.
		self.enabled.update((addr - ISER) * 8 + i for i in range(32) if value & (1 << i))

	def ecb(self, cpu, access, addr, size, value, user):
		# ECB00 uses one VDMA job per input and output block for LE Encrypt.
		src, dst = self.read(ECB + 0x530), self.read(ECB + 0x538)
		assert self.read(src + 4) & 0xFFFFFF == self.read(dst + 4) & 0xFFFFFF == 16
		key = bytes(cpu.mem_read(ECB + 0x510, 16))[::-1]
		data = bytes(cpu.mem_read(self.read(src), 16))
		enc = Cipher(algorithms.AES(key), modes.ECB()).encryptor()
		cpu.mem_write(self.read(dst), enc.update(data) + enc.finalize())
		self.write(ECB + 0x100, 1)

	def console(self, cpu, addr, size, name):
		# Bypass printing only. UART setup still runs on the managed board pins.
		cpu.reg_write(UC_ARM_REG_R0, cpu.reg_read(UC_ARM_REG_R2) if name == '_write' else 1)
		cpu.reg_write(UC_ARM_REG_PC, cpu.reg_read(UC_ARM_REG_LR))

	def transmit(self, cpu, addr, size, name):
		length = cpu.reg_read(UC_ARM_REG_R2)
		self.output.extend(cpu.mem_read(cpu.reg_read(UC_ARM_REG_R1), length))
		cpu.reg_write(UC_ARM_REG_R0, length)
		cpu.reg_write(UC_ARM_REG_PC, cpu.reg_read(UC_ARM_REG_LR))

	def command(self, cpu, addr, size, name):
		self.calls.append(name)
		arg = cpu.reg_read(UC_ARM_REG_R0)
		if name == 'mpsl_timeslot_session_open':
			self.callback = arg
		elif name == 'mpsl_timeslot_request':
			cpu.emu_stop()
		elif name.endswith('random_address'):
			offset = 1 if 'adv_set' in name else 0
			assert cpu.mem_read(arg + offset, 6) == ADDRESS
		elif name.endswith('_enable') and name.startswith('sdc_hci_cmd_le_set_'):
			if cpu.mem_read(arg, 1)[0] & 1:
				self.started.add(name)

	def start(self):
		self.started = set()
		self.run_with_grants(self.sym['main'], self.sym[self.ready], 32)

	def run_with_grants(self, entry, end, limit):
		cpu = self.cpu
		for _ in range(limit):
			cpu.emu_start(entry | 1, end & ~1, count=100000000)
			pc = cpu.reg_read(UC_ARM_REG_PC)
			if pc == end & ~1:
				return
			assert pc == self.sym['mpsl_timeslot_request'] & ~1, (hex(pc), self.calls)
			# Grant the timeslot immediately and run the registered NVM callback.
			state = cpu.context_save()
			entry = cpu.reg_read(UC_ARM_REG_LR)
			cpu.reg_write(UC_ARM_REG_R1, 0)  # MPSL_TIMESLOT_SIGNAL_START
			self.run(self.callback)
			assert self.read(cpu.reg_read(UC_ARM_REG_R0)) & 0xFF == 2  # ACTION_END
			cpu.context_restore(state)
			cpu.reg_write(UC_ARM_REG_R0, 0)
			self.grants += 1
		raise AssertionError('Too many NVM timeslot requests')


def dut_commands(b):
	# Feed the same command lines as the DK console after UART reception.
	buf = RAM + 0x50000
	for line, expected in ((b'status', b'DUT STATUS proto=1 init=1'),
						   (b'adv mode nonconn', b'DUT ADV_MODE mode=2'),
						   (b'adv ext 48', b'DUT ADV_EXT man_len=48'),
						   (b'padv init', b'DUT PADV_INIT hdl=0'),
						   (b'padv data 0102', b'DUT PADV_DATA len=2 data=0102'),
						   (b'padv start', b'DUT PADV running=1'),
						   (b'padv stop', b'DUT PADV running=0'),
						   (b'pawr init', b'DUT PAWR_INIT subevents=4'),
						   (b'pawr data 0 4142', b'DUT PAWR_DATA subevent=0 len=2 data=4142'),
						   (b'pawr start', b'DUT PAWR running=1'),
						   (b'pawr stop', b'DUT PAWR running=0')):
		b.output.clear()
		b.cpu.mem_write(buf, line + b'\n')
		b.call('_ZL11DutLineFeedP10__Dut_LinePKhi', b.sym['_ZL10s_UartLine'], buf, len(line) + 1)
		assert expected in b.output, (line, b.output)


def startup(mode, name):
	b = RadioBoard(mode, name)
	b.start()
	assert b.calls.index('MpslInit') < b.calls.index('sdc_init') < b.calls.index('sdc_enable')
	assert b.words and 'sdc_hci_cmd_le_set_random_address' in b.calls
	if name != 'BleOta':
		assert (b.read(UART + 0x500), b.read(UART + 0x524)) == (8, 0x10000000)
		assert (b.read(UART + 0x604), b.read(UART + 0x60C)) == (32, 33)
	if name == 'BleTestDut':
		assert b'DUT BOOT name=IOsonataDUT' in b.output and b'DUT READY' in b.output
		dut_commands(b)
	if name == 'UartBleTaktOS':
		assert b.calls.index('TaktOSQueueInit') < b.calls.index('sdc_init')
		assert b.calls.index('TaktOSThreadCreate') < b.calls.index('TaktOSStart')
		assert b.read(14 * 4) == b.sym['PendSV_Handler']
		assert b.read(15 * 4) == b.sym['SysTick_Handler']
		# The next thread's saved frame has r4-r11 and EXC_RETURN before r0.
		thread = b.read(b.sym['g_TaktosCtx'] + 4)
		sp = b.read(thread)
		assert b.read(sp + 15 * 4) == b.sym['_ZL7BleTaskPv']
		assert b.read(0xE000E010) & 3 == 3
	if name == 'BleOta':
		assert b.sym['__isr_vector'] == b.sym['__dfu_slot0_start'] == b.read(0xE000ED08)
		assert '_Z12BtDfuSmpInitRK15__Bt_DfuSmp_Cfg' in b.calls
		assert b.read(b.sym['_ZL13s_BtDfuSmpCfg']) == b.sym['_ZL8s_DfuSmp']
	for irq, handler in VECTORS.items():
		assert b.read(b.sym['__isr_vector'] + (16 + irq) * 4) == b.sym[handler + '_IRQHandler']
		assert irq in b.enabled, handler
		priority = 0 if handler in ('TIMER10', 'RADIO_0', 'GRTC_3') else 4
		assert b.cpu.mem_read(IPR + irq, 1)[0] == priority << 5
	assert b.read(GRTC + 0x510) & 3 == 3
	assert b.read(GRTC + 0x6A4) > b.read(GRTC + 0x6AC) >= 4
	if name in SCANNERS:
		assert 'sdc_hci_cmd_le_set_ext_scan_enable' in b.started
	else:
		assert 'sdc_hci_cmd_le_set_ext_adv_enable' in b.started
		assert 'sdc_hci_cmd_le_set_adv_set_random_address' in b.calls
	if name == 'BlePeriodicAdvertiser':
		assert 'sdc_hci_cmd_le_set_periodic_adv_enable' in b.started
		assert b.call('nRFxMpslActive')
		# GRTC group 3 and TIMER10 must stay with MPSL.
		for dev in (3, 5):
			b.write(RAM + 0x50000, dev)
			assert not b.call('TimerInit', RAM + 0x51000, RAM + 0x50000)
	if name == 'BleSecurityDemo':
		assert 'BtSmpInit' in b.calls and PROBE in b.commands
		assert b.grants and b.cpu.mem_read(START, END - START) != b'\xff' * (END - START)
		assert b.read(CONFIG) == SAVED_CONFIG
	print(mode, name, 'controller startup PASS')


def latency(mode):
	b = RadioBoard(mode, 'BleAdvertiser')
	b.write(GRTC + 0x6AC, 8)
	b.write(GRTC + 0x6A4, 12)
	assert b.call('MpslInit')
	assert not b.call('MpslInit')
	# Follow each vector up to the entry point in the Nordic library.
	for irq, target in ((28, 'mpsl_low_priority_process'),
						(133, 'MPSL_IRQ_TIMER0_Handler'),
						(138, 'MPSL_IRQ_RADIO_Handler'),
						(229, 'MPSL_IRQ_RTC0_Handler'),
						(270, 'MPSL_IRQ_CLOCK_Handler'),
						(291, 'MPSL_IRQ_CLOCK_Handler')):
		b.run(b.read(b.sym['__isr_vector'] + (16 + irq) * 4), b.sym[target])
	assert (b.read(GRTC + 0x6AC), b.read(GRTC + 0x6A4)) == (8, 12)
	assert b.read(SWITCH_POWER) & 3 == 3
	assert b.read(P0 + 8) == 1 << 5 and b.read(SWITCH_PIN) == 3
	for initial in (0x80000016, 0x16):
		b.write(AUTOPOWERDOWN, initial)
		b.events.clear()
		for _ in range(2):
			b.call('mpsl_low_latency_acquire_callback')
			assert b.read(SWITCH_PIN) == 0x50000003 and b.read(AUTOPOWERDOWN) == 0x16
		for _ in range(2):
			b.call('mpsl_low_latency_release_callback')
			assert b.read(SWITCH_PIN) == 3 and b.read(AUTOPOWERDOWN) == initial
		assert b.events.count(CLOCK + 0x30) == b.events.count(CLOCK + 0x34) == 1
	print(mode, 'MPSL interrupts, GRTC, antenna, MRAM and constant latency PASS')


def calibration(mode):
	b = RadioBoard(mode, 'BleAdvertiser')
	b.write(b.sym['g_McuOsc'] + 16, 0)  # OSC_TYPE_RC
	b.write(b.sym['g_McuOsc'] + 24, 250)
	b.start()
	assert 'sdc_hci_cmd_le_set_ext_adv_enable' in b.started
	assert b.read(LFRC + 0x100) == 1
	b.call('LFRC_IRQHandler')
	assert b.read(LFRC + 0x100) == 0
	print(mode, 'LFRC calibration interrupt PASS')


if __name__ == '__main__':
	parser = argparse.ArgumentParser(description=__doc__)
	parser.add_argument('--part', choices=('nrf7120e', 'nrf7120'), default='nrf7120e')
	RadioBoard.part = 0x2C if parser.parse_args().part == 'nrf7120e' else 0x42
	for config in ('Debug', 'Release'):
		for app in ADVERTISERS + SCANNERS:
			startup(config, app)
		latency(config)
		calibration(config)
