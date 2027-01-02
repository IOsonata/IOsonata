#!/usr/bin/env python3
"""Upload the signed BleOta image through SMP and run DfuBoot on the nRF7120 model.

Build both projects in Debug and Release. Requires run_nrf71_ble.py dependencies,
arm-none-eabi-objcopy, imgtool and cbor2. Requests enter the SMP server after
BLE reassembly. No radio or UART traffic is simulated.
"""
import argparse
import hashlib
from pathlib import Path
import struct
import subprocess
import sys
from tempfile import TemporaryDirectory

import cbor2
from unicorn.arm_const import (UC_ARM_REG_LR, UC_ARM_REG_R0, UC_ARM_REG_R1,
							  UC_ARM_REG_R2, UC_ARM_REG_R3, UC_ARM_REG_SP)

from run_nrf71_ble import RadioBoard
from run_nrf71_core import Board, EXAMPLES, RAM, RETURN
from run_nrf71_crypto import UART
from run_nrf71_nvm import CONFIG, END, FICR_MRAM, READY, SAVED_CONFIG, START

ROOT = Path(__file__).resolve().parents[2]
P4_IN = 0x500D880C
VTOR = 0xE000ED08
PENDING, DONE, RECORD = 0x444E4550, 0x454E4F44, 0x43455244
NVM0 = bytes(range(256)) * ((END - START) // 256)


def sign(mode, size):
	elf = EXAMPLES / 'BleOta' / 'ioc' / mode / 'BleOta.elf'
	with TemporaryDirectory() as directory:
		binary = Path(directory) / 'BleOta.bin'
		signed = Path(directory) / 'BleOta_signed.bin'
		subprocess.run(['arm-none-eabi-objcopy', '-O', 'binary', elf, binary], check=True)
		subprocess.run([sys.executable, ROOT / 'Python/iodfu.py', 'sign',
						'--key', ROOT / 'exemples/dfu/dfu_dev_key.pem', '--version', '1.0.1',
						'--align', '16', '--slot-size', str(size), binary, signed], check=True)
		return binary.read_bytes(), signed.read_bytes()


def request(b, op, command, fields):
	# SMP image group, one request at a time.
	data = cbor2.dumps(fields)
	packet = struct.pack('>BBHHBB', op, 0, len(data), 1, 1, command) + data
	assert len(packet) <= 1024
	addr = RAM + 0x50000
	cpu = b.cpu
	# The fifth argument to DfuSmp::Process is the response buffer size.
	sp = b.read(b.sym['__isr_vector']) - 32
	cpu.mem_write(addr, packet)
	cpu.reg_write(UC_ARM_REG_SP, sp)
	cpu.reg_write(UC_ARM_REG_LR, RETURN | 1)
	cpu.reg_write(UC_ARM_REG_R0, b.sym['_ZL8s_DfuSmp'])
	cpu.reg_write(UC_ARM_REG_R1, addr)
	cpu.reg_write(UC_ARM_REG_R2, len(packet))
	cpu.reg_write(UC_ARM_REG_R3, addr + 1024)
	b.write(sp, 512)
	b.run_with_grants(b.sym['_ZN6DfuSmp7ProcessEPKhmPhm'], RETURN, 100)
	length = cpu.reg_read(UC_ARM_REG_R0)
	assert 8 < length <= 512, length
	reply = bytes(cpu.mem_read(addr + 1024, length))
	assert struct.unpack('>BBHHBB', reply[:8]) == (op + 1, 0, length - 8, 1, 1, command)
	result = cbor2.loads(reply[8:])
	assert result.get('rc', 0) == 0, result
	return result


def upload(b, image):
	start = b.sym['__dfu_slot1_start']
	end = b.sym['__dfu_slot1_end']
	b.cpu.mem_write(start, b'\xff' * (end - start))
	b.cpu.mem_write(START, NVM0)
	b.start()
	assert request(b, 0, 0, {})['images'][0]['slot'] == 0
	for off in range(0, len(image), 896):
		data = image[off:off + 896]
		fields = {'off': off, 'data': data}
		if off == 0:
			fields['len'] = len(image)
			fields['sha'] = hashlib.sha256(image).digest()
		reply = request(b, 2, 1, fields)
		assert reply['off'] == off + len(data)
	assert reply['match']
	assert b.grants and b.read(CONFIG) == SAVED_CONFIG
	assert b.cpu.mem_read(start, len(image)) == image
	assert b.read(end - 32) == 0xFFFFFFFF
	staged = request(b, 0, 0, {})['images'][1]
	assert staged['slot'] == 1 and staged['version'] == '1.0.1', staged
	pending = request(b, 2, 0, {'hash': staged['hash'], 'confirm': True})
	assert pending['images'][1]['pending']
	assert b.read(end - 32) == PENDING
	assert b.read(end - 16) == 0xFFFFFFFF
	assert b.cpu.mem_read(START, len(NVM0)) == NVM0
	return bytes(b.cpu.mem_read(start, end - start))


def boot(mode, mram, app, recovery=False):
	b = Board(mode, 'DfuBoot')
	record = b.sym['__dfu_rec_start']
	slot = b.sym['__dfu_slot0_start']
	assert b.sym['__dfu_slot1_end'] == START and b.sym['__start_nvm1'] == record
	assert b.sym['__stop_nvm1'] == START and len(mram) == START - record
	for name in ('__dfu_flag', '__dfu_rec_start', '__dfu_slot0_start', '__dfu_slot0_end',
				 '__dfu_slot1_start', '__dfu_slot1_end', '__dfu_state_unit'):
		assert b.sym[name] == app.sym[name], name
	assert 'sdc_enable' not in b.sym and 'mpsl_init' not in b.sym
	b.cpu.mem_write(record, mram)
	b.cpu.mem_write(START, NVM0)
	b.write(P4_IN, 0 if recovery else 1)
	b.write(FICR_MRAM, 4076)
	b.write(READY, 1)
	b.write(CONFIG, SAVED_CONFIG)
	b.boot()
	if recovery:
		assert b.call('DfuTgtWriteUnit') == 16 and b.call('DfuTgtEraseUnit', record) == 4096
		for addr in (record - 16, record + 1, START, 0xFFFFFFF0):
			assert not b.call('DfuTgtWrite', addr, RAM, 16)
		assert not b.call('DfuTgtWrite', START - 16, RAM, 32)
		assert not b.call('DfuTgtErase', START)
		assert not b.call('DfuTgtErase', record - 4096)
	end = b.sym['_ZN7DfuWire4PollEv'] if recovery else app.sym['ResetEntry']
	b.run(b.sym['main'], end, count=1100000000)
	assert b.read(CONFIG) == SAVED_CONFIG
	assert b.cpu.mem_read(START, len(NVM0)) == NVM0
	if recovery:
		assert b.read(UART + 0x500) == 8
		assert (b.read(UART + 0x604), b.read(UART + 0x60C)) == (32, 33)
	else:
		assert b.read(VTOR) == slot and b.cpu.reg_read(UC_ARM_REG_SP) == b.sym['__dfu_flag']
		assert b.read(record) == RECORD and b.read(START - 16) == DONE
	return bytes(b.cpu.mem_read(record, START - record))


def check(mode):
	app = RadioBoard(mode, 'BleOta')
	record = app.sym['__dfu_rec_start']
	slot = app.sym['__dfu_slot0_start']
	staging = app.sym['__dfu_slot1_start']
	assert app.sym['__dfu_slot1_end'] == START and app.sym['__start_nvm1'] == staging
	assert app.sym['__stop_nvm1'] == START and app.sym['__dfu_state_unit'] == 16
	payload, image = sign(mode, START - staging - 32)
	assert len(payload) <= staging - slot
	staged = upload(app, image)
	print(mode, 'SMP upload and pending image PASS')
	mram = b'\xff' * (staging - record) + staged
	installed = boot(mode, mram, app)
	offset = slot - record
	assert installed[offset:offset + len(payload)] == payload
	assert boot(mode, installed, app) == installed
	print(mode, 'signed image installation and restart PASS')

	# Keep the installed image and submit a damaged copy in slot 1.
	damaged = bytearray(staged)
	damaged[0x200] ^= 1
	trial = installed[:staging - record] + bytes(damaged)
	rejected = boot(mode, trial, app)
	assert rejected[:staging - record] == installed[:staging - record]
	assert boot(mode, installed, app, recovery=True) == installed
	print(mode, 'damaged image rejected and button recovery PASS')


if __name__ == '__main__':
	parser = argparse.ArgumentParser(description=__doc__)
	parser.add_argument('--part', choices=('nrf7120e', 'nrf7120'), default='nrf7120e')
	RadioBoard.part = 0x2C if parser.parse_args().part == 'nrf7120e' else 0x42
	for config in ('Debug', 'Release'):
		check(config)
