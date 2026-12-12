#!/usr/bin/env python3
"""Check an RP2350 ELF's boot metadata and actual machine interrupt jumps.

Run on both bare-metal and TaktOS images after a managed build. This inspects
linked instructions/data; it does not emulate the RP2350 peripherals.
"""
import argparse
from pathlib import Path
import re
import struct
import subprocess


def main():
	parser = argparse.ArgumentParser(description=__doc__)
	parser.add_argument('elf', type=Path)
	parser.add_argument('--taktos', action='store_true')
	parser.add_argument('--prefix', default='riscv-none-elf-')
	args = parser.parse_args()
	def tool(name, *opts):
		return subprocess.check_output([args.prefix + name, *opts, str(args.elf)], text=True)
	symbols = {}
	for line in tool('nm', '-n').splitlines():
		fields = line.split()
		if len(fields) == 3:
			symbols[fields[2]] = (int(fields[0], 16), fields[1])
	memory = {}
	for line in tool('objdump', '-s').splitlines():
		match = re.match(r'^\s+([0-9a-f]+) ((?:[0-9a-f]{8} ?){1,4})', line)
		if match:
			addr = int(match[1], 16)
			for i, b in enumerate(bytes.fromhex(match[2])):
				memory[addr+i] = b
	def word(addr):
		return struct.unpack('<I', bytes(memory[addr+i] for i in range(4)))[0]
	def value(name):
		return word(symbols[name][0])
	base = symbols['RpVectorTable'][0]
	assert base % 256 == 0 and 0x20000000 <= base < 0x20082000, hex(base)
	for irq in range(16):
		pc = base + 4 * irq
		insn = word(pc)
		assert insn & 0xfff == 0x06f, (irq, 'entry must be jal x0', hex(insn))
		delta = ((insn >> 31) << 20) | (((insn >> 12) & 255) << 12) | (((insn >> 20) & 1) << 11) | (((insn >> 21) & 1023) << 1)
		if delta & (1 << 20): delta -= 1 << 21
		handler = {3:'MSIP_IRQHandler',7:'MTIP_IRQHandler'}.get(irq,'RpTrap')
		assert pc + delta == symbols[handler][0], (irq, handler, hex(pc + delta))
	for handler in ['MSIP_IRQHandler','MTIP_IRQHandler']:
		if args.taktos:
			assert symbols[handler][1] == 'T', (handler, 'kernel entry not selected')
			assert base <= symbols[handler][0] < symbols['__iram_end__'][0], (handler, 'outside RAM copy')
		else:
			# LTO can resolve the weak alias into a global text symbol after
			# link selection. The destination must still be the HAL entry.
			assert symbols[handler][0] == symbols['RpTrap'][0]
			assert 'TaktArchTrapEntry' not in symbols and 'TaktOSStartFirst' not in symbols
	if args.taktos:
		entries = {symbols[name][0] for name in ('MSIP_IRQHandler','MTIP_IRQHandler','RpTrap')}
		assert len(entries) == 3, 'software, timer and peripheral entries must be distinct'
		for name, expected in {
			'g_Rv32SoftIntAddr':0xd00001a0, 'g_Rv32SoftIntSetValue':1,
			'g_Rv32SoftIntClearValue':0x100, 'g_Rv32TimerHz':1000000,
			'g_Rv32MtimeAddr':0xd00001b0, 'g_Rv32MtimecmpAddr':0xd00001b8,
			'g_Rv32MtimeControlAddr':0xd00001a4, 'g_Rv32MtimeControlValue':5,
		}.items():
			assert value(name) == expected, (name, hex(value(name)), hex(expected))
	image = symbols['RpImageDef'][0]
	assert 0x10000000 <= image < 0x10001000
	assert word(image) == 0xffffded3 and word(image+4) == 0x11010142
	assert word(image+12) == symbols['ResetEntry'][0]
	assert word(image+16) == symbols['__StackTop'][0]
	assert symbols['__iram_end__'][0] > base
	assert 0x10000000 <= symbols['__iram_loc__'][0] < 0x10400000
	print(f'PASS: {args.elf.name}: boot block, 16 register-preserving vector jumps, ' + ('CLINT target data and kernel entries' if args.taktos else 'bare-metal entries'))


if __name__ == '__main__':
	main()
