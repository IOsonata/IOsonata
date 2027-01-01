#!/usr/bin/env python3
"""Run the managed nRF7120E I2C and SPI images with the core register model.

Build I2CScan, I2CMasterSlave and SPIMasterSlave in Debug and Release first.
Capture newlib output before UART transmission. Simulate only the scanner's
one-byte reads. The two loopback applications stop after bus initialization.
"""
import re

from unicorn import UC_HOOK_CODE, UC_HOOK_MEM_WRITE
from unicorn.arm_const import UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2

from run_nrf71_core import Board, RETURN

UART, MASTER, SLAVE = 0x500C6000, 0x500C8000, 0x500ED000
IRQS = {0: 77, 1: 93, 20: 198, 21: 199, 22: 200, 23: 237, 24: 238, 30: 260}


def run(mode, name, devices=()):
    board = Board(mode, name)
    board.boot()
    handlers = set()
    for instance, irq in IRQS.items():
        handler = board.sym['SERIAL%02d_IRQHandler' % instance]
        assert board.read(4 * (16 + irq)) == handler
        handlers.add(handler)
    assert len(handlers) == len(IRQS)

    output = bytearray()
    probes = set()
    scan = name == 'I2CScan'

    def console(cpu, addr, size, data):
        length = cpu.reg_read(UC_ARM_REG_R2)
        output.extend(cpu.mem_read(cpu.reg_read(UC_ARM_REG_R1), length))
        cpu.reg_write(UC_ARM_REG_R0, length)
        cpu.reg_write(UC_ARM_REG_PC, cpu.reg_read(UC_ARM_REG_LR))
        if scan:
            if b'devices found\r\n' in output:
                cpu.emu_stop()
        elif board.read(MASTER + 0x500) and board.read(SLAVE + 0x500):
            cpu.emu_stop()

    def twim(cpu, access, addr, size, value, data):
        if value != 1:
            return
        if addr == MASTER + 0x04:                     # STOP
            board.write(MASTER + 0x104, 1)
        elif addr == MASTER + 0x28:                   # TASKS_DMA.RX.START
            address = board.read(MASTER + 0x588)
            probes.add(address)
            assert board.read(MASTER + 0x708) == 1   # DMA.RX.MAXCNT
            if address in devices:
                cpu.mem_write(board.read(MASTER + 0x704), b'\xa5')
                board.write(MASTER + 0x70C, 1)        # DMA.RX.AMOUNT
                board.write(MASTER + 0x134, 1)        # LASTRX
                board.write(MASTER + 0x104, 1)        # STOPPED
            else:
                board.write(MASTER + 0x70C, 0)
                board.write(MASTER + 0x4C4, 2)        # address NACK
                board.write(MASTER + 0x114, 1)        # ERROR

    def pins(base, offsets):
        return tuple(board.read(base + 0x600 + offset) for offset in offsets)

    write = board.sym['_write'] & ~1
    board.cpu.hook_add(UC_HOOK_CODE, console, begin=write, end=write)
    if scan:
        board.cpu.hook_add(UC_HOOK_MEM_WRITE, twim, begin=MASTER, end=MASTER + 0xFFF)
    board.cpu.emu_start(board.sym['main'] | 1, RETURN, count=7000000)

    assert board.read(UART + 0x500) == 8 and board.read(UART + 0x524) == 0x10000000
    assert pins(UART, (4, 12)) == (32, 33)            # TXD, RXD
    if name == 'SPIMasterSlave':
        assert board.read(MASTER + 0x500) == 7 and board.read(SLAVE + 0x500) == 2
        assert board.read(MASTER + 0x52C) == 16       # 1 MHz
        assert pins(MASTER, (0, 8, 4)) == (36, 37, 38)  # SCK, MISO, MOSI
        assert pins(SLAVE, (0, 4, 8, 16)) == (44, 45, 46, 47)
    else:
        assert board.read(MASTER + 0x500) == 6
        assert board.read(MASTER + 0x524) == 0x01980000  # 100 kbit/s
        assert pins(MASTER, (4, 0)) == (36, 37)       # SDA, SCL
        if scan:
            assert probes == set(range(0x08, 0x78))
            found = re.findall(rb'Device at 0x([0-9A-F]{2})', output)
            assert tuple(int(addr, 16) for addr in found) == devices, output
            assert f'{len(devices)} devices found'.encode() in output, output
        else:
            assert board.read(SLAVE + 0x500) == 9
            assert pins(SLAVE, (4, 0)) == (44, 45)
            assert b'Time stamp timer 0 at 1000000 Hz' in output, output
    print(mode, name, f'{len(devices)} responders' if scan else 'initialization', 'PASS')


if __name__ == '__main__':
    for config in ('Debug', 'Release'):
        run(config, 'I2CScan')
        run(config, 'I2CScan', (0x08, 0x22, 0x55, 0x77))
        run(config, 'I2CMasterSlave')
        run(config, 'SPIMasterSlave')
