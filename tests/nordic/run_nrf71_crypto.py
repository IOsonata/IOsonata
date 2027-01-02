#!/usr/bin/env python3
"""Check the linked CryptoTest providers on the nRF7120/E Cortex-M33 model.

Build CryptoTest in Debug and Release first. Requires Unicorn 2 and pyelftools.
FIFO data and accelerator results are fixtures. The DK must check the actual
random source, accelerator arithmetic and timing.
"""
import struct

from unicorn import UC_HOOK_CODE, UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE
from unicorn.arm_const import (UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_R0,
                               UC_ARM_REG_R1, UC_ARM_REG_R2)

from run_nrf71_core import Board, RAM, RETURN

# Secure application aliases and reset values from the nRF7120/E MDK.
ENABLE, UART = 0x50059400, 0x500C6000
CM, RNG, PK, OPERANDS = 0x50010000, 0x50011000, 0x50012000, 0x50018000
KEY, DATA, OUT = RAM + 0x40000, RAM + 0x40100, RAM + 0x40200
INIT = '_ZN6Crypto4InitEv'
RANDOM = '_ZN6Crypto6RandomEPhj'
IMPORT = '_ZN6Crypto9KeyImportE14__Crypto_CurvePvPKhPh'
AGREE = '_ZN6Crypto5AgreeE14__Crypto_CurvePvPKhPhb'

# Crypto::SelfTest uses AES-128 with an all-zero key and plaintext.
CIPHERTEXT = bytes.fromhex('66e94bd4ef8a2c3b884cfa59ca342b2e')
PROBE, ON_CURVE, MULTIPLY = 0x90000301, 0x10001F26, 0x13001F22


def slot(index, size):
    return OPERANDS + (index + 1) * 512 - size


class CryptoBoard(Board):
    def __init__(self, mode, name='CryptoTest'):
        super().__init__(mode, name)
        self.words = 0
        self.fail_after = None
        self.commands = []
        self.blocks = 0
        self.write(CM + 0x400, 0x671)
        self.write(PK + 0x18, 0x01F30200)
        self.cpu.hook_add(UC_HOOK_MEM_READ | UC_HOOK_MEM_WRITE, self.memory,
                          begin=OPERANDS, end=CM + 0xFFFF)
        self.cpu.hook_add(UC_HOOK_MEM_READ, self.fifo, begin=RNG + 0x80, end=RNG + 0xFF)
        self.cpu.hook_add(UC_HOOK_MEM_WRITE, self.task, begin=CM, end=PK + 8)
        self.boot()

    @property
    def crypto(self):
        return self.sym['_ZL8s_Crypto']

    def memory(self, cpu, access, addr, size, value, user):
        # Lite only permits word access to operand RAM. No code RAM upload.
        assert addr < OPERANDS + 0x3000 and addr % 4 == 0 and size == 4, hex(addr)
        assert self.read(ENABLE) & 4

    def fifo(self, cpu, access, addr, size, value, user):
        assert addr == RNG + 0x80 and size == 4
        assert self.read(ENABLE) & 2 and self.read(RNG) == 0x40001
        if self.words == 4:
            assert cpu.mem_read(RNG + 0x10, 16) == bytes(range(16))
        start = self.words * 4
        cpu.mem_write(addr, bytes(range(start, start + 4)))
        self.words += 1
        if self.words == self.fail_after:
            self.write(RNG + 0x30, 5 << 1)  # ERROR after a partial read

    def task(self, cpu, access, addr, size, value, user):
        if addr == RNG and value & 1:
            assert self.read(RNG + 0x34) == 512 and self.read(RNG + 0x44) == 1
            self.words = 0
            self.write(RNG + 4, 1)
            self.write(RNG + 0x30, 2 << 1)  # IDLERON
        elif addr == PK + 8 and value & 1:
            cmd = self.read(PK + 4)
            self.commands.append(cmd)
            if cmd == PROBE:
                assert self.read(PK) == 0x0A0806
                modulus, a, b = (int.from_bytes(cpu.mem_read(slot(i, 4), 4), 'big')
                                 for i in (0, 6, 8))
                assert (modulus, a, b) == (13, 7, 8)
                cpu.mem_write(slot(10, 4), ((a + b) % modulus).to_bytes(4, 'big'))
            elif cmd == ON_CURVE:
                assert self.read(PK) == 0x060E02
            else:
                # The public point for the test scalar 1 is the input generator.
                assert cmd == MULTIPLY and self.read(PK) == 0x060E02
                assert cpu.mem_read(slot(14, 32), 32) == bytes(31) + b'\x01'
                for index in (2, 3):
                    cpu.mem_write(slot(index + 4, 32), bytes(cpu.mem_read(slot(index, 32), 32)))
        elif addr == CM + 0x38:
            assert self.read(ENABLE) & 1 and value == 3 and self.read(CM + 0x34) == 3
            fetch = self.read(CM)
            for data, tag in ((struct.pack('<I', 0x100), 0x11), (bytes(16), 0x811), (bytes(16), 0x21)):
                ptr, fetch, length, actual = struct.unpack('<4I', cpu.mem_read(fetch, 16))
                assert (length, actual) == (0x20000000 | len(data), tag)
                assert cpu.mem_read(ptr, len(data)) == data
            ptr, end, length, tag = struct.unpack('<4I', cpu.mem_read(self.read(CM + 0x10), 16))
            assert (fetch, end, length, tag) == (1, 1, 0x20000010, 0x20)
            cpu.mem_write(ptr, CIPHERTEXT)
            self.blocks += 1


def start_example(board):
    # Capture newlib output before UART transmission, as in the bus tests.
    output = bytearray()

    def console(cpu, addr, size, user):
        length = cpu.reg_read(UC_ARM_REG_R2)
        output.extend(cpu.mem_read(cpu.reg_read(UC_ARM_REG_R1), length))
        cpu.reg_write(UC_ARM_REG_R0, length)
        cpu.reg_write(UC_ARM_REG_PC, cpu.reg_read(UC_ARM_REG_LR))
        if b'crypto object self-test' in output:
            cpu.emu_stop()

    write = board.sym['_write'] & ~1
    hook = board.cpu.hook_add(UC_HOOK_CODE, console, begin=write, end=write)
    board.cpu.emu_start(board.sym['main'] | 1, RETURN, count=3000000)
    board.cpu.hook_del(hook)
    assert board.read(UART + 0x500) == 8 and board.read(UART + 0x524) == 0x10000000
    assert (board.read(UART + 0x604), board.read(UART + 0x60C)) == (32, 33)
    assert b'[FAIL]' not in output and b'Benchmark timer: 1000000 Hz' in output
    assert b'[PASS] crypto object self-test' in output and board.blocks == 1


def check(mode):
    missing = CryptoBoard(mode)
    missing.write(CM + 0x400, 0)
    assert missing.call(INIT, missing.crypto) == 0
    assert missing.call('_ZNK6Crypto8IsSecureEv', missing.crypto) == 0

    board = CryptoBoard(mode)
    cpu = board.cpu
    crypto = board.crypto
    start_example(board)
    assert board.read(ENABLE) == 7
    assert board.call(INIT, crypto) == 1 and board.commands == [PROBE]
    assert board.call('_ZNK6Crypto8IsSecureEv', crypto) == 1
    for error in (None, 6, None):
        board.fail_after = error
        cpu.mem_write(OUT, b'\xa5' * 15)
        status = board.call(RANDOM, crypto, OUT + 1, 13)
        assert status == (0xFFFFFFFF if error else 0)
        assert board.words == (error or 8)
        expected = bytes(13) if error else bytes(range(16, 29))
        assert cpu.mem_read(OUT, 15) == b'\xa5' + expected + b'\xa5'
        assert board.read(RNG) == 0x100 and cpu.mem_read(RNG + 0x10, 16) == bytes(16)

    cpu.mem_write(DATA + 1, bytes(31) + b'\x01')
    assert board.call(IMPORT, crypto, 0, KEY, DATA + 1, OUT + 1) == 0
    assert board.commands == [PROBE, MULTIPLY]
    for index in (2, 3):
        assert cpu.mem_read(OUT + 1 + (index - 2) * 32, 32) == cpu.mem_read(slot(index, 32), 32)
    assert board.call(AGREE, crypto, 0, KEY, OUT + 1, DATA, 0) == 0
    assert board.commands == [PROBE, MULTIPLY, ON_CURVE, MULTIPLY]
    assert cpu.mem_read(DATA, 32) == cpu.mem_read(OUT + 1, 32)
    assert cpu.mem_read(KEY, 33) == bytes(33)
    for index in (6, 7, 14, 15):
        assert cpu.mem_read(slot(index, 32), 32) == bytes(32)
    print(mode, 'PASS CRACEN Lite initialization, TRNG recovery, AES DMA and P-256 operand access')


if __name__ == '__main__':
    for config in ('Debug', 'Release'):
        check(config)
