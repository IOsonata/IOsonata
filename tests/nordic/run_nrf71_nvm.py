#!/usr/bin/env python3
"""Exercise the managed nRF7120E NvmDemo and NvmRecordDemo images.

Build the library and both applications in Debug and Release. The model checks
controller accesses and carries the NVM0 bytes across simulated resets. Physical
write timing, ECC and retention still need a board.
"""
from unicorn import UC_HOOK_CODE, UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE
from unicorn.arm_const import UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3

from run_nrf71_core import Board, RAM, RETURN


START, END = 0x2BD000, 0x2C0000
RAW = END - 512
FICR_MRAM = 0xFFC330
MRAMC = 0x5004E000
READY, CONFIG = MRAMC + 0x400, MRAMC + 0x500
ECCERROR, ACCESSERR = MRAMC + 0x108, MRAMC + 0x114
SAVED_CONFIG = 0x200
DIRECT = SAVED_CONFIG | 2
CONFIGURE = '_Z13NvmMcuCfgInitR9__Nvm_Cfgjj'
WRITE = '_ZN3Nvm5WriteEyPKvm'
READ = '_ZN3Nvm4ReadEyPvm'
BUFFER = RAM + 0x40000


class MramBoard(Board):
    def __init__(self, mode, name, image):
        super().__init__(mode, name)
        assert (self.sym['__start_nvm0'], self.sym['__stop_nvm0']) == (START, END)
        self.write(FICR_MRAM, 4076)
        self.write(CONFIG, SAVED_CONFIG)
        self.write(READY, 1)
        self.cpu.mem_write(START, image)
        self.writes = []
        self.log = []
        self.fault = None
        self.busy = 0
        self.boot()
        self.cpu.hook_add(UC_HOOK_MEM_WRITE, self.store, begin=0, end=END - 1)
        self.cpu.hook_add(UC_HOOK_MEM_READ, self.ready, begin=READY, end=READY)
        self.cpu.hook_add(UC_HOOK_MEM_READ, self.load, begin=START, end=END - 1)
        log = self.sym['SysLogPrintf'] & ~1
        self.cpu.hook_add(UC_HOOK_CODE, self.message, begin=log, end=log)

    def store(self, cpu, access, addr, size, value, user):
        assert START <= addr <= END - 4 and size == 4, hex(addr)
        assert self.read(CONFIG) == DIRECT and not self.busy
        index = len(self.writes) % 4
        if index:
            assert addr == self.writes[-1] + 4
        else:
            assert addr % 16 == 0
        self.writes.append(addr)
        if index == 3:
            self.busy = 2

    def ready(self, cpu, access, addr, size, value, user):
        if self.fault == 'timeout' and self.read(CONFIG) == DIRECT:
            self.write(READY, 0)
            return
        if self.busy:
            self.write(READY, 0)
            self.busy -= 1
            if not self.busy and self.fault == 'access':
                self.write(ACCESSERR, 1)
            if not self.busy and self.fault == 'mismatch':
                self.write(self.writes[-1], self.read(self.writes[-1]) ^ 1)
        else:
            self.write(READY, 1)

    def load(self, cpu, access, addr, size, value, user):
        if self.fault == 'ecc':
            self.write(ECCERROR, 1)

    def message(self, cpu, addr, size, user):
        fmt = bytes(cpu.mem_read(cpu.reg_read(UC_ARM_REG_R1), 160)).split(b'\0')[0]
        p1, p2 = cpu.reg_read(UC_ARM_REG_R2), cpu.reg_read(UC_ARM_REG_R3)
        if fmt == b'%s':
            fmt = bytes(cpu.mem_read(p1, 100)).split(b'\0')[0]
        self.log.append((fmt, p1, p2))

    def demo(self):
        self.cpu.emu_start(self.sym['main'] | 1, RETURN, count=80000000)
        assert any(fmt.startswith(b'PASS:') for fmt, _, _ in self.log), self.log
        assert not self.busy and len(self.writes) % 4 == 0
        assert self.read(CONFIG) == SAVED_CONFIG
        return bytes(self.cpu.mem_read(START, END - START))


def check_bounds(board):
    assert board.call('NvmMcuCeiling') == END
    for addr, size in [(START, 12288), (START + 16, 16), (END - 16, 16)]:
        assert board.call(CONFIGURE, BUFFER, addr, size)
    for addr, size in [(0, 16), (START - 16, 32), (START + 1, 16), (START, 0),
                       (START, 15), (END - 16, 32), (END, 16), (0xfffffff0, 32)]:
        assert not board.call(CONFIGURE, BUFFER, addr, size)
    board.write(FICR_MRAM, 1024)
    assert board.call('NvmMcuCeiling') == 1024 * 1024
    assert not board.call(CONFIGURE, BUFFER, START, 16)
    board.write(FICR_MRAM, 0xffffffff)
    assert board.call('NvmMcuCeiling') == END
    assert board.call('NvmMcuErase', START) & 0x80000000
    nvm = board.sym['_ZL5s_Nvm']
    before = len(board.writes)
    # The 64-bit offset starts in r2 under the Arm procedure call standard.
    for off, size in [(1, 16), (0, 4), (496, 32), (512, 16)]:
        assert board.call(WRITE, nvm, 0, off, 0, BUFFER, size) & 0x80000000
    assert board.call('_ZN3Nvm5EraseEym', nvm, 0, 0, 0, 512) == 0
    assert len(board.writes) == before
    assert board.call(READ, nvm, 0, 193, 0, BUFFER, 7) == 7
    assert board.cpu.mem_read(BUFFER, 7) == bytes(range(1, 8))

    # Bypass the Nvm object's own range check using the public interface.
    dev = board.sym['_ZL8s_NvmDev']
    frame = BUFFER + 128
    for op, addr, size in [(2, START - 16, 16), (2, START + 1, 16), (2, END, 16),
                           (2, START, 80), (3, END - 8, 16), (3, 0, 16)]:
        board.cpu.mem_write(frame, bytes([op]) + addr.to_bytes(4, 'big'))
        transfer = 'DeviceIntrfWrite' if op == 2 else 'DeviceIntrfRead'
        assert board.call(transfer, dev, 0, frame, 5, BUFFER, size) == 0
    assert len(board.writes) == before


def check_errors(board):
    nvm = board.sym['_ZL5s_Nvm']
    for fault in ('timeout', 'access', 'mismatch', 'ecc'):
        board.fault = fault
        op = READ if fault == 'ecc' else WRITE
        assert board.call(op, nvm, 0, 0, 0, BUFFER, 16) & 0x80000000, fault
        assert board.read(CONFIG) == SAVED_CONFIG
        board.fault = None
        assert board.call(op, nvm, 0, 0, 0, BUFFER, 16) == 16, fault
    for pattern in (b'\x00' * 16, b'\xff' * 16):
        board.cpu.mem_write(BUFFER, pattern)
        assert board.call(WRITE, nvm, 0, 496, 0, BUFFER, 16) == 16
        assert board.cpu.mem_read(END - 16, 16) == pattern


def check(mode):
    initial = b'\xff' * (END - START)
    raw = MramBoard(mode, 'NvmDemo', initial)
    data = raw.demo()
    assert any((addr, size) == (RAW, 512) for _, addr, size in raw.log)
    assert raw.writes == list(range(RAW + 192, RAW + 320, 4))
    assert data[-320:-192] == bytes(range(128))
    first = MramBoard(mode, 'NvmRecordDemo', data)
    saved = first.demo()
    assert any((addr, size) == (START, 8192) for _, addr, size in first.log)
    assert any(b'48 updates' in fmt for fmt, _, _ in first.log)
    assert min(first.writes) == START and START + 4096 <= max(first.writes) < START + 8192
    assert saved[8192:] == data[8192:]
    second = MramBoard(mode, 'NvmRecordDemo', saved)
    assert second.demo() == saved and not second.writes
    assert any(b'Checking saved' in fmt for fmt, _, _ in second.log)
    repeat = MramBoard(mode, 'NvmDemo', saved)
    assert repeat.demo() == saved
    assert any(b'found all 128 bytes' in fmt for fmt, _, _ in repeat.log)
    check_bounds(raw)
    check_errors(raw)
    print(mode, 'PASS: MRAM bounds, errors, overwrite, record rotation and simulated reset')


if __name__ == '__main__':
    for config in ('Debug', 'Release'):
        check(config)
