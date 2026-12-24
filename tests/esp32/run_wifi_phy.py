#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Run C6 Wi-Fi/BT PHY ownership and System Core clocks on RV32 MMIO models.

The five vendor RF entry points are observed test doubles. The Wi-Fi side
(wifi_radio_owner_test.cpp) makes the System Core and shared PHY calls of the
packet engine in its order. The shared PHY, Bluetooth PHY wrapper and HF/modem
clocks are unmodified. This checks ownership and ordering, not RF calibration
or radio coexistence.
"""
import argparse
from itertools import permutations
from pathlib import Path
import struct
import subprocess
import tempfile

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_RISCV, UC_MODE_RISCV32, UC_HOOK_CODE, UC_HOOK_MEM_WRITE
from unicorn.riscv_const import (UC_RISCV_REG_A0, UC_RISCV_REG_A1,
                                UC_RISCV_REG_A2, UC_RISCV_REG_MSTATUS,
                                UC_RISCV_REG_PC, UC_RISCV_REG_RA, UC_RISCV_REG_SP)

ROOT = Path(__file__).resolve().parents[2]
STOP = 0x10f000
CONF, CONF1, RESET = 0x600a9804, 0x600a9814, 0x600a9810
SHARED, BT_BB, WIFI, BT = 0x1e000, 0x60000, 0x7ff, 0x7e400000
LP_CLOCK, LP_MAP = 0x600af018, 0x600af020
WIFIPWR, WIFIPWR_ACTIVE = 1, 1 << 18
REGISTERS = (CONF, CONF1, 0x600a980c, 0x600af004, 0x600af010,
             0x600af018, 0x600af020, 0x600b000c, 0x600b2800)
ALLOWED = set(REGISTERS) | {RESET, 0x600b00dc, 0x600b00d0}
VENDOR = ('phy_init_param_set', 'phy_bbpll_en_usb', 'register_chipv7_phy',
          'phy_close_rf', 'phy_wifi_enable_set')


def build(out, prefix, opt):
    flags = ['-march=rv32imc_zicsr', '-mabi=ilp32', '-msmall-data-limit=0', opt,
             '-ffunction-sections', '-fdata-sections', '-DESP32C6',
             '-I' + str(ROOT / 'RISCV/include'),
             '-I' + str(ROOT / 'RISCV/Espressif/include'),
             '-I' + str(ROOT / 'RISCV/Espressif/ESP32C/ESP32C6/lib/include'),
             '-I' + str(ROOT / 'include')]
    objects = []
    sources = [ROOT / 'tests/esp32/wifi_radio_owner_test.cpp'] + \
        [ROOT / 'RISCV/Espressif/src' / name for name in
         ('phy_esp32.cpp', 'bt_phy_esp32.cpp', 'system_esp32_pcr.c', 'system_clock_esp32.c')]
    for source in sources:
        obj = out / (source.name + '.o')
        compiler = [prefix + 'g++', '-std=gnu++23', '-fno-exceptions', '-fno-rtti'] \
            if source.suffix == '.cpp' else [prefix + 'gcc', '-std=gnu11']
        subprocess.run([*compiler, *flags, '-Wall', '-Wextra', '-Werror', '-c',
                        source, '-o', obj], check=True)
        objects.append(obj)
    stub = out / 'vendor.S'
    stub.write_text('.text\n' + ''.join(f'.global {name}\n{name}:\n ret\n' for name in VENDOR))
    vendor = out / 'vendor.o'
    subprocess.run([prefix + 'gcc', *flags, '-c', stub, '-o', vendor], check=True)
    names = subprocess.check_output([prefix + 'nm', *objects], text=True).splitlines()
    keep = [line.split()[-1] for line in names if ' T ' in line and any(
        term in line for term in ('TestWifi', 'Esp32WifiReset', 'Esp32BtPhy',
                                 'Esp32C6ModemCalibrationEnd', 'Esp32ClockSleepAllowed',
                                 'SystemPeriphClockGet', 'SystemPeriphClockSet'))
        and 'Esp32BtPhyVersion' not in line and 'Esp32BtPhyAddress' not in line]
    entry = next(name for name in keep if 'TestWifiOn' in name)
    elf = out / 'radio.elf'
    subprocess.run([prefix + 'ld', '--gc-sections', '--no-relax', '-Ttext=0x10000',
                    '-Tdata=0x80000', '-e', entry,
                    *[arg for name in keep for arg in ('-u', name)],
                    *objects, vendor, '-o', elf], check=True)
    # No Timer device, heap, unresolved-symbol suppression or replacement of
    # the production HF/modem clock functions participates in the final link.
    nm = subprocess.check_output([prefix + 'nm', elf], text=True)
    assert not any(word in nm for word in ('TimerInit', 'TimerEnableTrigger', 'malloc'))
    return elf


class Machine:
    def __init__(self, path, initial=0, interrupts=8):
        self.cpu = Uc(UC_ARCH_RISCV, UC_MODE_RISCV32)
        self.cpu.mem_map(0x1000, 0x110000)
        self.cpu.mem_map(0x60000000, 0x100000)
        with path.open('rb') as stream:
            elf = ELFFile(stream)
            for segment in elf.iter_segments():
                if segment['p_type'] == 'PT_LOAD':
                    self.cpu.mem_write(segment['p_vaddr'], segment.data())
            self.symbols = {s.name: s['st_value'] for s in
                            elf.get_section_by_name('.symtab').iter_symbols()
                            if s.name and s['st_shndx'] != 'SHN_UNDEF'}
        self.vendor = {self.symbols[name]: name for name in VENDOR}
        self.cpu.hook_add(UC_HOOK_CODE, self.rf_call)
        self.cpu.hook_add(UC_HOOK_MEM_WRITE, self.mmio_write,
                          begin=0x60000000, end=0x600fffff)
        self.cpu.reg_write(UC_RISCV_REG_MSTATUS, interrupts)
        self.writes, self.events = [], []
        self.cal_result = 1  # Full calibration accepts an absent input record.
        self.rf_open = self.wifi_rx = False
        self.cal_count = self.close_count = 0
        for address in REGISTERS:
            self.put(address, initial)
        self.initial = {address: self.word(address) for address in REGISTERS}
        self.put(0x600b0844, 0x11223344)
        self.put(0x600b0848, 0x02ab)
        assert not self.writes
        assert self.call('Esp32ClockSleepAllowed') == 1

    def address(self, name):
        matches = [value for symbol, value in self.symbols.items()
                   if symbol == name or symbol.startswith('_Z' + str(len(name)) + name)]
        assert len(matches) == 1, (name, matches)
        return matches[0]

    def read(self, address, size):
        return bytes(self.cpu.mem_read(address, size))

    def word(self, address):
        return struct.unpack('<I', self.read(address, 4))[0]

    def put(self, address, value):
        self.cpu.mem_write(address, struct.pack('<I', value))

    def mmio_write(self, cpu, access, address, size, value, data):
        assert address in ALLOWED and size == 4, (hex(address), size)
        self.writes.append((address, value))

    def rf_call(self, cpu, address, size, data):
        if address not in self.vendor:
            return
        name = self.vendor[address]
        a0, a1, a2 = [cpu.reg_read(r) for r in
                      (UC_RISCV_REG_A0, UC_RISCV_REG_A1, UC_RISCV_REG_A2)]
        self.events.append((name, a0))
        assert self.word(CONF1) & SHARED == SHARED
        assert self.word(self.address('s_HfUsers')) > 0
        if name == 'phy_init_param_set':
            assert a0 == 1
        elif name == 'phy_bbpll_en_usb':
            assert a0 == 1
        elif name == 'register_chipv7_phy':
            assert a2 == 2 and not self.rf_open
            assert self.read(a1 + 4, 6) == bytes.fromhex('02ab11223344')
            assert self.read(a0, 4) == bytes.fromhex('0a005050')
            assert self.word(CONF1) & 0x1ff == 0x1ff
            self.cal_count += 1
            self.rf_open = self.cal_result in (0, 1)
            cpu.reg_write(UC_RISCV_REG_A0, self.cal_result)
        elif name == 'phy_close_rf':
            assert self.rf_open and not self.wifi_rx
            self.rf_open = False
            self.close_count += 1
        else:
            # Reception goes on with the RF open. It is turned off on every
            # stop, after a failed calibration too, as esp_phy_disable does.
            assert a0 in (0, 1) and (self.rf_open or not a0)
            self.wifi_rx = bool(a0)

    def call(self, target, *args):
        address = self.address(target) if isinstance(target, str) else target
        before = self.cpu.reg_read(UC_RISCV_REG_MSTATUS)
        self.cpu.reg_write(UC_RISCV_REG_SP, 0x100000)
        self.cpu.reg_write(UC_RISCV_REG_RA, STOP)
        for register, value in zip((UC_RISCV_REG_A0, UC_RISCV_REG_A1), args):
            self.cpu.reg_write(register, value)
        self.cpu.emu_start(address, STOP, count=100000)
        assert self.cpu.reg_read(UC_RISCV_REG_PC) == STOP
        assert self.cpu.reg_read(UC_RISCV_REG_MSTATUS) == before
        return self.cpu.reg_read(UC_RISCV_REG_A0)

    def start(self, owner):
        if owner == 'bt':
            assert self.call('Esp32BtPhyEnable') == 1
            assert self.call('Esp32BtPhyCalibrate') == 0
            self.call('Esp32C6ModemCalibrationEnd')
        else:
            assert self.call('TestWifiOn') == 1
            assert self.wifi_rx
            assert self.word(LP_CLOCK) & WIFIPWR
            assert self.word(LP_MAP) & WIFIPWR_ACTIVE
        assert self.call('Esp32ClockSleepAllowed') == 0

    def stop(self, owner):
        if owner == 'bt':
            self.call('Esp32BtPhyDisable')
        else:
            self.call('TestWifiOff')

    def restored(self):
        assert not self.rf_open and not self.wifi_rx
        assert {address: self.word(address) for address in REGISTERS} == self.initial
        assert self.call('Esp32ClockSleepAllowed') == 1
        assert self.word(self.address('s_HfUsers')) == 0


def check(path):
    cases = 0
    # Wi-Fi and Bluetooth may start and stop in either order. These are
    # clock/RF lifetime checks; the model does not run two radio protocols.
    for seed in (0, 0xa5a5a5a5):
        for interrupts in (0, 8):
            for order in permutations(('wifi', 'bt')):
                for release in permutations(order):
                    m = Machine(path, seed, interrupts)
                    for owner in order:
                        m.start(owner)
                    assert m.cal_count == 1
                    held = set(order)
                    for owner in release:
                        m.stop(owner)
                        held.remove(owner)
                        assert m.rf_open == bool(held)
                        assert m.wifi_rx == ('wifi' in held)
                        assert m.word(CONF1) & SHARED == (SHARED if held else seed & SHARED)
                        assert m.word(CONF1) & BT_BB == (BT_BB if 'bt' in held else seed & BT_BB)
                        assert m.word(CONF1) & WIFI == (WIFI if 'wifi' in held else seed & WIFI)
                        if 'wifi' in held:
                            assert m.word(LP_CLOCK) & WIFIPWR
                            assert m.word(LP_MAP) & WIFIPWR_ACTIVE
                    m.restored()
                    assert m.close_count == 1
                    cases += 1
    # C6 ECO1 routes the Bluetooth timer through WIFIPWR. Exercise both
    # release orders with a live timer, and retain externally enabled bits.
    # These checks cover register ownership only, never radio reception.
    for seed in (0, 0xa5a5a5a5):
        for revision in (0, 1):
            for order in permutations(('wifi', 'bt')):
                for release in permutations(order):
                    m = Machine(path, seed)
                    m.put(0x600b0850, revision << 18)
                    for owner in order:
                        m.start(owner)
                        if owner == 'bt':
                            assert m.call('SystemPeriphClockSet', 1, 100000) == 100000
                    m.stop(release[0])
                    if release[1] == 'bt':
                        assert m.call('SystemPeriphClockGet', 1) == 100000
                    else:
                        assert m.word(LP_CLOCK) & WIFIPWR
                        assert m.word(LP_MAP) & WIFIPWR_ACTIVE
                    m.stop(release[1])
                    m.restored()
                    cases += 1
    # A second start is refused and takes nothing. Wi-Fi alone takes no
    # Bluetooth clock; a new start after a stop calibrates again.
    m = Machine(path)
    m.start('wifi')
    assert m.call('TestWifiOn') == 0
    assert m.word(CONF) & BT == 0 and m.word(CONF1) & BT_BB == 0
    assert m.word(m.address('s_HfUsers')) == 1
    m.stop('wifi')
    m.restored()
    m.start('wifi')
    assert m.cal_count == 2 and m.close_count == 1
    # MAC reset: a pulse of its bit, the other bits kept
    m.put(RESET, 0x80100020)
    m.call('Esp32WifiReset')
    assert m.word(RESET) == 0x80100020
    assert m.writes[-2:] == [(RESET, 0x80100420), (RESET, 0x80100020)]
    m.stop('wifi')
    m.restored()

    # Both full-calibration success values and a failure: the stop gives
    # back what the failed start took, and a new start calibrates again.
    for status in (0, 1, 42):
        m = Machine(path)
        m.cal_result = status
        assert m.call('TestWifiOn') == (1 if status < 2 else 0)
        assert m.wifi_rx == (status < 2)
        assert m.word(CONF1) & WIFI == WIFI
        m.stop('wifi')
        m.restored()
        m.cal_result = 0
        m.start('wifi')
        assert m.cal_count == 2
        m.stop('wifi')
        m.restored()
    # HF refusal and an RC clock: nothing is taken or written
    for failure in ('clock', 'rc'):
        m = Machine(path)
        if failure == 'clock':
            m.put(m.address('SystemCoreClock'), 0)
        else:
            m.put(m.address('g_McuOsc'), 0)  # OSC_TYPE_RC
        assert m.call('TestWifiOn') == 0
        assert not m.events and not m.writes
        m.stop('wifi')
        m.restored()
    return cases


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prefix', default='riscv-none-elf-')
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix='wifi-phy-') as directory:
        for opt in ('-O0', '-Os'):
            elf = build(Path(directory), args.prefix, opt)
            cases = check(elf)
            print(f'C6 radio {opt}: {cases} ownership orders, second start, reset, calibration and clock failures PASS')


if __name__ == '__main__':
    main()
