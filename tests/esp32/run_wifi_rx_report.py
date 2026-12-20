#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 I-SYST inc.
"""Check the read-only RX report in managed station images, without modeling RF.

Counter field layout is from the pinned C6 dbg_read_rx_count. Verify extraction
and no MMIO/DMA/interrupt mutation. Logging is a test double; production code
and the managed ELF are unchanged.
"""
import argparse
from pathlib import Path

from unicorn.riscv_const import (UC_RISCV_REG_A1, UC_RISCV_REG_A2,
                                UC_RISCV_REG_A3, UC_RISCV_REG_A4,
                                UC_RISCV_REG_A5, UC_RISCV_REG_A6,
                                UC_RISCV_REG_A7, UC_RISCV_REG_SP)
from run_wifi_mac_packet import Machine, BASE


class ReportMachine(Machine):
    def __init__(self, path):
        self.reports = []
        super().__init__(path)

    def code(self, cpu, address, size, data):
        if self.hooks.get(address) == 'log':
            pointer = cpu.reg_read(UC_RISCV_REG_A1)
            fmt = bytes(cpu.mem_read(pointer, 192)).split(b'\0')[0].decode()
            values = [cpu.reg_read(reg) for reg in
                      (UC_RISCV_REG_A2, UC_RISCV_REG_A3, UC_RISCV_REG_A4,
                       UC_RISCV_REG_A5, UC_RISCV_REG_A6, UC_RISCV_REG_A7)]
            if 'hw end=' in fmt:
                values.append(self.word(cpu.reg_read(UC_RISCV_REG_SP)))
            self.reports.append((fmt, values))
        super().code(cpu, address, size, data)


def check(path):
    m = ReportMachine(path)
    values = {0x30c: 0x12340001, 0x358: 0x23450002, 0x354: 0x00040003,
              0x364: 0x34560005, 0x380: 0x45670006, 0x37c: 0x56780007,
              0x360: 0x67890008, 0x35c: 0x789a0009,
              0x0d8: 0x287, 0x0e4: 0x38f, 0x800: 0x30000}
    for offset, value in values.items():
        m.put(BASE + offset, value)
    mmio = bytes(m.cpu.mem_read(BASE, 0x2000))
    dma = bytes(m.cpu.mem_read(m.dma, 18576))
    m.call('WifiMacPacketReceiveReport')
    assert len(m.reports) == 2
    assert m.reports[0][1][:5] == [1, 2, 3, 4, 5], m.reports
    assert m.reports[1][1] == [6, 7, 8, 9, 0x287, 0x38f, 0x30000], m.reports
    assert bytes(m.cpu.mem_read(BASE, 0x2000)) == mmio
    assert bytes(m.cpu.mem_read(m.dma, 18576)) == dma
    m.cpu.mem_write(m.address('s_bActive'), b'\0')
    m.call('WifiMacPacketReceiveReport')
    assert len(m.reports) == 2
    print(f'{path.parent.name}: RX report extraction and no MMIO/DMA/IRQ changes PASS; RF NOT MODELED')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('elf', type=Path, nargs='+')
    for path in parser.parse_args().elf:
        check(path)
