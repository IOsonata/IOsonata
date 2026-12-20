#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 I-SYST inc.
"""Check real managed C6 packet-test images; this is not a radio model."""

import argparse
import json
from pathlib import Path
import re
import xml.etree.ElementTree as ET

import check_wifi_mac_probe as probe

PROJECT = probe.BASE / 'exemples/WifiMacPacketTest/ioc'
SOURCES = {'wifi_mac_packet_test.cpp', 'wifi_mac_packet_esp32c6.cpp',
           'wifi_mac_packet_format.cpp'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('elf', nargs='+', type=Path)
    parser.add_argument('--prefix', default='riscv-none-elf-')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    probe.PROJECT = PROJECT
    probe.check_project()
    inputs = probe.check_inputs()
    links = ET.parse(PROJECT / '.project').findall('.//link')
    actual = {Path(x.findtext('name')).name for x in links
              if x.findtext('name').endswith('.cpp')}
    probe.require(actual == SOURCES, 'Unexpected managed packet-test sources')
    probe.REQUIRED |= {'chip_v7_set_chan', 'phy_get_max_pwr', 'phy_wifi_enable_set',
                       'Esp32EnableSourceIrq', 'Esp32DisableSourceIrq',
                       'Esp32C6ModemRamEnable', 'Esp32C6ModemRamDisable',
                       'AppEvtHandlerQue', 'AppCheckStatus', 'IOsonataRiscvCycle32'}
    images = []
    for elf in args.elf:
        result = probe.check_image(args.prefix, elf)
        symbols = probe.run(args.prefix, 'nm', '-S', '-C', '--defined-only', elf)
        # One allocation bounds the modem's permitted descriptor/buffer SRAM.
        for name, size in [('s_Dma', 96 + 8 * 2052 + 12 + 260)]:
            matches = re.findall(r'^([0-9a-f]+) ([0-9a-f]+) [a-zA-Z] ' +
                                 re.escape(name) + r'$', symbols, re.M)
            probe.require(len(matches) == 1, 'Missing or ambiguous DMA object ' + name)
            address, count = (int(x, 16) for x in matches[0])
            probe.require(address % 4 == 0 and count == size and
                          0x40810000 <= address < address + count <= 0x40880000,
                          'DMA object outside aligned C6 SRAM: ' + name)
            result['dma_sram_start'] = hex(address)
            result['dma_sram_bytes'] = count
        result['packet_hardware_result'] = 'NOT RUN'
        images.append(result)
        print(result['configuration'] + ': managed independent packet link PASS; hardware NOT RUN')
        print(result['size'])
    if args.output:
        args.output.write_text(json.dumps({'inputs': inputs, 'images': images}, indent=2) + '\n')


if __name__ == '__main__':
    main()
