#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 I-SYST inc.
"""Check managed WifiMacProbe images for independent PHY linkage.

This inspects real built images, their linker maps and managed configuration.
It does not emulate a radio or establish a hardware result.
"""

import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
BASE = ROOT / 'RISCV/Espressif/ESP32C/ESP32C6'
PROJECT = BASE / 'exemples/WifiMacProbe/ioc'
RADIO = ROOT.parent / 'external/esp32-ble'
SCRIPTS = {'gcc_esp32c6.ld', 'esp32c6.rom.ld', 'esp32c6.rom.api.ld',
           'esp32c6.rom.phy.ld'}
FORBIDDEN_ARCHIVES = re.compile(r'lib(?:core|net80211|pp|espnow|mesh)\.a\b')
REQUIRED = {'main', 'ResetEntry', 'UARTInit', 'SysLogInitNoTimer',
            'Esp32PhyEnable()', 'Esp32PhyCalibrate()', 'Esp32PhyDisable()',
            'Esp32C6WifiClockEnable', 'Esp32C6WifiClockDisable',
            'Esp32C6WifiPhyClockEnable', 'Esp32C6WifiPhyClockDisable',
            'Esp32C6WifiPhyCalibrationEnd', 'Esp32C6WifiReset',
            'register_chipv7_phy', 'phy_close_rf', 'phy_printf'}
FORBIDDEN_SYMBOLS = {'WifiInit', 'WifiConnect', 'IpInit', 'TimerInit',
                     'esp_wifi_init_internal', 'esp_wifi_start',
                     'esp_wifi_internal_tx', 'hal_init', 'ppRxPkt', 'ppTxPkt'}


def require(condition, message):
    if not condition:
        raise ValueError(message)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def run(prefix, command, *args):
    return subprocess.check_output([prefix + command, *map(str, args)], text=True)


def check_project():
    description = ET.parse(PROJECT / '.project')
    require(not description.findall('./projects/project'),
            'Application must reuse a prebuilt MCU archive')
    settings = ET.parse(PROJECT / '.cproject')
    configs = settings.findall('.//configuration')
    require({c.get('name') for c in configs} == {'Debug', 'Release'},
            'Expected managed Debug and Release configurations')
    for config in configs:
        builders = config.findall('.//builder')
        require(builders and all(b.get('managedBuildOn') == 'true' for b in builders),
                'Managed builds must remain enabled')
        linkers = [t for t in config.findall('.//tool')
                   if t.get('superClass', '').endswith(('.c.linker', '.cpp.linker'))]
        require(len(linkers) == 2, 'Expected C and C++ linker settings')
        for linker in linkers:
            values = {o.get('superClass', '').rsplit('.', 1)[-1]:
                      [v.get('value').strip('"') for v in o.findall('listOptionValue')]
                      for o in linker.findall('option')}
            require(values.get('libs') == ['IOsonata_ESP32C6', 'phy'],
                    'Only the IOsonata and PHY archives belong in this probe')
            require({Path(p).name for p in values.get('scriptfile', [])} == SCRIPTS,
                    'Unexpected or missing ROM linker map')


def check_inputs():
    manifest = json.loads((ROOT / 'Installer/esp32_ble_files.json').read_text())
    records = {}
    for group in manifest.values():
        for item in group['files'].values():
            name = Path(item['path']).name
            if not item['path'].startswith('esp32c6/') or (name != 'libphy.a' and name not in SCRIPTS):
                continue
            path = RADIO / item['path']
            actual = digest(path)
            require(actual == item['sha256'], 'Pinned input mismatch: ' + str(path))
            records[name] = actual
    require(set(records) == {'libphy.a'} | (SCRIPTS - {'gcc_esp32c6.ld'}),
            'Incomplete PHY/ROM input verification')
    return records


def check_image(prefix, elf):
    elf = elf.resolve()
    mode = elf.parent.name
    require(mode in ('Debug', 'Release'), 'Image must be in its managed configuration directory')
    binary = elf.with_suffix('.bin')
    mapping = elf.with_suffix('.map').read_text()
    require(binary.read_bytes()[:8] == bytes.fromhex('1d04dbae1d04dbae'),
            'Missing C6 Direct Boot header')
    require(not FORBIDDEN_ARCHIVES.search(mapping), 'Vendor MAC archive found in linker map')
    require('libphy.a(' in mapping, 'PHY archive did not contribute any objects')
    loads = re.findall(r'^LOAD\s+(.*libIOsonata_ESP32C6\.a)\s*$', mapping, re.M)
    require(len(loads) == 1, 'Expected one prebuilt MCU archive')
    library = (elf.parent / loads[0]).resolve()
    require(library == (BASE / 'lib/ioc' / mode / 'libIOsonata_ESP32C6.a').resolve(),
            'MCU archive does not match the application configuration')
    definitions = {}
    for line in run(prefix, 'nm', '-C', '--defined-only', elf).splitlines():
        parts = line.split(maxsplit=2)
        if len(parts) == 3:
            definitions[parts[2]] = (int(parts[0], 16), parts[1])
    require(REQUIRED <= definitions.keys(),
            'Missing required functions: ' + str(sorted(REQUIRED - definitions.keys())))
    require(not FORBIDDEN_SYMBOLS.intersection(definitions),
            'Unexpected station, packet engine or Timer implementation linked')
    require(definitions['ResetEntry'][0] == 0x42000008, 'Incorrect Direct Boot entry')
    require(not run(prefix, 'nm', '-u', elf).strip(), 'Unresolved ELF symbols')
    require(definitions['phy_printf'][1].upper() == 'T',
            'PHY logging must use the existing SysLog implementation, not a ROM alias')
    return {'configuration': mode, 'elf_sha256': digest(elf),
            'bin_sha256': digest(binary), 'bin_bytes': binary.stat().st_size,
            'mcu_archive_sha256': digest(library),
            'mcu_archive_members': len(run(prefix, 'ar', 't', library).splitlines()),
            'size': run(prefix, 'size', elf).strip(),
            'hardware_result': 'NOT RUN'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('elf', nargs='+', type=Path)
    parser.add_argument('--prefix', default='riscv-none-elf-')
    parser.add_argument('--output', type=Path, help='Optional JSON result file')
    args = parser.parse_args()
    check_project()
    inputs = check_inputs()
    images = [check_image(args.prefix, path) for path in args.elf]
    for image in images:
        print(image['configuration'] + ': independent PHY link PASS; hardware NOT RUN')
        print(image['size'])
    if args.output:
        args.output.write_text(json.dumps({'inputs': inputs, 'images': images}, indent=2) + '\n')


if __name__ == '__main__':
    main()
