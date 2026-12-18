#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Compare C6 regulatory bytes with pinned Espressif data and execute its lookup."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import struct
import subprocess
import tempfile
import xml.etree.ElementTree as ET

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_RISCV, UC_MODE_RISCV32
from unicorn.riscv_const import (UC_RISCV_REG_A0, UC_RISCV_REG_PC,
                                UC_RISCV_REG_RA, UC_RISCV_REG_SP)

ROOT = Path(__file__).resolve().parents[2]


def reference(package):
    manifest = json.loads((ROOT / 'Installer/esp32_wifi_files.json').read_text())
    item = manifest['esp-idf']['files']['components/esp_wifi/regulatory/esp_wifi_regulatory.c']
    raw = (package / item['path']).read_bytes()
    assert hashlib.sha256(raw).hexdigest() == item['sha256']
    source = raw.decode().split('#else\n')[1].split('#endif')[0]
    enum = source.split('typedef enum {')[1].split('}')[0]
    types = {name.strip(): index for index, name in enumerate(enum.strip().split(','))
             if name.strip()}
    countries = re.findall(r'\{"([A-Z0-9]{2})", (ESP_WIFI_REGULATORY_TYPE_\w+)\}', source)
    assert len(countries) == 176 and len(dict(countries)) == 176
    domain = b''.join(name.encode() + bytes([types[kind]]) for name, kind in countries)
    rules = []
    for count, data in re.findall(
            r'\{\s*(\d+),\s*/\* Number of rules \*/\s*\{(.*?)\}\s*\},', source, re.S):
        values = [tuple(map(int, row)) for row in re.findall(
            r'\{\s*(\d+),\s*(\d+),\s*(\d+),\s*(\d+),\s*(\d+),\s*(\d+)\s*\}', data)]
        assert len(values) == int(count) <= 2
        encoded = bytes([int(count), 0])
        for start, end, bandwidth, power, dfs, reserved in values:
            encoded += struct.pack('<BBH', start, end,
                                   bandwidth | (power << 3) | (dfs << 9) | (reserved << 10))
        rules.append(encoded.ljust(10, b'\0'))
    assert len(rules) == types['ESP_WIFI_REGULATORY_TYPE_MAX'] == 22
    return countries, types, domain, b''.join(rules)


def build(out, prefix, package, opt):
    archive = package / 'esp32c6/libnet80211.a'
    manifest = json.loads((ROOT / 'Installer/esp32_wifi_files.json').read_text())
    expected = manifest['esp32-wifi-lib']['files']['esp32c6/libnet80211.a']['sha256']
    assert hashlib.sha256(archive.read_bytes()).hexdigest() == expected
    vendor = out / 'ieee80211_regdomain.o'
    vendor.write_bytes(subprocess.check_output([prefix + 'ar', 'p', archive, vendor.name]))
    flags = ['-march=rv32imc_zicsr', '-mabi=ilp32', opt,
             '-ffunction-sections', '-fdata-sections']
    obj = out / 'regulatory.o'
    subprocess.run([prefix + 'g++', *flags, '-std=gnu++23', '-Wall', '-Wextra',
                    '-Werror', '-fno-exceptions', '-fno-rtti', '-c',
                    ROOT / 'RISCV/Espressif/src/wifi_reg_esp32c6.cpp', '-o', obj], check=True)
    runtime = subprocess.check_output([prefix + 'gcc', *flags,
                                      '-print-file-name=libc.a'], text=True).strip()
    elf = out / 'regulatory.elf'
    subprocess.run([prefix + 'ld', '--gc-sections', '--no-relax', '-Ttext=0x10000',
                    '-Tdata=0x80000', '-e', 'ieee80211_get_regdomain',
                    obj, vendor, runtime, '-o', elf], check=True)
    return elf


def check(path, expected):
    countries, types, domain, rules = expected
    cpu = Uc(UC_ARCH_RISCV, UC_MODE_RISCV32)
    cpu.mem_map(0x1000, 0x110000)
    with path.open('rb') as stream:
        elf = ELFFile(stream)
        for segment in elf.iter_segments():
            if segment['p_type'] == 'PT_LOAD':
                cpu.mem_write(segment['p_vaddr'], segment.data())
        symbols = {s.name: s for s in elf.get_section_by_name('.symtab').iter_symbols()
                   if s.name and s['st_shndx'] != 'SHN_UNDEF'}
        for name, raw in (('regdomain_table', domain), ('regulatory_data', rules)):
            symbol = symbols[name]
            assert symbol['st_info']['bind'] == 'STB_GLOBAL'
            assert symbol['st_size'] == len(raw)
            assert not elf.get_section(symbol['st_shndx'])['sh_flags'] & 1  # read-only
            assert bytes(cpu.mem_read(symbol['st_value'], len(raw))) == raw
        entry = symbols['ieee80211_get_regdomain']['st_value']
        base = symbols['regulatory_data']['st_value']
    # Execute the actual pinned lookup for all countries, including its default.
    for name, kind in [*countries, ('ZZ', None), ('ca', None), ('\0\0', None)]:
        cpu.mem_write(0x100000, name.encode() + b'\0')
        cpu.reg_write(UC_RISCV_REG_A0, 0x100000)
        cpu.reg_write(UC_RISCV_REG_SP, 0x108000)
        cpu.reg_write(UC_RISCV_REG_RA, 0x10f000)
        cpu.emu_start(entry, 0x10f000, count=100000)
        assert cpu.reg_read(UC_RISCV_REG_PC) == 0x10f000
        assert cpu.reg_read(UC_RISCV_REG_A0) == (base + 10 * types[kind] if kind else 0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prefix', default='riscv-none-elf-')
    parser.add_argument('--package', type=Path, default=ROOT.parent / 'external/esp32-wifi')
    args = parser.parse_args()
    expected = reference(args.package)
    project = ROOT / 'RISCV/Espressif/ESP32C/ESP32C6/lib/ioc/.project'
    names = [link.findtext('name') for link in ET.parse(project).findall('linkedResources/link')]
    assert names.count('src/net/wifi_reg_esp32c6.cpp') == 1
    with tempfile.TemporaryDirectory(prefix='wifi-regulatory-') as directory:
        for opt in ('-O0', '-Os'):
            elf = build(Path(directory), args.prefix, args.package, opt)
            check(elf, expected)
            print(f'ESP32-C6 Wi-Fi regulatory {opt}: 176 countries, 22 rule sets, '
                  '179 archive lookups PASS (RF not exercised)')


if __name__ == '__main__':
    main()
