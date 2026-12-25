#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 I-SYST inc.
"""Run the actual ESP32 radio RNG engine on the host, and check that the four
ESP32-C libraries link it. Mutants of the source must fail the test."""
import os
from pathlib import Path
import subprocess
import tempfile
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / 'RISCV/Espressif/src/crypto_rng_esp32radio.cpp'
FLAGS = ['g++', '-std=gnu++23', '-Wall', '-Wextra', '-Werror',
         '-ffunction-sections', '-fdata-sections', '-Wl,--gc-sections',
         '-fsanitize=address,undefined', '-fno-sanitize-recover=all',
         '-I' + str(ROOT / 'include'), '-I' + str(ROOT / 'RISCV/Espressif/include'),
         '-I' + str(ROOT / 'RISCV/Espressif/ESP32C/ESP32C6/lib/include')]
MUTANTS = (
    ('!IsSecure() || Esp32WifiRandom', 'Esp32WifiRandom'),
    ('vbValid && Esp32PhyRunning()', 'vbValid'),
    ('\t\tCryptoSecureWipe(pOut, Len);\n', ''),
)


def build_run(tmp, source, opt, name):
    exe = tmp / name
    subprocess.run([*FLAGS, opt, str(ROOT / 'tests/esp32/crypto_rng_radio_test.cpp'),
                    str(source), str(ROOT / 'src/device.cpp'),
                    str(ROOT / 'src/device_intrf.cpp'), '-o', str(exe)], check=True)
    return subprocess.run([str(exe)], capture_output=True, text=True,
                          env=dict(os.environ, ASAN_OPTIONS='detect_leaks=0'))


def main():
    for chip in ('C3', 'C5', 'C61', 'C6'):
        project = ROOT / f'RISCV/Espressif/ESP32C/ESP32{chip}/lib/ioc/.project'
        links = {link.findtext('name'): link.findtext('locationURI')
                 for link in ET.parse(project).findall('linkedResources/link')}
        assert links.get('src/crypto/crypto_rng_esp32radio.cpp') == \
            'PARENT-4-PROJECT_LOC/src/crypto_rng_esp32radio.cpp', chip
    print('ESP32-C3, C5, C61 and C6 libraries link the radio RNG PASS', flush=True)
    with tempfile.TemporaryDirectory(prefix='iosonata-rng-radio-') as directory:
        tmp = Path(directory)
        for opt in ('-O0', '-O2'):
            result = build_run(tmp, SOURCE, opt, 'rng' + opt)
            print(result.stdout, end='', flush=True)
            assert result.returncode == 0, result.stderr
        text = SOURCE.read_text()
        for index, (old, new) in enumerate(MUTANTS):
            assert text.count(old) == 1, old
            mutant = tmp / f'mutant{index}.cpp'
            mutant.write_text(text.replace(old, new))
            result = build_run(tmp, mutant, '-O0', f'mutant{index}')
            assert result.returncode != 0, f'mutant {index} not caught'
        print(f'ESP32 radio RNG: {len(MUTANTS)} source mutants caught PASS', flush=True)


if __name__ == '__main__':
    main()
