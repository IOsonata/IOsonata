#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 I-SYST inc.
"""Check the portable station API; private station/radio boundary is a fixture."""
import argparse
from pathlib import Path
import subprocess
import tempfile
import wifi_wpa_build as wpa


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--package', type=Path, default=wpa.ROOT.parent / 'external/esp32-wifi')
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as directory:
        out = Path(directory)
        for opt in ('-O0', '-Os'):
            flags = [opt, '-g', '-ffunction-sections', '-fdata-sections',
                     '-fsanitize=address,undefined', '-fno-omit-frame-pointer',
                     '-I' + str(wpa.ROOT / 'include'),
                     '-I' + str(wpa.ROOT / 'RISCV/Espressif/ESP32C/ESP32C6/lib/include')]
            objects = []
            for n, path in enumerate(('RISCV/Espressif/src/wifi_device_esp32c6.cpp',
                        'RISCV/Espressif/src/wifi_request_esp32c6.cpp', 'src/device_intrf.cpp',
                        'tests/esp32/wifi_device_test.cpp', 'tests/esp32/wifi_device_c_test.c')):
                source = wpa.ROOT / path
                cpp = source.suffix == '.cpp'
                obj = out / f'{n}.o'
                extra = wpa.flags(args.package.resolve(), source) if n in (0, 1, 3) else []
                subprocess.run(['g++' if cpp else 'gcc', *flags, *extra,
                                *(['-std=c++20', '-fno-exceptions', '-fno-rtti'] if cpp else ['-std=c17']),
                                '-c', source, '-o', obj], check=True)
                objects.append(obj)
            exe = out / 'wifi_device'
            subprocess.run(['g++', '-fsanitize=address,undefined', '-no-pie', '-Wl,--gc-sections',
                            *objects, '-o', exe], check=True)
            print(opt, flush=True)
            subprocess.run([exe], check=True)


if __name__ == '__main__':
    main()
