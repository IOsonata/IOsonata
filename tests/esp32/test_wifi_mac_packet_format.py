#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 I-SYST inc.
"""Compile and run the actual packet-format functions; no driver/IRQ/DMA model."""

import argparse
import os
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cxx', default='g++')
    parser.add_argument('--sanitize', action='store_true')
    args = parser.parse_args()
    flags = ['-I' + str(ROOT.parents[1] / 'RISCV/Espressif/ESP32C/ESP32C6/lib/include'), '-std=c++17', '-Wall', '-Wextra', '-Werror', '-O1', '-g']
    if args.sanitize:
        flags += ['-fsanitize=address,undefined', '-fno-omit-frame-pointer']
    env = os.environ.copy()
    if args.sanitize:
        # LeakSanitizer cannot attach in ptrace-based execution environments.
        # This test uses fixed arrays. ASan and UBSan remain fully enabled.
        env['ASAN_OPTIONS'] = env.get('ASAN_OPTIONS', '') + ':detect_leaks=0'
    # The C6 (Wi-Fi MAC version 2), C61 and C5 (version 3) and C3 receive
    # metadata differ
    for chip in ('ESP32C6', 'ESP32C61', 'ESP32C5', 'ESP32C3'):
        with tempfile.TemporaryDirectory(prefix='iosonata-packet-format-') as work:
            binary = Path(work) / 'packet-format'
            subprocess.run([args.cxx, *flags, '-D' + chip,
                            str(ROOT.parents[1] / 'RISCV/Espressif/src/wifi_mac_packet_format.cpp'),
                            str(ROOT / 'wifi_mac_packet_format_test.cpp'), '-o', str(binary)],
                           check=True)
            print(chip, end=': ', flush=True)
            subprocess.run([str(binary)], env=env, check=True)


if __name__ == '__main__':
    main()
