#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 I-SYST inc.
"""Run the actual generic LTE subsystem with a scripted modem port.

Builds src/lte/lte.cpp with the CFIFO and a host test that feeds URCs and
faults the way a modem port reports them. Checked with and without the socket
port linked, and with the optional signal diagnostics logger absent. Signal
queries use scripted +CESQ responses and AT errors. No SDK, modem or cellular
network is needed.
"""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
ENV = dict(os.environ, ASAN_OPTIONS='detect_leaks=0:abort_on_error=1',
           UBSAN_OPTIONS='halt_on_error=1:print_stacktrace=1')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, default=ROOT / 'src/lte/lte.cpp',
                        help='alternate LTE core source, for regression negative controls')
    args = parser.parse_args()
    san = ['-g', '-fsanitize=address,undefined', '-fno-omit-frame-pointer',
           '-fno-pie', '-no-pie', '-ffunction-sections', '-fdata-sections']
    with tempfile.TemporaryDirectory(prefix='iosonata-lte-core-') as tmp:
        for opt in ('-O0', '-O2'):
            cfifo = Path(tmp, 'cfifo.o')
            subprocess.run(['gcc', '-std=gnu17', '-Wall', '-Wextra', '-Werror', opt, *san,
                            '-I' + str(ROOT / 'include'), '-c',
                            str(ROOT / 'src/cfifo.c'), '-o', str(cfifo)], check=True)
            for variant in ((), ('-DLTE_TEST_NO_SOCKETS',), ('-DLTE_TEST_NO_LOG',)):
                binary = Path(tmp, 'lte_core_test')
                subprocess.run(['g++', '-std=gnu++17', '-Wall', '-Wextra', '-Werror',
                                '-Wno-missing-field-initializers', '-fno-exceptions',
                                '-fno-rtti', opt, *san, *variant,
                                '-I' + str(ROOT / 'include'),
                                str(ROOT / 'tests/net/lte_core_test.cpp'), str(args.source),
                                str(cfifo), '-Wl,--gc-sections', '-o', str(binary)],
                               check=True)
                subprocess.run([str(binary)], check=True, env=ENV, timeout=20)
            print(opt + ': LTE core under ASan/UBSan PASS', flush=True)


if __name__ == '__main__':
    main()
