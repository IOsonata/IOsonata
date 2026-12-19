#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Check the existing SHA-1 utility and independent contexts against OpenSSL."""
from pathlib import Path
import os
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]


def main():
    with tempfile.TemporaryDirectory(prefix='iosonata-sha1-') as tmp:
        out = Path(tmp)
        for opt in ('-O0', '-Os', '-O2'):
            flags = [opt, '-g', '-Wall', '-Wextra', '-Werror',
                     '-fsanitize=address,undefined', '-fno-omit-frame-pointer',
                     '-fno-pie', '-I' + str(ROOT / 'include')]
            subprocess.run(['gcc', '-std=c17', *flags, '-c', ROOT / 'src/isha1.c',
                            '-o', out / 'sha1.o'], check=True)
            subprocess.run(['g++', '-std=c++17', *flags, '-no-pie',
                            ROOT / 'tests/crypto/sha1_test.cpp', out / 'sha1.o',
                            '-lcrypto', '-o', out / 'test'], check=True)
            print(opt, flush=True)
            subprocess.run([out / 'test'], check=True,
                           env={**os.environ, 'ASAN_OPTIONS': 'detect_leaks=0'})


if __name__ == '__main__':
    main()
