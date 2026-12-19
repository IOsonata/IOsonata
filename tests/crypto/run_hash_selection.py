#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 I-SYST inc.
"""Test the generic Crypto object, using real C SHA-1 and an archive link.
Requires gcc, g++, ar and OpenSSL development files. No hardware is exercised.
"""
from pathlib import Path
import os
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
SOURCES = ['src/device.cpp', 'src/device_intrf.cpp', 'src/crypto/crypto.cpp',
           'src/crypto/crypto_default.cpp', 'src/crypto/crypto_aes_modes.cpp',
           'src/crypto/crypto_aes_soft.cpp', 'src/crypto/crypto_softsha256.cpp',
           'src/crypto/crypto_softsha1.cpp', 'src/isha1.c',
           'src/crypto/crypto_softrng.cpp', 'src/crypto/crypto_uecc.cpp',
           'src/crypto/crypto_p256.cpp', 'micro-ecc/uECC.c']

with tempfile.TemporaryDirectory(prefix='crypto-hash-selection-') as temp:
    out = Path(temp)
    inc = ['-I' + str(ROOT / p) for p in ('include', 'micro-ecc')]
    for opt in ('-O0', '-Os', '-O2'):
        flags = [opt, '-g', '-Wall', '-Wextra', '-Werror', '-DuECC_ENABLE_VLI_API=1',
                 '-ffunction-sections', '-fdata-sections', '-fsanitize=address,undefined',
                 '-fno-omit-frame-pointer', '-fno-pie']
        objects = []
        for source in SOURCES:
            obj = out / (Path(source).stem + '.o')
            compiler = ['gcc', '-std=gnu17'] if source.endswith('.c') else [
                'g++', '-std=gnu++23', '-fno-exceptions', '-fno-rtti']
            vendor_flags = ['-Wno-unused-parameter'] if source == 'micro-ecc/uECC.c' else []
            subprocess.run([*compiler, *flags, *vendor_flags, *inc, '-c', str(ROOT / source),
                            '-o', str(obj)], check=True)
            objects.append(str(obj))
        archive = out / 'libcrypto-test.a'
        subprocess.run(['ar', 'rcs', str(archive), *objects], check=True)
        exe = out / 'hash_selection'
        subprocess.run(['g++', '-std=gnu++23', '-fno-exceptions', '-fno-rtti', *flags, *inc,
                        str(ROOT / 'tests/crypto/hash_selection_test.cpp'), str(archive),
                        '-Wl,--gc-sections', '-no-pie', '-lcrypto', '-o', str(exe)], check=True)
        print(opt, flush=True)
        subprocess.run([str(exe)], check=True,
                       env={**os.environ, 'ASAN_OPTIONS': 'detect_leaks=0'})
