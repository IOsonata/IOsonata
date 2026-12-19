#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 I-SYST inc.
"""Check Wi-Fi crypto against OpenSSL with software and C6 register backends.
Requires GCC/G++, OpenSSL development files and the repository's micro-ecc.
The hardware model is test code; no production driver changes are made for it.
"""
from pathlib import Path
import os
import argparse
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
SOURCES = ['src/device.cpp', 'src/device_intrf.cpp', 'src/crypto/crypto.cpp',
           'src/crypto/crypto_aes_modes.cpp', 'src/crypto/crypto_aes_soft.cpp',
           'src/crypto/crypto_softsha256.cpp', 'src/crypto/crypto_softsha1.cpp',
           'src/isha1.c', 'src/crypto/crypto_softrng.cpp', 'src/crypto/crypto_uecc.cpp',
           'src/crypto/crypto_p256.cpp', 'micro-ecc/uECC.c',
           'RISCV/Espressif/src/wifi_crypto_esp32c6.cpp', 'tests/esp32/wifi_crypto_test.cpp']

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--backend', action='append', choices=('software', 'ESP32C6'))
args = parser.parse_args()

with tempfile.TemporaryDirectory(prefix='wifi-crypto-') as directory:
    out = Path(directory)
    (out / 'coredev').mkdir()
    (out / 'coredev/interrupt.h').write_text('#pragma once\n#include <stdint.h>\n'
        'inline uintptr_t DisableInterrupt() { return 0; }\n'
        'inline void EnableInterrupt(uintptr_t) {}\n')
    # Reuse the existing register model, omitting its standalone test main.
    model = (ROOT / 'tests/crypto/esp_model.cpp').read_text()
    boundary = 'extern int CryptoEngineTest();'
    assert model.count(boundary) == 1
    (out / 'register_model.cpp').write_text(model.split(boundary)[0] +
        '\nvoid WifiCryptoTestTimeout(bool Aes, bool Sha) { s_Timeout = Aes; s_ShaTimeout = Sha; }\n')
    for backend in args.backend or ('software', 'ESP32C6'):
        for opt in ('-O0', '-Os', '-O2'):
            flags = [opt, '-g', '-ffunction-sections', '-fdata-sections',
                     '-fsanitize=address,undefined', '-fno-omit-frame-pointer', '-fno-pie',
                     '-DuECC_ENABLE_VLI_API=1', '-Wall', '-Wextra', '-Werror']
            inc = ['-I' + str(p) for p in (out, ROOT / 'include', ROOT / 'micro-ecc', ROOT / 'tests/crypto',
                   ROOT / 'RISCV/Espressif/include', ROOT / 'RISCV/Espressif/ESP32C/ESP32C6/lib/include')]
            sources = [ROOT / p for p in SOURCES]
            if backend == 'software':
                sources.append(ROOT / 'src/crypto/crypto_default.cpp')
            else:
                flags += ['-DESP32C6', '-DWIFI_CRYPTO_C6_MODEL', '-DESP32_CRYPTO_POLL_MAX=32',
                          '-DESP32_RNG_MODEL_DISABLED', '-include', str(ROOT / 'tests/crypto/esp_model.h')]
                sources += [ROOT / 'RISCV/Espressif/src/crypto_esp32.cpp', out / 'register_model.cpp']
            objects = []
            for n, source in enumerate(sources):
                obj = out / f'{n}.o'
                compiler = ['gcc', '-std=gnu17'] if source.suffix == '.c' else [
                    'g++', '-std=gnu++23', '-fno-rtti', '-fno-exceptions']
                extra = ['-Wno-unused-parameter'] if source.name == 'uECC.c' else []
                subprocess.run([*compiler, *flags, *extra, *inc, '-c', source, '-o', obj], check=True)
                objects.append(obj)
            exe = out / 'wifi_crypto'
            subprocess.run(['g++', *flags, '-no-pie', '-Wl,--gc-sections', *objects, '-lcrypto', '-o', exe], check=True)
            print(backend, opt, flush=True)
            subprocess.run([exe], check=True, env={**os.environ, 'ASAN_OPTIONS': 'detect_leaks=0'})
