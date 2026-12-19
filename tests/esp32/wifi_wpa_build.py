# SPDX-License-Identifier: MIT
# Copyright (c) 2026 I-SYST inc.
"""Pinned WPA source selection shared by the C6 link and execution checks."""
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SOURCES = ('rsn_supp/wpa.c', 'rsn_supp/pmksa_cache.c', 'rsn_supp/wpa_ie.c',
           'common/wpa_common.c', 'utils/common.c', 'utils/wpabuf.c',
           'crypto/sha1.c', 'crypto/sha256.c', 'crypto/sha1-prf.c',
           'crypto/sha256-prf.c', 'crypto/aes-wrap.c', 'crypto/aes-unwrap.c')
ADAPTERS = ('wifi_wpa_os_esp32c6.cpp', 'wifi_wpa_esp32c6.cpp', 'wifi_wpa_crypto_esp32c6.cpp', 'wifi_request_esp32c6.cpp', 'wifi_device_esp32c6.cpp')


def sources(package):
    return [package / 'wpa/src' / p for p in SOURCES] + [ROOT / 'RISCV/Espressif/src' / p for p in ADAPTERS]


def flags(package, source):
    if source.name == 'wifi_wpa_crypto_esp32c6.cpp':
        return []  # Uses IOsonata crypto/crypto.h, not the vendor header.
    wpa = package / 'wpa'
    paths = [ROOT / 'RISCV/Espressif/ESP32C/ESP32C6/lib/include/wpa',
             wpa / 'port/include', wpa / 'src', wpa / 'src/utils',
             wpa / 'include', wpa / 'include/utils', wpa / 'esp_supplicant/src', wpa / 'esp_include']
    return ['-DESP_SUPPLICANT', *['-I' + str(p) for p in paths]]
