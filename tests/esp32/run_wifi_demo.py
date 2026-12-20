#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 I-SYST inc.
"""Run the real Wi-Fi example setup against public API substitutes.

The test replaces station, IP/socket, Crypto entropy and clock operations.
It checks the application's connection and recovery decisions, not the
underlying MCU drivers, network stack, RF operation or hardware timing.
Use run_wifi_native.py for actual station/frame/lwIP packet integration.
"""
import os
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
BOARD = ROOT / 'RISCV/Espressif/ESP32C/ESP32C6/exemples/MqttDemo/src'


def main():
    env = dict(os.environ, ASAN_OPTIONS='detect_leaks=0:abort_on_error=1',
               UBSAN_OPTIONS='halt_on_error=1:print_stacktrace=1')
    with tempfile.TemporaryDirectory(prefix='iosonata-wifi-demo-') as directory:
        out = Path(directory)
        for configured in (False, True):
            text = (BOARD / 'wifi_config.h').read_text()
            if configured:
                text = text.replace('#define WIFI_DEMO_SSID ""', '#define WIFI_DEMO_SSID "test-only"')
                text = text.replace('#define WIFI_DEMO_PASSWORD ""', '#define WIFI_DEMO_PASSWORD "test-password"')
            (out / 'wifi_config.h').write_text(text)
            for opt in ('-O0', '-O2'):
                binary = out / ('configured' if configured else 'empty')
                flags = ['-std=gnu++17', opt, '-g', '-Wall', '-Wextra', '-Werror',
                         '-Wno-missing-field-initializers', '-fno-exceptions', '-fno-rtti',
                         '-fsanitize=address,undefined', '-fno-omit-frame-pointer',
                         '-ffunction-sections', '-fdata-sections', '-fno-pie', '-no-pie']
                includes = [out, BOARD, ROOT / 'tests/esp32/wifi_demo_stubs',
                            ROOT / 'include', ROOT / 'exemples/net']
                sources = ['tests/esp32/wifi_demo_test.cpp', 'exemples/net/wifi_net_demo.cpp',
                           'src/device.cpp', 'src/device_intrf.cpp',
                           'src/crypto/crypto_aes_modes.cpp', 'src/crypto/crypto_aes_soft.cpp']
                subprocess.run(['g++', *flags, *['-I' + str(p) for p in includes],
                                *[str(ROOT / p) for p in sources], '-Wl,--gc-sections',
                                '-o', str(binary)], check=True)
                subprocess.run([str(binary)], env=env, check=True, timeout=30)
                print(('configured' if configured else 'empty'), opt, 'ASan/UBSan PASS', flush=True)

                station = ROOT / 'RISCV/Espressif/ESP32C/ESP32C6/exemples/WifiStationDemo/src'
                subprocess.run(['g++', *flags, '-I' + str(out), '-I' + str(station),
                                '-I' + str(ROOT / 'tests/esp32/wifi_demo_stubs'),
                                '-I' + str(ROOT / 'include'),
                                str(ROOT / 'tests/esp32/wifi_station_console_test.cpp'),
                                str(ROOT / 'src/device.cpp'), str(ROOT / 'src/device_intrf.cpp'),
                                str(ROOT / 'src/cfifo.c'),
                                str(ROOT / 'src/crypto/crypto_aes_modes.cpp'),
                                str(ROOT / 'src/crypto/crypto_aes_soft.cpp'),
                                '-Wl,--gc-sections', '-o', str(binary)], check=True)
                subprocess.run([str(binary)], env=env, check=True, timeout=30)
                print('station console', ('configured' if configured else 'empty'), opt,
                      'ASan/UBSan PASS', flush=True)


if __name__ == '__main__':
    main()
