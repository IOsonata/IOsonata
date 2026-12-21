#!/usr/bin/env python3
"""Exercise the ESP32-C6 station through the production frame and FIFO drivers."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
with tempfile.TemporaryDirectory(prefix='esp32-wifi-') as directory:
    for opt in ('-O0', '-O2'):
        binary = Path(directory) / 'wifi'
        flags = [opt, '-g', '-fsanitize=address,undefined', '-fno-sanitize-recover=all',
                 '-Iinclude', '-IRISCV/Espressif/include', '-IRISCV/Espressif/ESP32C/ESP32C6/lib/include']
        fifo = Path(directory) / 'cfifo.o'
        subprocess.run(['gcc', '-std=gnu17', *flags, '-c', 'src/cfifo.c', '-o', fifo],
                       cwd=ROOT, check=True)
        subprocess.run(['g++', '-std=gnu++23', *flags, '-fno-exceptions', '-fno-rtti',
                        'tests/esp32/wifi_frame_test.cpp', 'RISCV/Espressif/src/wifi_esp32c6.cpp',
                        'src/device_intrf.cpp', fifo, '-o', binary], cwd=ROOT, check=True)
        subprocess.run([binary], check=True)
        print('ESP32-C6 Wi-Fi frames', opt, 'PASS')
