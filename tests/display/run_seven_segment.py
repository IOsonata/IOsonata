#!/usr/bin/env python3
"""Test the production display code against the X-NUCLEO-53L0A1 wiring."""
from pathlib import Path
import os
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
with tempfile.TemporaryDirectory() as tmp:
    exe = Path(tmp) / 'seven_segment'
    subprocess.run([os.environ.get('CXX', 'g++'), '-std=gnu++23', '-Wall', '-Wextra',
                    '-Werror', '-ffunction-sections', '-fdata-sections', '-Wl,--gc-sections',
                    '-Itests/display/hostport', '-Iinclude', 'tests/display/seven_segment_test.cpp',
                    'src/display/display.cpp', 'src/display/display_x_nucleo_53l0a1.cpp',
                    'src/device.cpp', 'src/device_intrf.cpp', '-o', exe], cwd=root, check=True)
    subprocess.run([exe], check=True)
    print('PASS seven-segment display and STMPE1600 register checks')
