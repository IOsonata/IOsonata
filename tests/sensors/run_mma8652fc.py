#!/usr/bin/env python3
"""Run the MMA8652FC driver against the I2C register model."""
import os
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
sources = ['tests/sensors/mma8652fc_test.cpp', 'src/sensors/accel_mma8652fc.cpp',
           'src/sensors/accel_sensor.cpp', 'src/device.cpp', 'src/device_intrf.cpp']
with tempfile.TemporaryDirectory() as tmp:
    exe = Path(tmp) / 'mma8652fc'
    for opt in ('-O0', '-O2'):
        subprocess.run([os.environ.get('CXX', 'g++'), '-std=gnu++23', opt,
                        '-fsanitize=undefined', '-fno-sanitize-recover=all',
                        '-fno-rtti', '-fno-exceptions', '-Itests/sensors/shim',
                        '-Itests/sensors/thingy52_shim', '-Iinclude', *sources,
                        '-o', exe], cwd=root, check=True)
        subprocess.run([exe], check=True)
