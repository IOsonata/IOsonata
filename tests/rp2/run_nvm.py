#!/usr/bin/env python3
"""Run generic Nvm and NvmDiskIO against the RP2 ROM model with GNU ld."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
SDK = ROOT.parent / 'external/pico-sdk/src'
with tempfile.TemporaryDirectory(prefix='rp2-nvm-') as dirname:
    for chip, arch in [('rp2040', 'Arm'), ('rp2350', 'Arm'), ('rp2350', 'Hazard3')]:
        binary = Path(dirname) / chip
        regs = SDK / chip / 'hardware_regs/include'
        flags = ['-D' + chip.upper()]
        end = 0x10200000 if chip == 'rp2040' else 0x10400000
        if arch == 'Hazard3':
            flags.append('-D__riscv')
        print(chip, arch, flush=True)
        subprocess.run(['c++', '-std=gnu++23', '-O2', '-no-pie', *flags,
                        '-I' + str(regs), '-Iinclude', '-Itests/dfu/hostport',
                        '-IARM/RPI/include', 'tests/rp2/nvm_test.cpp',
                        'src/storage/nvm_region.cpp', 'src/storage/nvm.cpp',
                        'src/storage/diskio_nvm.cpp', 'src/storage/diskio_impl.cpp',
                        'src/device.cpp', 'src/device_intrf.cpp',
                        f'-Wl,--defsym=__start_nvm1={end - 8192},--defsym=__stop_nvm1={end}',
                        f'-Wl,--defsym=__rp_flash_end={end}', '-o', binary],
                       cwd=ROOT, check=True)
        subprocess.run([binary], check=True, timeout=10)
