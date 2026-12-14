#!/usr/bin/env python3
"""Execute the controller worker and IRQ probe on RV32 with modelled chip registers."""
import argparse
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--tool-prefix', default='riscv-none-elf-')
parser.add_argument('--qemu', default='qemu-riscv32')
parser.add_argument('--radio-path', type=Path, default=root.parent / 'external/esp32-ble')
args = parser.parse_args()
test = root / 'tests/esp32'
src = root / 'RISCV/Espressif/src'
with tempfile.TemporaryDirectory(prefix='esp-ble-worker-') as temp:
    out = Path(temp)
    for chip, arch, lib in [('esp32c3', 'rv32imc_zicsr', 'libbtdm_app.a'),
                           ('esp32c6', 'rv32imac_zicsr', 'libble_app.a')]:
        for opt in ['-O0', '-Os']:
            flags = ['-march=' + arch, '-mabi=ilp32', opt, '-D' + chip.upper(),
                     '-ffunction-sections', '-fdata-sections', '-mno-relax']
            for directory in ['include', 'RISCV/include', 'RISCV/Espressif/include']:
                flags.append('-I' + str(root / directory))
            sources = [src / name for name in ['bt_worker_esp32.c', 'bt_switch_esp32.S',
                       'bt_irq_esp32.c', 'esp32xx_irq.c', 'bt_worker_' + chip + '.c']]
            sources += [test / 'ble_worker_probe.c', test / 'ble_worker/test.c',
                        root / 'src/app_run.cpp', root / 'src/app_wait.cpp']
            objects = []
            for source in sources:
                extra = [] if source.suffix == '.S' else ['-include', str(test / 'ble_worker/mmio.h')]
                if source.name == 'esp32xx_irq.c':
                    extra += ['-DEsp32GlobalIrqEnable=UnusedMachineIrqEnable']
                obj = out / (source.name + '.o')
                compiler = 'g++' if source.suffix == '.cpp' else 'gcc'
                dialect = {'gcc': '-std=gnu17', 'g++': '-std=gnu++20'}[compiler]
                subprocess.run([args.tool_prefix + compiler, *flags, dialect, *extra,
                                '-c', source, '-o', obj], check=True)
                objects.append(obj)
            elf = out / 'worker.elf'
            subprocess.run([args.tool_prefix + 'gcc', *flags, '-nostdlib', '-static',
                            '-Wl,--gc-sections,--no-relax,-e,_start', *objects,
                            args.radio_path / chip / lib, '-lc', '-lgcc', '-o', elf], check=True)
            subprocess.run([args.qemu, elf], check=True, timeout=10)
            print(chip, opt, 'worker, IRQ and controller callback tables PASS', flush=True)
