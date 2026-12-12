#!/usr/bin/env python3
"""Exercise the RP2 UART and timer drivers with simulated peripheral registers."""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
SDK = ROOT.parent / 'external/pico-sdk/src'

with tempfile.TemporaryDirectory(prefix='rp2-uart-') as directory:
    tmp = Path(directory)
    fifo = tmp / 'cfifo.o'
    subprocess.run(['cc', '-std=c11', '-I' + str(ROOT / 'include'), '-c',
                    ROOT / 'src/cfifo.c', '-o', fifo], check=True)
    for target, chip, count in [('RP2040', 'rp2040', 30), ('RP235xA', 'rp2350', 30),
                                ('RP235xB', 'rp2350', 48)]:
        flags = ['-D' + chip.upper(), f'-DEXPECTED_GPIOS={count}']
        if chip == 'rp2350':
            flags.append(f'-DPICO_RP2350A={int(target.endswith("A"))}')
        regs = SDK / chip / 'hardware_regs/include'
        header = (regs / 'hardware/regs/io_bank0.h').read_text()
        # Build the expected routes directly from the SDK pin-function table.
        routes = re.findall(r'#define IO_BANK0_GPIO(\d+)_CTRL_FUNCSEL_VALUE_UART([01])_'
                            r'(TX|RX) _u\((0x[0-9a-f]+)\)', header)
        assert routes
        (tmp / 'routes.inc').write_text(''.join(
            f'{{{pin}, {dev}, IOPINDIR_{"OUTPUT" if direction == "TX" else "INPUT"}, {int(op, 16)+1}}},\n'
            for pin, dev, direction, op in routes))
        binary = tmp / chip
        subprocess.run(['c++', '-std=c++17', '-O2', *flags,
                        '-I' + str(tmp), '-I' + str(regs), '-I' + str(ROOT / 'include'),
                        '-I' + str(ROOT / 'ARM/include'), '-I' + str(ROOT / 'ARM/RPI/include'),
                        ROOT / 'tests/rp2/uart_test.cpp', fifo, '-o', binary], check=True)
        subprocess.run([binary], check=True, timeout=10)
        print(target, 'GPIO, UART completion and pin routes PASS', flush=True)
