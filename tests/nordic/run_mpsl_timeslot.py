#!/usr/bin/env python3
"""Exercise the production MPSL NVM arbiter against Nordic's timeslot types.

Only the hardware and MPSL library calls are substituted. The complete NVM
arbiter section and low-priority IRQ body are compiled from nrf_mpsl.cpp.
This does not emulate the radio scheduler or establish hardware timing.
"""
import argparse
from pathlib import Path
import re
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--nrfxlib', type=Path, required=True)
    parser.add_argument('--source', type=Path,
                        default=ROOT / 'ARM/Nordic/src/nrf_mpsl.cpp')
    args = parser.parse_args()
    sdk = args.nrfxlib.resolve() / 'mpsl/include'
    if not (sdk / 'mpsl_timeslot.h').is_file():
        parser.error('mpsl/include/mpsl_timeslot.h is missing from --nrfxlib')
    source = args.source.read_text()
    start = source.index('#ifndef MPSL_NVM_TIMEOUT_MS')
    end = source.index('static void MpslAssert(', start)
    arbiter = source[start:end]
    irq = re.search(r'void MPSL_LOW_PRIO_IRQHandler\(void\)\s*(?:#endif\s*)?\{(.*?)\n\}',
                    source, re.S)
    if irq is None:
        raise RuntimeError('MPSL low-priority IRQ definition not found')
    with tempfile.TemporaryDirectory(prefix='mpsl-timeslot-') as temp:
        tmp = Path(temp)
        # The real timeslot header needs no register definitions in these tests.
        (tmp / 'nrfx.h').write_text('')
        (tmp / 'nrf_errno.h').write_text('')
        (tmp / 'mpsl_timeslot_impl.inc').write_text(
            arbiter + '\nstatic void RunLowIrq(void)\n{' + irq[1] + '\n}\n')
        for opt in ('-O0', '-Os'):
            exe = tmp / ('timeslot' + opt)
            subprocess.run([
                'g++', '-std=c++17', opt, '-g', '-fno-omit-frame-pointer',
                '-fsanitize=address,undefined',
                *(['-fno-pie', '-no-pie'] if sys.platform.startswith('linux') else []),
                '-I' + str(tmp), '-I' + str(sdk),
                '-I' + str(ROOT / 'ARM/Nordic/src'),
                str(ROOT / 'tests/nordic/mpsl_timeslot_test.cpp'),
                '-o', str(exe)], check=True)
            subprocess.run([str(exe)], check=True)
            print(opt, 'MPSL timeslot tests PASS', flush=True)


if __name__ == '__main__':
    main()
