#!/usr/bin/env python3
"""Check actual nrf_mpsl.cpp with the installed Nordic timeslot declarations.

The host model checks documented signal/action ordering, not radio timing.
No firmware build or hardware-register changes are made by this test.
"""
import argparse
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--nrfxlib', type=Path,
                        default=ROOT.parent / 'external/sdk-nrfxlib')
    parser.add_argument('--nrfxlib-nrf52', type=Path,
                        default=ROOT.parent / 'external/sdk-nrfxlib_3.4')
    parser.add_argument('--cxx', default='g++')
    parser.add_argument('--sanitize', action='store_true')
    args = parser.parse_args()
    fixture = Path(__file__).with_name('mpsl_nvm')
    variants = [('nrf54l', args.nrfxlib, ['-DNRF54L_SERIES', '-DNRF54L15_XXAA']),
                ('nrf52', args.nrfxlib_nrf52, ['-DNRF52_SERIES'])]
    for name, sdk, _ in variants:
        if not (sdk / 'mpsl/include/mpsl_timeslot.h').is_file():
            parser.error(name + ': missing installed mpsl_timeslot.h in ' + str(sdk))
    with tempfile.TemporaryDirectory(prefix='iosonata-mpsl-nvm-') as tmp:
        build = Path(tmp)
        for name in ['nrf.h', 'mpsl.h', 'mpsl_clock.h', 'mpsl_fem_init.h',
                     'nrfx_power.h', 'idelay.h', 'coredev/uart.h',
                     'coredev/system_core_clock.h']:
            p = build / name
            p.parent.mkdir(parents=True, exist_ok=True)
            p.write_text('#include "host_mpsl.h"\n')
        (build / 'nrfx.h').write_text('#pragma once\n')
        (build / 'nrf_errno.h').write_text(
            '#include <errno.h>\n#define NRF_EAGAIN EAGAIN\n'
            '#define NRF_EINVAL EINVAL\n#define NRF_ENOENT ENOENT\n')
        flags = ['-std=c++23', '-Wall', '-Wextra', '-Werror', '-g', '-O1',
                 '-fno-exceptions', '-fno-rtti', '-ffunction-sections', '-fdata-sections',
                 '-I' + str(build), '-I' + str(fixture),
                 '-I' + str(ROOT / 'include'), '-I' + str(ROOT / 'ARM/Nordic/include'),
                 '-I' + str(ROOT / 'ARM/Nordic/src')]
        if args.sanitize:
            flags += ['-fsanitize=address,undefined', '-fno-omit-frame-pointer', '-no-pie']
        for name, sdk, defs in variants:
            config = [*flags, *defs, '-I' + str(sdk.resolve() / 'mpsl/include')]
            obj = build / (name + '.o')
            exe = build / name
            subprocess.run([args.cxx, *config, '-Wno-unused-parameter',
                            '-Wno-missing-field-initializers', '-c',
                            str(ROOT / 'ARM/Nordic/src/nrf_mpsl.cpp'),
                            '-o', str(obj)], check=True)
            subprocess.run([args.cxx, *config, str(fixture / 'test.cpp'),
                            str(obj), '-Wl,--gc-sections', '-o', str(exe)], check=True)
            print(name + ':', flush=True)
            subprocess.run([str(exe)], check=True)


if __name__ == '__main__':
    main()
