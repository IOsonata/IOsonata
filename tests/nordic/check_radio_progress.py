#!/usr/bin/env python3
"""Check retained radio checkpoints with vendor calls replaced by probes.

Compiles the production IRQ wrappers and SDC entry/receive functions. This
checks diagnostic ordering and unchanged calls/masks, not radio timing.
"""
import os
from pathlib import Path
import subprocess
import tempfile


def function(source, signature):
    start = source.index(signature)
    pos = source.index('{', start)
    depth = 1
    end = pos + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


def main():
    root = Path(__file__).resolve().parents[2]
    mpsl = (root / 'ARM/Nordic/src/nrf_mpsl.cpp').read_text()
    sdc = (root / 'ARM/Nordic/src/bt_hci_ctlr_sdc.cpp').read_text()
    start = mpsl.index('extern "C" {\n\n#ifdef NRF54L_SERIES\nvoid SWI00_IRQHandler')
    end = mpsl.index('#if defined(NRF54L_SERIES)\n// Constant latency', start)
    code = mpsl[start:end] + '\n}\n'
    code += function(mpsl, 'void nRFxRadioTraceSet(') + '\n'
    code += function(mpsl, 'volatile nRFRadioTrace_t *nRFxRadioTraceGet(') + '\n'
    for signature in ['static bool BtHciSdcEnter(', 'static void BtHciSdcLeave(',
                      'void BtHciCtlrProcess(', 'uint8_t BtHciCtlrCommand(',
                      'static void BtStackSdcCB()']:
        code += function(sdc, signature) + '\n'
    fixture = Path(__file__).with_name('radio_progress_test.cpp').read_text()
    source = fixture.replace('// PRODUCTION_FUNCTIONS', code)
    env = dict(os.environ)
    env['ASAN_OPTIONS'] = 'detect_leaks=0'
    with tempfile.TemporaryDirectory(prefix='radio-progress-') as tmp:
        cpp = Path(tmp) / 'radio_progress.cpp'
        cpp.write_text(source)
        for family in ['NRF52_SERIES', 'NRF54L_SERIES']:
            for opt in ['-O0', '-O2']:
                exe = Path(tmp) / (family + opt)
                defs = ['-D' + family]
                if family == 'NRF54L_SERIES':
                    defs += ['-DNRF54L15_XXAA']
                subprocess.run(['g++', '-std=c++23', opt, '-g', '-Wall', '-Wextra',
                                '-Werror', '-fno-exceptions', '-fno-rtti',
                                '-fsanitize=address,undefined', '-fno-omit-frame-pointer',
                                '-no-pie', *defs, '-I' + str(root / 'ARM/Nordic/include'),
                                str(cpp), '-o', str(exe)], check=True)
                subprocess.run([str(exe)], check=True, env=env)
                print(f'{family} {opt}: PASS', flush=True)


if __name__ == '__main__':
    main()
