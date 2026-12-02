#!/usr/bin/env python3
"""Check the RP2040 and RP2350 PLL setting of a CPU frequency on the host."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
with tempfile.TemporaryDirectory(prefix='rp2-plan-') as directory:
    for opt in ('-O0', '-O2'):
        binary = Path(directory) / ('plan' + opt)
        subprocess.run(['gcc', '-I' + str(ROOT / 'include'), '-std=c11', opt, '-Wall', '-Wextra', '-Werror',
                        '-fsanitize=undefined', '-fno-sanitize-recover=all',
                        str(ROOT / 'tests/rp2/plan_test.c'), '-o', str(binary)], check=True)
        subprocess.run([str(binary)], check=True)
