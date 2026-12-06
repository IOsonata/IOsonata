#!/usr/bin/env python3
"""Run the flexible e-paper framebuffer and SPI protocol checks."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
with tempfile.TemporaryDirectory() as temp:
    font = Path(temp) / "font.o"
    exe = Path(temp) / "panel"
    subprocess.run(["cc", "-Iinclude", "-c", "src/display/fonts/syst5x7.c", "-o", font],
                   cwd=root, check=True)
    subprocess.run(["c++", "-std=c++17", "-g", "-fsanitize=address,undefined",
                    "-Itests/display/hostport", "-Iinclude", "-fno-rtti",
                    "-ffunction-sections", "-fdata-sections", "-Wl,--gc-sections",
                    "tests/display/gdew029m06_test.cpp", "src/display/display_gdew029m06.cpp",
                    "src/display/display.cpp", "src/device.cpp", "src/device_intrf.cpp",
                    font, "-o", exe], cwd=root, check=True)
    subprocess.run([exe], check=True)
