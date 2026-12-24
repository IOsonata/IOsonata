"""Execute the C3/C6/C61 startup and modem clock code against mapped host memory (Linux only)."""
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class Esp32C6ClockTests(unittest.TestCase):
    @unittest.skipUnless(sys.platform.startswith("linux") and shutil.which("cc"),
                         "requires Linux mmap and a host C compiler")
    def test_clock_decode_and_startup_registers(self):
        with tempfile.TemporaryDirectory(prefix="esp-clock-") as tmp:
            for chip, fast in (("ESP32C3", False), ("ESP32C3", True), ("ESP32C6", False)):
                for opt in ("-O0", "-Os"):
                    with self.subTest(chip=chip, optimization=opt, fast=fast):
                        binary = Path(tmp) / (chip + opt + str(fast))
                        source = "c6_startup_clock_test.c" if chip == "ESP32C6" else "startup_clock_test.c"
                        defines = [] if chip == "ESP32C6" else ["-D" + chip]
                        if fast:
                            defines.append("-DESP32C3_CPU_160MHZ")
                        subprocess.run([
                            "cc", opt, *defines, "-I.", "-Iinclude", "-IRISCV/include",
                            "-IRISCV/Espressif/include",
                            "-IRISCV/Espressif/ESP32C/" + chip + "/lib/include", "-ffunction-sections",
                            "-fdata-sections", "tests/esp32/" + source,
                            "-Wl,--gc-sections", "-o", str(binary),
                        ], cwd=ROOT, check=True)
                        subprocess.run([str(binary)], check=True)

    @unittest.skipUnless(sys.platform.startswith("linux") and shutil.which("cc"),
                         "requires Linux mmap and a host C compiler")
    def test_c5_c61_modem_clock_registers(self):
        # The C5 and C61 use the C6 family modem functions declared in the C6 headers.
        with tempfile.TemporaryDirectory(prefix="esp-clock-") as tmp:
            for chip in ("ESP32C5", "ESP32C61"):
                for opt in ("-O0", "-Os"):
                    with self.subTest(chip=chip, optimization=opt):
                        binary = Path(tmp) / (chip + opt)
                        subprocess.run([
                            "cc", opt, "-D" + chip, "-I.", "-Iinclude", "-IRISCV/include",
                            "-IRISCV/Espressif/include",
                            "-IRISCV/Espressif/ESP32C/ESP32C6/lib/include", "-ffunction-sections",
                            "-fdata-sections", "tests/esp32/c5_c61_modem_clock_test.c",
                            "-Wl,--gc-sections", "-o", str(binary),
                        ], cwd=ROOT, check=True)
                        subprocess.run([str(binary)], check=True)


if __name__ == "__main__":
    unittest.main()
