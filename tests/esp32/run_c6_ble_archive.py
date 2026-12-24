# SPDX-License-Identifier: MIT
"""Exercise the ESP32-C6, ESP32-C61 and ESP32-C5 controller archives under RV32 Linux user emulation.

Pass chip names (ESP32C6, ESP32C61, ESP32C5) to run only those; default is all."""
from pathlib import Path
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
CHIPS = ("ESP32C6", "ESP32C61", "ESP32C5")


def main():
    chips = sys.argv[1:] or CHIPS
    if any(chip not in CHIPS for chip in chips):
        sys.exit("chips: " + " ".join(CHIPS))
    with tempfile.TemporaryDirectory() as tmp:
        work = Path(tmp)
        # The test supplies only the board APIs used by the controller.
        for header in ("bluetooth/bt_app.h", "coredev/interrupt.h",
                       "interrupt_esp32.h", "idelay.h"):
            path = work / header
            path.parent.mkdir(exist_ok=True)
            path.touch()
        image = work / "controller"
        override = work / "pool.cpp"
        override.write_text("""#include "bluetooth/bt_hci_ctlr.h"
static uint8_t s_Mem[32768] __attribute__((aligned(8)));
const BtHciCtlrMemPool_t g_BtHciCtlrMemPool = { s_Mem + OFFSET, SIZE };
""")
        for chip, links, size, offset in [(chip, *case) for chip in chips for case in
                                          ((0, 0, 0), (1, 0, 0), (2, 0, 0),
                                           (1, 32768, 0), (1, 32, 0), (1, 32767, 1))]:
            # The C61 and C5 controllers are the C6 one built for those chips (C6 family glue).
            archive = ROOT.parent / "external/esp32-ble" / chip.lower() / "libble_app.a"
            pool = [str(override), f"-DSIZE={size}", f"-DOFFSET={offset}"] if size else []
            subprocess.run([
                "riscv-none-elf-g++", "-std=gnu++20", "-fno-exceptions", "-fno-rtti", "-march=rv32imc_zicsr",
                "-mabi=ilp32", "-Os", "-ffunction-sections", "-fdata-sections",
                f"-D{chip}", f"-DTEST_LINKS={links}", "-I", str(work), "-I", str(ROOT / "include"),
                "-I", str(ROOT / "RISCV/Espressif/include"),
                "-I", str(ROOT / "RISCV/Espressif/ESP32C/ESP32C6/lib/include"),
                "-I", str(ROOT / "RISCV/include"), "-mno-relax", "-nostdlib", "-static",
                "-Wl,--section-start=.bss=0x40810000,-u,g_Registers",
                "-Wl,--section-start=.mmio=0x60000000,--gc-sections,--no-relax,--wrap=r_ble_hw_encrypt_block,-e,_start",
                str(HERE / "c6_ble_archive_test.cpp"), str(ROOT / "src/crypto/crypto_p256.cpp"),
                *pool, str(archive),
                "-lc", "-lgcc", "-lnosys", "-o", str(image),
            ], check=True)
            subprocess.run(["qemu-riscv32", str(image)], check=True, timeout=10)
            print(f"{chip} controller archive ({links} links, pool={size or 'default'}, offset={offset}): PASS")


if __name__ == "__main__":
    main()
