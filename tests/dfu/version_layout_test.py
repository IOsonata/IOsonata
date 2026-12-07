"""Check DfuLayoutGet with actual optional linker symbols and host flash geometry."""
from pathlib import Path
import shlex
import subprocess
import sys
import tempfile

root = Path(__file__).resolve().parents[2]
compiler = shlex.split(sys.argv[1])
flags = ["-std=gnu++23", "-ffunction-sections", "-fdata-sections",
         "-I" + str(root / "include"), "-I" + str(root / "tests/dfu/hostport")]
regions = {
    "boot_start": 0x10030000, "boot_end": 0x10034000,
    "slot0_start": 0x10000000, "slot0_end": 0x10010000,
    "rec_start": 0x10010000, "rec_end": 0x10011000,
    "slot1_start": 0x10011000, "slot1_end": 0x10022000,
}
cases = [
    (None, None, True), (0x10022000, 0x10023000, True),
    (None, 0x10023000, False), (0x10022000, None, False),
    (0x10023000, 0x10022000, False), (0x10022000, 0x10022000, False),
    (0x10022010, 0x10023000, False), (0x10022000, 0x10022ff0, False),
    (0x10000000, 0x10001000, False), (0x10010000, 0x10011000, False),
    (0x10021000, 0x10023000, False), (0x10040000, 0x10041000, False),
    (0x10031000, 0x10032000, False),
]

with tempfile.TemporaryDirectory() as tmp:
    def run(args, **kwargs):
        return subprocess.run(args, cwd=tmp, check=True, **kwargs)

    run(compiler + flags + ["-c", str(root / "src/dfu/dfu_layout.cpp"), "-o", "layout.o"])
    run(compiler + flags + ["-c", str(root / "tests/dfu/dfu_host.cpp"), "-o", "host.o"])
    run(compiler + flags + ["-x", "c++", "-c", "-", "-o", "check.o"], text=True,
        input='#include "dfu/dfu_boot.h"\n'
              'int main() { DfuLayout_t lay; return DfuLayoutGet(&lay) ? 0 : 1; }\n')
    for start, end, valid in cases:
        symbols = dict(regions, ver_start=start, ver_end=end)
        link = [f"-Wl,--defsym,__dfu_{name}={value:#x}"
                for name, value in symbols.items() if value is not None]
        run(compiler + ["-no-pie", "-Wl,--gc-sections", *link, "check.o", "host.o",
                        "layout.o", "-o", "check"])
        result = subprocess.run(["./check"], cwd=tmp).returncode
        if result != int(not valid):
            sys.exit(f"version area {start}..{end}: returned {result}, expected valid={valid}")
print(f"version_layout_test: {len(cases)} passed")
