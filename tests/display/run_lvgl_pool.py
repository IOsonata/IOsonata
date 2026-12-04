#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Exercise the application pool with the LPC54628 LVGL configuration."""

from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import subprocess
import tempfile
import xml.etree.ElementTree as ET


def main():
    tests = Path(__file__).resolve().parent
    root = tests.parents[1]
    lvgl = root.parent / "external/lvgl"
    library = root / "ARM/NXP/LPC546xx/LPC54628/lib"
    project = ET.parse(library / "ioc/.cproject")
    sources = project.find(".//sourceEntries/entry").attrib["excluding"].split("|")
    excluded = [lvgl / "src" / path.removeprefix("lvgl/") for path in sources]
    files = [p for p in (lvgl / "src").rglob("*.c")
             if not any(d in p.parents for d in excluded)]
    files.append(root / "src/display/lvgl_init.c")
    flags = ["-std=gnu11", "-O1", "-I" + str(lvgl), "-I" + str(library / "include"),
             "-I" + str(root / "include")]

    with tempfile.TemporaryDirectory() as temp:
        out = Path(temp)

        def compile_object(item):
            index, source = item
            obj = out / f"{index}.o"
            subprocess.run(["cc", *flags, "-c", source, "-o", obj], check=True)
            return obj

        with ThreadPoolExecutor(max_workers=4) as workers:
            objects = list(workers.map(compile_object, enumerate(files)))
        archive = out / "lvgl.a"
        subprocess.run(["ar", "rcs", archive, *objects], check=True)
        binary = out / "lvgl_pool_test"
        subprocess.run(["cc", *flags, tests / "lvgl_pool_test.c", archive, "-lm",
                        "-o", binary], check=True)
        subprocess.run([binary], check=True)
    print("LVGL application-owned pool tests passed")


if __name__ == "__main__":
    main()
