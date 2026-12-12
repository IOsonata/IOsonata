#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Check that benchmark-capable MCU libraries use the same LVGL software renderer."""
from pathlib import Path
import re
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / "include/display/lvgl"
LVGL = ROOT.parent / "external/lvgl"
TARGETS = {
    "ARM": ("nRF5340_App", "nRF54L15", "nRF54LM20A", "nRF54LM20B", "nRF7120x",
            "nRF9160", "nRF91x1", "STM32H753", "STM32L496", "STM32L4S9",
            "STM32WBA65", "RE01_1500KB", "RP2040", "RP235xA", "RP235xB"),
    "RISCV": ("ESP32C2", "ESP32C3", "ESP32C5", "ESP32C6", "ESP32C61", "RP235xA", "RP235xB"),
}


def linked_path(project, uri):
    match = re.fullmatch(r"PARENT-(\d+)-PROJECT_LOC/(.+)", uri)
    return project.parents[int(match[1]) - 1] / match[2]


def main():
    reference = ROOT / "ARM/NXP/LPC546xx/LPC54628/lib/ioc/.cproject"
    entry = ET.parse(reference).find(".//sourceEntries/entry")
    exclusions = {p for p in entry.get("excluding").split("|") if p.startswith("lvgl/")}
    count = 0
    for architecture, targets in TARGETS.items():
        for target in targets:
            project, = (ROOT / architecture).glob("**/" + target + "/lib/ioc")
            links = {link.findtext("name"): link.findtext("locationURI")
                     for link in ET.parse(project / ".project").findall(".//linkedResources/link")}
            assert linked_path(project, links["lvgl"]) == LVGL / "src", project
            init, = [uri for name, uri in links.items()
                     if name in ("src/lvgl_init.c", "src/display/lvgl_init.c")]
            assert linked_path(project, init) == ROOT / "src/display/lvgl_init.c", project
            assert not any("/lvgl/demos/" in uri for uri in links.values()), project
            settings = project / ".cproject"
            assert b"<?fileVersion 4.0.0?>" in settings.read_bytes(), settings
            for cfg in ET.parse(settings).findall(".//cconfiguration"):
                source = cfg.find('.//sourceEntries/entry[@name=""]')
                assert source is not None and exclusions <= set(source.get("excluding").split("|")), project
                for lang in ("c", "cpp"):
                    option, = [opt for opt in cfg.findall(".//option")
                               if opt.get("superClass", "").endswith(f".{lang}.compiler.include.paths")]
                    paths = {(project / "Release" / value.get("value").strip('"')).resolve()
                             for value in option.findall("listOptionValue")}
                    assert {LVGL, CONFIG, ROOT / "include"} <= paths, (project, lang)
                count += 1
    print(f"Checked LVGL integration in {count} managed library configurations")


if __name__ == "__main__":
    main()
