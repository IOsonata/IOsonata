#!/usr/bin/env python3
"""Check ESP32-C6 basic vectored INTMTX startup and shared driver selection."""
from pathlib import Path
import re
import subprocess
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
ESP = ROOT / "RISCV" / "Espressif"
C6 = ESP / "ESP32C" / "ESP32C6"
C3 = ESP / "ESP32C" / "ESP32C3"


class Esp32c6StartupTests(unittest.TestCase):
    def test_cpu_vectors_use_intmtx_not_clic(self):
        source = (C6 / "lib" / "src" / "Vectors_esp32c6.c").read_text()
        system = (C6 / "lib" / "src" / "system_esp32c6.c").read_text()
        linker = (ESP / "ESP32C" / "ldscript" / "gcc_esp32c6.ld").read_text()
        expected = ["RISCV_TrapHandler"] * 32
        expected[3] = "MSIP_IRQHandler"
        expected[9] = "SYSTIMER_IRQHandler"
        for chip in (C3, C6):
            vectors = (chip / "lib/src" / ("Vectors_" + chip.name.lower() + ".c")).read_text()
            with self.subTest(chip=chip.name):
                self.assertIn(".option norvc", vectors)
                self.assertIn(".balign 256", vectors)
                table = vectors.split('"RISCV_VectorTable:', 1)[1].split('".global RISCV_VectorTableEnd', 1)[0]
                slots = []
                repeat = 1
                for insn in re.findall(r'^\s*"[ \t]*([^"]*?)\\n"', table, re.MULTILINE):
                    if insn.startswith(".rept "):
                        repeat = int(insn.split()[1])
                    elif insn == ".endr":
                        repeat = 1
                    else:
                        jump = re.fullmatch(r"jal\s+x0,\s*(\w+)", insn)
                        self.assertIsNotNone(jump, insn)
                        slots.extend([jump[1]] * repeat)
                self.assertEqual(slots, expected)
        self.assertIn("ESP32C3_INTMTX_MAX_SOURCE           80U", source)
        self.assertIn("ESP32_INTMTX_INTR_STATUS_2_REG", source)
        self.assertIn("source = 64U + bit", source)
        self.assertIn("vt | 1UL", system)
        self.assertNotIn("vt | 0x3U", system)
        self.assertIn("ESP32_CPU_INT_ENABLE_REG = 0U", system)
        self.assertIn('INCLUDE "gcc_riscv_flash.ld"', linker)
        linker = (ROOT / "RISCV" / "ldscript" / "gcc_riscv_flash.ld").read_text()
        self.assertIn("KEEP(*(.iram.text.vectors))", linker)
        self.assertLess(linker.index("KEEP(*(.iram.text.vectors))"),
                        linker.index("KEEP(*(.iram.text))"))

    def test_library_links_real_gpio_uart_irq(self):
        path = C6 / "lib" / "ioc" / ".project"
        links = {
            element.findtext("name", ""): element.findtext("locationURI", "")
            for element in ET.parse(path).findall(".//linkedResources/link")
        }
        self.assertNotIn("src/Vectors_esp32_clic.c", links)
        self.assertIn("src/Vectors_esp32c6.c", links)
        for name, source in (
            ("src/coredev/interrupt_esp32.c", "interrupt_esp32.c"),
            ("src/coredev/iopincfg_esp32.c", "iopincfg_esp32.c"),
            ("src/coredev/system_esp32_uart_clock.c", "system_esp32_uart_clock.c"),
            ("src/coredev/uart_esp32.cpp", "uart_esp32.cpp"),
        ):
            with self.subTest(source=name):
                self.assertEqual(links.get(name),
                                 "PARENT-4-PROJECT_LOC/src/" + source)
                self.assertTrue((ESP / "src" / source).is_file())

    def test_c6_applications_pull_reset_entry_from_archive(self):
        shared = (ROOT / "RISCV" / "ldscript" / "gcc_riscv_flash.ld").read_text()
        self.assertIn("ENTRY(ResetEntry)", shared)
        for name in ("LedDemo", "PulseTrain", "CryptoTest"):
            project = (C6 / "exemples" / name / "ioc" / ".cproject")
            tree = ET.parse(project)
            for cfg in tree.findall(".//cconfiguration"):
                config = cfg.find(".//configuration").get("name")
                flags = [
                    option.get("value", "")
                    for option in cfg.findall(".//option")
                    if option.get("name") == "Other linker flags"
                ]
                with self.subTest(name=name, configuration=config):
                    self.assertEqual(len(flags), 2)
                    self.assertTrue(all("-Wl,--undefined=ResetEntry" in x for x in flags))

    def test_uart_and_gpio_interrupt_assignments(self):
        for chip, gpio in (("ESP32C3", 4), ("ESP32C6", 6)):
            with self.subTest(chip=chip):
                output = subprocess.check_output([
                    "c++", "-E", "-dM", "-D" + chip, "-Iinclude", "-IRISCV/include",
                    "-IRISCV/Espressif/include", str(ESP / "src/uart_esp32.cpp"),
                ], cwd=ROOT, text=True)
                for name, number in (("UART0_CPU_INT_LEVEL", 2),
                                     ("UART1_CPU_INT_LEVEL", 5),
                                     ("ESP32_GPIO_INTR_CPU_INT_ID", gpio)):
                    self.assertRegex(output, rf"(?m)^#define {name} {number}U$")


if __name__ == "__main__":
    unittest.main()
