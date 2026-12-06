#!/usr/bin/env python3
"""Check exact SDK versions isolated for legacy Nordic reference examples."""
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
NRF52 = ROOT / "ARM" / "Nordic" / "nRF52"
NRF54 = ROOT / "ARM" / "Nordic" / "nRF54"
TINYUSB_REV = "064afa3774cbbb2093d6af9805bdaa15b4e0f751"


class LegacySdkDependencyTests(unittest.TestCase):
    def test_nrf52_lvgl_lives_in_the_target_archive(self):
        for target in ("nRF52832", "nRF52840"):
            lib = NRF52 / target / "lib"
            links = ET.parse(lib / "ioc/.project").findall(".//link")
            self.assertTrue(any(link.findtext("name") == "lvgl" and
                                link.findtext("locationURI").endswith("/external/lvgl/src")
                                for link in links))
            self.assertTrue(any(link.findtext("locationURI").endswith("/src/display/lvgl_init.c")
                                for link in links))
            self.assertTrue((lib / "include/lv_conf.h").is_file())
            for cfg in ET.parse(lib / "ioc/.cproject").findall(".//cconfiguration"):
                self.assertEqual(2, sum(v.get("value", "").strip('"').endswith("/external/lvgl")
                                        for v in cfg.findall(".//listOptionValue")))
            for example in ("LvglDemo", "LvglDualDIsplayDemo"):
                project = NRF52 / target / "exemples" / example / "ioc"
                with self.subTest(target=target, example=example):
                    desc = ET.parse(project / ".project")
                    self.assertFalse(desc.findall("./projects/project"))
                    paths = [link.findtext("locationURI", "") for link in desc.findall(".//link")]
                    self.assertFalse(any("/external/lvgl/src" in path or "lvgl_legacy" in path
                                         for path in paths))
                    self.assertFalse((project.parent / "src/lv_conf.h").exists())
                    for cfg in ET.parse(project / ".cproject").findall(".//configuration"):
                        if not cfg.get("artifactName"):
                            continue
                        for opt in cfg.findall(".//option[@valueType='libPaths']"):
                            self.assertIn('"' + "../../../../lib/ioc/" + cfg.get("name") + '"',
                                          [v.get("value") for v in opt.findall("listOptionValue")])

    def test_tinyusb_lm20_uses_isolated_iso_revision(self):
        for target in ("nRF54LM20A", "nRF54LM20B"):
            with self.subTest(target=target):
                project = NRF54 / target / "exemples" / "TinyUsbComboStress" / "ioc"
                links = [
                    link.findtext("locationURI", "")
                    for link in ET.parse(project / ".project").findall(".//linkedResources/link")
                ]
                self.assertGreaterEqual(sum("external/tinyusb_lm20/" in uri for uri in links), 6)
                self.assertFalse(any("external/tinyusb/" in uri for uri in links))
                settings = (project / ".cproject").read_text()
                self.assertIn("external/tinyusb_lm20/", settings)
                self.assertNotIn("external/tinyusb/", settings)

    def test_installer_clones_current_lvgl_and_pinned_tinyusb(self):
        for system, suffix in (("linux", ".sh"), ("macos", ".sh"), ("win", ".ps1")):
            with self.subTest(system=system):
                installer = (ROOT / "Installer" / ("clone_iosonata_sdk_" + system + suffix)).read_text()
                self.assertNotIn("lvgl_legacy", installer)
                self.assertIn("tinyusb_lm20", installer)
                self.assertIn(TINYUSB_REV, installer)
                self.assertIn("https://github.com/lvgl/lvgl.git", installer)
                self.assertIn("https://github.com/hathach/tinyusb.git", installer)
                if system == "win":
                    self.assertIn("function Sync-PinnedCommitRepository", installer)
                    self.assertIn("fetch -q --depth=1 origin $Commit", installer)
                    self.assertIn("Pinned checkout preserved:", installer)
                else:
                    self.assertIn("clone_pinned_commit_repo()", installer)
                    self.assertIn('fetch -q --depth=1 origin "$revision"', installer)
                    self.assertIn("Pinned checkout preserved:", installer)


if __name__ == "__main__":
    unittest.main()
