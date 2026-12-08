# SPDX-License-Identifier: MIT
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]


class LvglDisplayProjectNames(unittest.TestCase):
    def test_managed_projects_use_the_example_name(self):
        projects = sorted(ROOT.glob("*/**/exemples/LvglDisplay/ioc/.project"))
        self.assertTrue(projects)
        for project in projects:
            with self.subTest(project=project.relative_to(ROOT)):
                name = project.parents[1].name
                self.assertEqual(ET.parse(project).findtext("name"), name)
                settings = ET.parse(project.with_name(".cproject"))
                configurations = settings.findall(
                    ".//cconfiguration/storageModule[@moduleId='cdtBuildSystem']/configuration"
                )
                self.assertEqual({c.get("name") for c in configurations},
                                 {"Benchmark", "Stress"})
                for resource in settings.findall(".//resource[@resourceType='PROJECT']"):
                    self.assertEqual(resource.get("workspacePath"), "/" + name)
                for config in configurations:
                    expected = "${workspace_loc:/" + name + "}/" + config.get("name")
                    self.assertEqual(config.find(".//builder").get("buildPath"), expected)
                    self.assertEqual(config.get("artifactName"), "${ProjName}")
