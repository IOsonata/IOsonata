#!/usr/bin/env python3
"""Build Nordic Power/Clock Eclipse managed projects in isolated workspaces.

Uses IOcomposer/Eclipse CDT headless builder and the checked-in .project and
.cproject metadata. This is not a replacement for the managed projects.
"""

import argparse
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
TARGETS = ("nrf52832", "nrf52840", "nrf5340_app", "nrf5340_net",
           "nrf54l15", "nrf54lm20a", "nrf54lm20b", "nrf7120x", "nrf9160", "nrf91x1")
PROJECT_ROOT = {
    "nrf52832": ROOT / "ARM/Nordic/nRF52/nRF52832",
    "nrf52840": ROOT / "ARM/Nordic/nRF52/nRF52840",
    "nrf5340_app": ROOT / "ARM/Nordic/nRF53/nRF5340_App",
    "nrf5340_net": ROOT / "ARM/Nordic/nRF53/nRF5340_Net",
    "nrf54l15": ROOT / "ARM/Nordic/nRF54/nRF54L15",
    "nrf54lm20a": ROOT / "ARM/Nordic/nRF54/nRF54LM20A",
    "nrf54lm20b": ROOT / "ARM/Nordic/nRF54/nRF54LM20B",
    "nrf7120x": ROOT / "ARM/Nordic/nRF71/nRF7120x",
    "nrf9160": ROOT / "ARM/Nordic/nRF91/nRF9160",
    "nrf91x1": ROOT / "ARM/Nordic/nRF91/nRF91x1",
}
DEFAULT_ECLIPSE = Path("/Applications/IOcomposer.app/Contents/MacOS/eclipse")


def locate_eclipse(explicit):
    if explicit:
        candidate = Path(explicit).expanduser()
        if candidate.is_file():
            return candidate
        raise FileNotFoundError("Eclipse executable not found: " + str(candidate))

    configured = os.environ.get("IOCOMPOSER_ECLIPSE")
    if configured:
        return locate_eclipse(configured)

    if DEFAULT_ECLIPSE.is_file():
        return DEFAULT_ECLIPSE

    candidate = shutil.which("eclipse")
    if candidate:
        return Path(candidate)

    raise FileNotFoundError(
        "IOcomposer Eclipse not found; set --eclipse or IOCOMPOSER_ECLIPSE")


def project_name(project_dir):
    metadata = (project_dir / ".project").read_text(encoding="utf-8")
    match = re.search(r"<projectDescription>\s*<name>([^<]+)</name>", metadata)
    if not match:
        raise ValueError("Missing Eclipse project name in " + str(project_dir))
    return match.group(1)


def build_projects(eclipse, workspace, projects):
    """Clean-build independent project configurations in one CDT invocation."""
    args = [
        str(eclipse),
        "--launcher.suppressErrors",
        "-nosplash",
        "-consoleLog",
        "-application",
        "org.eclipse.cdt.managedbuilder.core.headlessbuild",
        "-data",
        str(workspace),
        "-no-indexer",
    ]
    targets = []
    for directory, configuration in projects:
        target = project_name(directory) + "/" + configuration
        args.extend(["-import", str(directory), "-cleanBuild", target])
        targets.append(target)
    args.append("-printErrorMarkers")
    print("RUN:", " ".join(args), flush=True)
    result = subprocess.run(args, check=False)
    if result.returncode != 0:
        status = f"exit {result.returncode}"
        if os.name == "posix" and result.returncode in (-15, 143):
            status += " (consistent with SIGTERM)"
        raise RuntimeError(f"IOcomposer {status} while building {', '.join(targets)}")


def build(eclipse, workspace, directory, configuration):
    build_projects(eclipse, workspace, [(directory, configuration)])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--target", action="append", choices=TARGETS,
                        help="Build this Nordic target (repeatable)")
    parser.add_argument("--config", action="append",
                        choices=("Debug", "Release", "Debug_SDC", "Release_SDC"),
                        help="Managed build configuration (default: Debug)")
    parser.add_argument("--eclipse", help="Path to IOcomposer Eclipse executable")
    args = parser.parse_args()

    targets = args.target or list(TARGETS)
    configurations = args.config or ["Debug"]
    eclipse = locate_eclipse(args.eclipse)

    for target in targets:
        root = PROJECT_ROOT[target]
        standard_projects = [
            root / "lib/ioc",
            root / "exemples/CoreClockTest/ioc",
        ]
        standard_projects.append(root / "exemples/CorePowerTest/ioc")
        if target == "nrf7120x":
            standard_projects.append(root / "exemples/TimerTest/ioc")
        if target == "nrf5340_app":
            standard_projects.append(root / "exemples/NetCoreStart/ioc")
        if target in ("nrf52832", "nrf52840"):
            standard_projects.append(root / "exemples/HfxoTestBle/ioc")
        sdc_projects = [
            root / "lib/ioc",
            root / "exemples/HfxoTestBle/ioc",
        ]
        if target in ("nrf5340_app", "nrf5340_net", "nrf54l15",
                      "nrf54lm20a", "nrf54lm20b", "nrf7120x", "nrf9160", "nrf91x1"):
            if any(config.endswith("_SDC") for config in configurations):
                raise ValueError(
                    target + " CoreClockTest/CorePowerTest projects provide only Debug and Release")
        for directory in standard_projects:
            if not (directory / ".project").is_file():
                raise FileNotFoundError("Missing managed project: " + str(directory))

        # Keep project names isolated between Nordic targets.
        # Never import two targets into the same workspace.
        with tempfile.TemporaryDirectory(
                prefix="iosonata-nordic-cdt-" + target + "-") as work:
            workspace = Path(work)
            for configuration in configurations:
                selected = sdc_projects if configuration.endswith("_SDC") else standard_projects
                for directory in selected:
                    build(eclipse, workspace, directory, configuration)
                print(target, configuration, "PASS", flush=True)

    print("All requested Nordic managed builds PASS", flush=True)


if __name__ == "__main__":
    try:
        main()
    except (FileNotFoundError, RuntimeError, ValueError) as exc:
        print("ERROR:", exc, file=sys.stderr)
        sys.exit(1)
