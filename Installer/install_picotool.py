"""Install Raspberry Pi's picotool release for IOcomposer's UF2 post-build step."""

import argparse
import hashlib
import os
from pathlib import Path
import platform
import shutil
import subprocess
import tarfile
import sys
import tempfile
import zipfile

VERSION = "2.3.1"
PACKAGES = {
    "x86_64-lin.tar.gz": "878a1a1e7d8336b8be60300c7218f366d9790c0d3a211b181d6d172e80b1248e",
    "aarch64-lin.tar.gz": "8cce5579c92e77c0439f34d4f49d37b1dc7d1e7c455233398f2e7b49599f67aa",
    "mac.zip": "7bb3cea5d9f1b000fc758cf4b54774fda5c16a9899d342ef6b0c30138988793b",
    "x64-win.zip": "68730be0813f8f35be2cca147cf7f1572662d5dcf0f5ba468e02a6dd9e85db2b",
}


def mac_picotool_works(program):
    try:
        result = subprocess.run([str(program), "version"])
    except OSError as error:
        print(error, file=sys.stderr)
        return False
    if result.returncode:
        print(f"{program} version exited with {result.returncode} on "
              f"macOS {platform.mac_ver()[0]} ({platform.machine()})", file=sys.stderr)
        return False
    return True


def stage_homebrew_picotool(unpacked):
    brew = shutil.which("brew")
    if not brew:
        raise SystemExit("The bundled picotool cannot run on this Mac. "
                         "Install Homebrew or add brew to PATH and rerun the installer.")
    subprocess.run([brew, "install", "picotool"], check=True)
    prefix = subprocess.check_output([brew, "--prefix", "picotool"], text=True).strip()
    program = Path(prefix) / "bin" / "picotool"
    if not mac_picotool_works(program):
        raise SystemExit(f"Homebrew picotool also failed to start: {program}")
    shutil.rmtree(unpacked)
    unpacked.mkdir()
    (unpacked / "picotool").symlink_to(program)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", required=True, type=Path)
    parser.add_argument("--force", action="store_true")
    args = parser.parse_args()
    system = platform.system()
    machine = platform.machine().lower()
    if system == "Darwin":
        suffix = "mac.zip"
    elif system == "Windows" and machine in ("amd64", "x86_64", "arm64"):
        suffix = "x64-win.zip"
    elif system == "Linux" and machine in ("aarch64", "arm64", "x86_64"):
        suffix = "aarch64-lin.tar.gz" if machine != "x86_64" else "x86_64-lin.tar.gz"
    else:
        parser.error(f"No picotool package for {system} {machine}")

    tools = args.root.resolve() / "Tools"
    bindir = tools / "bin"
    bindir.mkdir(parents=True, exist_ok=True)
    windows = system == "Windows"
    exe = "picotool.exe" if windows else "picotool"
    dest = tools / "picotool"
    program = dest / exe
    with tempfile.TemporaryDirectory(dir=tools) as tmp:
        stage = Path(tmp)
        if args.force or not program.is_file() or not (dest / VERSION).is_file() or (
                system == "Darwin" and not mac_picotool_works(program)):
            name = f"picotool-{VERSION}-{suffix}"
            url = f"https://github.com/raspberrypi/pico-sdk-tools/releases/download/v{VERSION}-0/{name}"
            archive = stage / name
            subprocess.run(["curl.exe" if windows else "curl", "-fL", "--retry", "3",
                            "-o", str(archive), url], check=True)
            if hashlib.sha256(archive.read_bytes()).hexdigest() != PACKAGES[suffix]:
                raise ValueError(f"Checksum mismatch for {name}")
            if zipfile.is_zipfile(archive):
                with zipfile.ZipFile(archive) as package:
                    package.extractall(stage)
            else:
                with tarfile.open(archive, "r:gz") as package:
                    for member in package:
                        if member.isfile() and Path(member.name).parent == Path("picotool"):
                            target = stage / member.name
                            target.parent.mkdir(exist_ok=True)
                            with package.extractfile(member) as source, target.open("wb") as output:
                                shutil.copyfileobj(source, output)
            unpacked = stage / "picotool"
            (unpacked / exe).chmod(0o755)
            if system == "Darwin":
                if not mac_picotool_works(unpacked / exe):
                    stage_homebrew_picotool(unpacked)
            else:
                subprocess.run([str(unpacked / exe), "version"], check=True)
            (unpacked / VERSION).touch()
            backup = stage / "previous"
            if dest.exists():
                dest.rename(backup)
            try:
                unpacked.rename(dest)
            except OSError:
                if backup.exists():
                    backup.rename(dest)
                raise

        launcher = stage / "launcher"
        if windows:
            shutil.copy2(program, launcher)
        else:
            launcher.symlink_to("../picotool/picotool")
        os.replace(launcher, bindir / exe)
    print(f"Installed picotool at {bindir / exe}")


if __name__ == "__main__":
    main()
