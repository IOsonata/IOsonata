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


def download(url, archive, checksum):
    curl = "curl.exe" if os.name == "nt" else "curl"
    subprocess.run([curl, "-fL", "--retry", "3", "-o", str(archive), url], check=True)
    if hashlib.sha256(archive.read_bytes()).hexdigest() != checksum:
        raise ValueError(f"Checksum mismatch for {archive.name}")


def mac_source(stage, name, url, checksum):
    archive = stage / "download.tar"
    download(url, archive, checksum)
    source = stage / name
    source.mkdir()
    subprocess.run(["/usr/bin/tar", "-xf", str(archive), "--strip-components=1",
                    "-C", str(source)], check=True)
    return source


def build_mac_picotool(stage, unpacked):
    if subprocess.run(["/usr/bin/xcrun", "--find", "clang"], capture_output=True).returncode:
        raise SystemExit("Install Apple's Command Line Tools with xcode-select --install, "
                         "then rerun the picotool installer.")
    print("Building picotool for this Mac with Apple's Command Line Tools.", flush=True)
    sources = "https://codeload.github.com"
    pico = mac_source(stage, "picotool-src", f"{sources}/raspberrypi/picotool/tar.gz/{VERSION}",
                      "07946d294ab5c474b610660c53c5d94216e4ab13555de075ed521f98afc4f44c")
    sdk = mac_source(stage, "sdk", f"{sources}/raspberrypi/pico-sdk/tar.gz/{VERSION}",
                     "38d315b7091985134721cd3bb6a9656f0ef8462ec8dc7b62d5886bc7a9d275a2")
    tls = mac_source(stage, "mbedtls",
                     f"{sources}/Mbed-TLS/mbedtls/tar.gz/0bebf8b8c7f07abe3571ded48a11aa907a1ffb20",
                     "61ac65f6362f898677b2a4cf2a769b41e4aee0985cb45f046d3b719388e5be59")
    usb = mac_source(stage, "libusb",
                     "https://github.com/libusb/libusb/releases/download/v1.0.29/libusb-1.0.29.tar.bz2",
                     "5977fc950f8d1395ccea9bd48c06b3f808fd3c2c961b44b0c2e6e29fc3a70a85")
    kit = mac_source(stage, "cmake",
                     "https://github.com/Kitware/CMake/releases/download/v3.31.8/cmake-3.31.8-macos-universal.tar.gz",
                     "d1449f969c54d5c00886d5b643340d493dfb3c81cb39ee29b35453395c11ebf7")
    cmake = kit / "CMake.app/Contents/bin/cmake"
    env = dict(os.environ, PATH="/usr/bin:/bin:/usr/sbin:/sbin", CC="/usr/bin/clang",
               CXX="/usr/bin/clang++")
    subprocess.run([str(usb / "configure"), "--disable-shared", "--enable-static"],
                   cwd=usb, env=env, check=True)
    subprocess.run(["make", "-C", "libusb", "-j2"], cwd=usb, env=env, check=True)
    # Static libusb uses these macOS frameworks (see libusb configure.ac).
    libs = f"{usb}/libusb/.libs/libusb-1.0.a;-lobjc;-Wl,-framework,IOKit;" \
           "-Wl,-framework,CoreFoundation;-Wl,-framework,Security"
    build = stage / "build"
    subprocess.run([str(cmake), "-G", "Unix Makefiles", "-S", str(pico), "-B", str(build),
                    f"-DPICO_SDK_PATH={sdk}", f"-DPICO_MBEDTLS_PATH={tls}",
                    f"-DLIBUSB_INCLUDE_DIR={usb}/libusb", f"-DLIBUSB_LIBRARIES={libs}",
                    "-DPICOTOOL_FLAT_INSTALL=ON", f"-DCMAKE_INSTALL_PREFIX={stage.parent}"],
                   env=env, check=True)
    subprocess.run([str(cmake), "--build", str(build), "--target", "picotool",
                    "--parallel", "2"], env=env, check=True)
    shutil.copy2(build / "picotool", unpacked / "picotool")
    (unpacked / "libusb-1.0.0.dylib").unlink()
    subprocess.run([str(unpacked / "picotool"), "version"], check=True)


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
                system == "Darwin" and (program.is_symlink() or not mac_picotool_works(program))):
            name = f"picotool-{VERSION}-{suffix}"
            url = f"https://github.com/raspberrypi/pico-sdk-tools/releases/download/v{VERSION}-0/{name}"
            archive = stage / name
            download(url, archive, PACKAGES[suffix])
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
                    build_mac_picotool(stage, unpacked)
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
