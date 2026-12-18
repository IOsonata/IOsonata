# IOsonata Development Tools - User Guide

Welcome to IOsonata! This guide explains the installation and build scripts available for setting up your IOsonata MCU development environment.

## Table of Contents

- [Overview](#overview)
- [Available Scripts](#available-scripts)
- [Quick Start](#quick-start)
- [Online Installation](#online-installation-no-clone-required)
- [Installation Scripts](#installation-scripts)
- [Clone Scripts](#clone-scripts)
- [Build Scripts](#build-scripts)
- [Common Workflows](#common-workflows)
- [Troubleshooting](#troubleshooting)
- [Platform-Specific Notes](#platform-specific-notes)

---

## Overview

IOsonata is a cross-platform C++ framework for embedded MCU development. These scripts automate the setup of your development environment including:

- **IOcomposer development environment** - For embedded C/C++ development and debugging
- **ARM and RISC-V toolchains** - Cross-compilers and build tools
- **IOsonata SDK** - The framework source code
- **Dependencies** - External libraries (Nordic SDKs, TinyUSB, LVGL, etc.)
- **Library builds** - Pre-compiled IOsonata libraries for your target MCU

## IDAP tools and probe firmware

The installers install IDAPnRFProg and IDAPSetTarget release `2_4_260521` in
`<SDK home>/Tools/bin`. Normal runs upgrade old installations, repair missing or
changed files, and skip files already installed by this installer at that release.
`--force-update` (Windows: `-ForceUpdate`) downloads them again. The installer
records the package version and installed executable hashes in
`Tools/IDAP/installed.json`; it does not run the programmer to detect its version.

Firmware is downloaded to these separate directories:

- `Tools/IDAP/Firmware/IDAP-Link_R2/build_2_4_260521/firmware.bin`
- `Tools/IDAP/Firmware/IDAP-Link_R3/build_2_4_260521/firmware.bin`
- `Tools/IDAP/Firmware/IDAP-M/build_2_4_260521/firmware.bin`

Use the file matching the probe hardware revision. The installer downloads
firmware only; it does not flash an attached probe. All tool archives and firmware
must pass SHA-256 checks before any installed file is replaced.

To update only IDAP tools and download firmware from a current checkout:

```bash
python3 Installer/install_idap.py --root "$HOME/IOcomposer" --platform macos
```

Use `linux` or `windows` for those platforms and supply the corresponding SDK
home. Add `--force` to download again. Published filenames and hashes are kept
in `Installer/install_idap.py` and must be updated when a new release is adopted.

## Available Scripts

#
---

## Online Installation (No Clone Required)

You can run the installation scripts directly from GitHub without cloning the repository first!

### One-Line Installation

**macOS:**
```bash
curl -fsSL https://raw.githubusercontent.com/IOsonata/IOsonata/refs/heads/main/Installer/install_iocdevtools_macos.sh | bash
```

**Linux:**
```bash
curl -fsSL https://raw.githubusercontent.com/IOsonata/IOsonata/refs/heads/main/Installer/install_iocdevtools_linux.sh | bash
```

**Windows (PowerShell as Administrator):**
```powershell
iwr -useb https://raw.githubusercontent.com/IOsonata/IOsonata/refs/heads/main/Installer/install_iocdevtools_win.ps1 | iex
```

### Recommended: Download Then Run

For better security, download and review the script first:

**macOS/Linux:**
```bash
# Download
curl -O https://raw.githubusercontent.com/IOsonata/IOsonata/refs/heads/main/Installer/install_iocdevtools_macos.sh

# Review (IMPORTANT!)
cat install_iocdevtools_macos.sh | less

# Run
chmod +x install_iocdevtools_macos.sh
./install_iocdevtools_macos.sh
```
**Linux:**
```bash
# Download
curl -O https://raw.githubusercontent.com/IOsonata/IOsonata/refs/heads/main/Installer/install_iocdevtools_linux.sh

# Review (IMPORTANT!)
cat install_iocdevtools_linux.sh | less

# Run
chmod +x install_iocdevtools_linux.sh
./install_iocdevtools_linux.sh
```

**Windows:**
```powershell
# Download
Invoke-WebRequest -Uri https://raw.githubusercontent.com/IOsonata/IOsonata/refs/heads/main/Installer/install_iocdevtools_win.ps1 -OutFile install_iocdevtools_win.ps1

# Review (IMPORTANT!)
notepad install_iocdevtools_win.ps1

# Run
.\install_iocdevtools_win.ps1
```

> **⚠️ Security Note**: Always review scripts before running them, especially when piping from the internet. See [ONLINE_INSTALLATION.md](ONLINE_INSTALLATION.md) for detailed security best practices.

## Installation Scripts (Complete Setup)

Install everything needed for IOsonata development:

| Platform | Script | Description |
|----------|--------|-------------|
| macOS | `install_iocdevtools_macos.sh` | Full macOS development environment |
| Linux | `install_iocdevtools_linux.sh` | Full Linux development environment |
| Windows | `install_iocdevtools_win.ps1` | Full Windows development environment |

### Clone Scripts (Repository Setup)

Clone IOsonata and dependencies without installing tools:

| Platform | Script | Description |
|----------|--------|-------------|
| macOS | `clone_iosonata_sdk_macos.sh` | Clone repositories on macOS |
| Linux | `clone_iosonata_sdk_linux.sh` | Clone repositories on Linux |
| Windows | `clone_iosonata_sdk_win.ps1` | Clone repositories on Windows |

### Build Scripts (Library Building)

Build IOsonata libraries for specific MCU targets:

| Platform | Script | Description |
|----------|--------|-------------|
| macOS | `build_iosonata_lib_macos.sh` | Build libraries on macOS |
| Linux | `build_iosonata_lib_linux.sh` | Build libraries on Linux |
| Windows | `build_iosonata_lib_win.ps1` | Build libraries on Windows |

---

## Quick Start

### For New Users (Complete Setup)

**macOS:**
```bash
./install_iocdevtools_macos.sh
```

**Linux:**
```bash
./install_iocdevtools_linux.sh
```

**Windows (PowerShell as Administrator):**
```powershell
.\install_iocdevtools_win.ps1
```

This will:
1. Install the IOcomposer development environment
2. Install ARM and RISC-V toolchains
3. Clone IOsonata SDK and dependencies
4. Prompt you to build libraries for your MCU

### For Existing IOcomposer or Compatible CDT Users

If you already have IOcomposer or a compatible Eclipse Embedded CDT installation:

**Clone repositories:**
```bash
./clone_iosonata_sdk_macos.sh  # or linux/win
```

**Build libraries:**
```bash
./build_iosonata_lib_macos.sh  # or linux/win
```

---

## Installation Scripts

### Purpose

Installation scripts set up a **complete development environment** from scratch:

- Install the IOcomposer development environment
- Install xPack ARM GCC and RISC-V GCC toolchains
- Install OpenOCD debugger
- Clone IOsonata SDK
- Clone all dependencies (Nordic SDKs, TinyUSB, FreeRTOS, etc.)
- Configure the development environment with the required IOsonata paths
- Optionally build IOsonata libraries

The IOsonata installers own the complete IOcomposer installation: Eclipse
Embedded CDT runtime, IOcomposer AI and UI plugins, branding, toolchains,
SDK setup and external SDK indexing. The scripts hosted at iocomposer.io only
download and invoke these installers, forwarding arguments and failures.
Plugin JARs and splash assets remain published in `I-SYST/iocomposer.io/plugin`.

The runtime keeps Eclipse launcher filenames (`eclipse`, `eclipse.exe`,
`eclipse.ini`). It is installed directly in the final IOcomposer directory;
there is no post-install directory rename. Existing standalone Eclipse
installations remain available as a compatibility fallback for clone/build
scripts. Shared Eclipse user profiles are preserved on uninstall.

Use `--iocomposer <path>` on Unix or `-IocomposerDir <path>` on Windows to
select the IDE destination independently of the SDK root (`--home` or
`-SdkHome`). Unix `--eclipse` remains an alias for the IDE destination.
Existing IOcomposer installations at a non-default path can be updated by
passing that path explicitly. No existing Eclipse installation is moved or
removed unless explicitly selected as the IDE destination.

Both IOcomposer plugins are required. A discovery, download or archive failure
stops installation; both downloads are validated before replacing installed
plugins. The splash and SDK index are optional and report failures as warnings.
The macOS app is signed after configuration and again after the build step.

Website launchers are maintained only in `I-SYST/iocomposer.io` at the repository
root. The website scripts delegate to these IOsonata installers. Merge the
IOsonata installer changes before updating the website launchers.

### Usage

#### macOS

```bash
# Basic installation
./install_iocdevtools_macos.sh

# Custom SDK and IDE directories
./install_iocdevtools_macos.sh --home /path/to/sdk --iocomposer /Applications/IOcomposer.app

# Force reinstall everything
./install_iocdevtools_macos.sh --force-update

# Uninstall (keeps repositories)
./install_iocdevtools_macos.sh --uninstall

# Show help
./install_iocdevtools_macos.sh --help
```

#### Linux

```bash
# Basic installation
./install_iocdevtools_linux.sh

# Custom SDK and IDE directories
./install_iocdevtools_linux.sh --home /path/to/sdk --iocomposer /path/to/iocomposer

# Force reinstall
./install_iocdevtools_linux.sh --force-update

# Show help
./install_iocdevtools_linux.sh --help
```

#### Windows

```powershell
# Run PowerShell as Administrator, then:

# Basic installation
.\install_iocdevtools_win.ps1

# Custom installation directory
.\install_iocdevtools_win.ps1 -SdkHome C:\Dev\IOsonata -IocomposerDir C:\Tools\IOcomposer

# Force reinstall
.\install_iocdevtools_win.ps1 -ForceUpdate

# Show help
Get-Help .\install_iocdevtools_win.ps1
```

### Firmware tools and Python environment

The managed layout below is relative to the SDK root, not the IDE directory:

| Tool | Linux/macOS | Windows |
|---|---|---|
| IDAP tools | `Tools/bin/IDAPnRFProg` | `Tools/bin/IDAPnRFProg.exe` |
| Python command | `Tools/bin/python3` | `Tools/bin/python.cmd` |
| pyOCD command | `Tools/bin/pyocd` | `Tools/bin/pyocd.cmd` |

IOcomposer installs IntelHex 2.3.0 into the same managed Python environment
as pyOCD. IntelHex provides `hexmerge.py` for combining Intel HEX images;
SRecord is not installed or required. Existing SRecord installations are untouched.

The installer adds the managed Python and IDAP-Link tool directories to the
IDE project PATH preferences. The generated `makefile_path.mk` includes
`PYTHON` and `PYOCD`. No venv activation is required when invoking their
executables directly.

Merge bootloader and application images with overlap rejection (the default):

```bash
"$HOME/IOcomposer/Tools/bin/hexmerge.py" --overlap=error -o combined.hex bootloader.hex application.hex
```

On Windows, use `%USERPROFILE%\\IOcomposer\\Tools\\Python\\Scripts\\hexmerge.py`
with the Python interpreter in the same `Scripts` directory. Custom SDK roots
use their corresponding `Tools/Python` path.

All three installers install or update pyOCD in a Python virtual environment at
`$ROOT/Tools/Python`, where `ROOT` defaults to `~/IOcomposer`. A usable existing
managed environment is reused directly. Linux requires a host Python 3.9 or
newer with `venv` when the managed environment must be created. Windows and
macOS bootstrap pinned Python 3.12.4 installers when no suitable interpreter is
available; the macOS package is the official signed python.org universal2
package. Python packages inside the managed venv are installed without sudo.

On macOS, to install only pyOCD, leaving IOcomposer and the other tools alone:

```bash
bash Installer/install_iocdevtools_macos.sh --pyocd-only
```

Use `--home /path/to/sdk` to select another root. The installer adds
`/usr/local/bin/pyocd` only if that path is unused; it preserves another
installation's command. The executable can always be invoked directly:

```bash
~/IOcomposer/Tools/bin/pyocd --version
~/IOcomposer/Tools/bin/pyocd list
```

Normal installation updates pyOCD; `--force-update` reinstalls its packages.
Uninstall removes this virtual environment and only its own command symlink.
Device packs are installed separately for the required MCU. For STM32WBA65:

```bash
~/IOcomposer/Tools/bin/pyocd pack find stm32wba65
~/IOcomposer/Tools/bin/pyocd pack install stm32wba65
~/IOcomposer/Tools/bin/pyocd list --targets
```

Use the exact target name reported by the installed pack. Pack availability does
not establish that programming and debugging have passed on the board. pyOCD
supports ST-LINK probes; J-Link probes additionally require SEGGER's software.

The default OpenOCD installation remains xPack. For targets such as STM32WBA6x
that need newer upstream support, Homebrew can build the development version:

```bash
brew update
brew install --HEAD open-ocd
brew --prefix open-ocd
```

Set the IDE's OpenOCD executable to `<prefix>/bin/openocd` and its scripts
directory to `<prefix>/share/openocd/scripts`. Do not mix these scripts with the
older xPack executable.

References: [pyOCD installation](https://pyocd.io/docs/installing.html),
[pyOCD target packs](https://pyocd.io/docs/target_support.html),
[Homebrew OpenOCD](https://formulae.brew.sh/formula/open-ocd).

### What Gets Installed

**Default Installation Paths:**

| Platform | IDE runtime | Toolchains | IOsonata SDK |
|----------|-------------|------------|--------------|
| macOS | `/Applications/IOcomposer.app` | `/opt/xPacks` | `~/IOcomposer` |
| Linux | `~/iocomposer` | `/opt/xPacks` | `~/IOcomposer` |
| Windows | `C:\Program Files\IOcomposer` | `C:\Program Files\xPacks` | `%USERPROFILE%\IOcomposer` |

**Repository Structure:**
```
~/IOcomposer/                     (or custom --home path)
├── IOsonata/                     # Main framework
│   ├── ARM/                      # ARM MCU implementations
│   ├── RISC-V/                   # RISC-V MCU implementations
│   ├── include/                  # Public headers
│   ├── src/                      # Core source code
│   └── Installer/                    # Build scripts
│       ├── build_iosonata_lib_macos.sh
│       ├── build_iosonata_lib_linux.sh
│       └── build_iosonata_lib_win.ps1
└── external/                     # Dependencies
    ├── nrfx/                     # Nordic HAL
    ├── sdk-nrf-bm/              # Nordic bare-metal SDK
    ├── sdk-nrfxlib/             # Nordic libraries, main (nRF53 and later)
    ├── sdk-nrfxlib_3.4/         # Nordic libraries, latest stable v3.4.x (nRF52)
    ├── nRF5_SDK/                # Nordic SDK v17
    ├── nRF5_SDK_Mesh/           # Nordic Mesh SDK
    ├── BSEC/                    # Bosch sensor library
    ├── Fusion/                  # Sensor fusion library
    ├── vqf/                     # Quaternion filter
    ├── lvgl/                    # Graphics library
    ├── lwip/                    # TCP/IP stack
    ├── FreeRTOS-Kernel/         # RTOS kernel
    └── tinyusb/                 # USB stack
```

### Nordic SDC dependencies

The macOS, Linux and Windows installers keep two nrfxlib checkouts:

| MCU series | Directory under external | Revision | IDE variable |
| --- | --- | --- | --- |
| nRF52 | `sdk-nrfxlib_3.4` | Latest stable `v3.4.x` tag | `NRFXLIB_NRF52_HOME` |
| nRF53 and later | `sdk-nrfxlib` | `main` (default) | `NRFXLIB_HOME` |

Each installer run queries upstream tags and selects the highest stable
`v3.4.x` version. Release candidates and other version series are excluded.
A clean detached release checkout advances to that tag when a newer patch is
available. Normal mode preserves local changes, branches and untagged commits,
and reports that they must be resolved before updating. If the tag lookup
fails or no stable `v3.4.x` tag exists, installation stops without changing
the nRF52 checkout.

All nRF52 MCU libraries, examples and application templates that use nrfxlib
reference `external/sdk-nrfxlib_3.4` for their headers and archives. Nordic removed
nRF52 support from nrfxlib main. Keep each target's headers and libraries in
the same checkout. The generated `makefile_path.mk` exports
`SDK_NRFXLIB_NRF52_ROOT` and `NRFXLIB_NRF52_HOME` for nRF52;
`SDK_NRFXLIB_ROOT` and `NRFXLIB_HOME` select the default checkout.

For an existing installation, rerun the SDK clone script with the same root
directory, then clean and rebuild the affected nRF52 SDC libraries and
applications. For example, on macOS:

```sh
zsh Installer/clone_iosonata_sdk_macos.sh --home "$HOME/IOcomposer" --no-build
```

Use the Linux `.sh` or Windows `.ps1` clone script on those platforms. If the
default `sdk-nrfxlib` checkout was manually detached at an older tag, select
its `main` branch before updating it; the nRF52 release checkout is separate.

### Installation Time

Approximate time to complete installation:

- **Download + Install**: 10-20 minutes (depends on internet speed)
- **First-time library build**: 5-10 minutes per MCU target

---

## Clone Scripts

### Purpose

Clone scripts are for users who **already have IOcomposer or a compatible CDT environment** and toolchains installed. They only:

- Clone IOsonata SDK
- Clone all dependencies
- Configure CDT system properties (optional)
- Optionally build libraries when a compatible development environment is detected

### Usage

#### macOS

```bash
# Clone to default location (~/IOcomposer)
./clone_iosonata_sdk_macos.sh

# Clone to custom location
./clone_iosonata_sdk_macos.sh --home /path/to/custom

# Force re-clone all repositories
./clone_iosonata_sdk_macos.sh --mode force

# Also configure CDT system properties
./clone_iosonata_sdk_macos.sh --eclipse

# Show help
./clone_iosonata_sdk_macos.sh --help
```

#### Linux

```bash
# Clone to default location
./clone_iosonata_sdk_linux.sh

# Clone to custom location
./clone_iosonata_sdk_linux.sh --home /path/to/custom

# Force re-clone
./clone_iosonata_sdk_linux.sh --mode force

# Configure CDT system properties
./clone_iosonata_sdk_linux.sh --eclipse
```

#### Windows

```powershell
# Clone to default location
.\clone_iosonata_sdk_win.ps1

# Clone to custom location
.\clone_iosonata_sdk_win.ps1 -SdkHome C:\Dev\IOsonata

# Force re-clone
.\clone_iosonata_sdk_win.ps1 -Mode force

# Configure CDT system properties
.\clone_iosonata_sdk_win.ps1 -Eclipse
```

### When to Use Clone Scripts

Use clone scripts when:

- ✅ You already have IOcomposer or a compatible CDT installation
- ✅ You already have ARM/RISC-V toolchains
- ✅ You only need the IOsonata source code
- ✅ You're setting up a new workspace
- ✅ You want to update repositories

### What Gets Cloned

Clone scripts download the same repositories as installation scripts:
- IOsonata framework
- All external dependencies (Nordic SDKs, TinyUSB, etc.)

---

## Build Scripts

### Purpose

Build scripts compile IOsonata libraries for specific MCU targets. These standalone scripts can be run:

- **Multiple times** - Build for different MCUs without re-running installer
- **After source changes** - Rebuild libraries when you modify IOsonata code
- **From anywhere** - As long as IOcomposer or a compatible Eclipse Embedded CDT installation and IOsonata are installed

The scripts list every `lib/ioc` library project except the host libraries
and the unfinished `RISCV/Nordic/nRF54/nRF54H20/lib/ioc` project. They then build the TaktOS
`ARM/<core>/ioc` and `RISCV/rv32/<architecture>/ioc` library projects
(CLINT, CLIC, INTMTX). Legacy `RISCV/<core>/ioc` projects remain discoverable;
the historical exclusions for `ARM/cm55/ioc` and `RISCV/esp32c3/ioc`
remain. The RV32 libraries build and verify all eight configurations:
Debug and Release for IMC, IMAC, IMAFC and IMAFDC. An absent or empty
expected archive fails the project build.

### Usage

#### macOS

```bash
# Build with default IOsonata location (~/IOcomposer)
./build_iosonata_lib_macos.sh

# Build with custom IOsonata location
./build_iosonata_lib_macos.sh --home /path/to/iosonata

# Show help
./build_iosonata_lib_macos.sh --help
```

#### Linux

```bash
# Build with default location
./build_iosonata_lib_linux.sh

# Build with custom location
./build_iosonata_lib_linux.sh --home /path/to/iosonata

# Show help
./build_iosonata_lib_linux.sh --help
```

#### Windows

```powershell
# Build with default location
.\build_iosonata_lib_win.ps1

# Build with custom location
.\build_iosonata_lib_win.ps1 -SdkHome C:\Dev\IOsonata

# Show help
Get-Help .\build_iosonata_lib_win.ps1
```

### Interactive Menu

The build script discovers current IOsonata library projects from `*/lib/ioc/.project`. The exact menu depends on the checkout. Representative output is:

```
=========================================================
  IOsonata + TaktOS Library Builder (macOS)
  Version: v2.4.2
=========================================================

✓ IOcomposer found at: /Applications/IOcomposer.app
✓ IOsonata SDK found at: /Users/john/IOcomposer/IOsonata

Available IOsonata library projects:

   1) ARM/Nordic/nRF52/nRF52832/lib/ioc
   2) ARM/Nordic/nRF52/nRF52840/lib/ioc
   3) ARM/Nordic/nRF53/nRF5340_App/lib/ioc
   4) ARM/Nordic/nRF53/nRF5340_Net/lib/ioc
   5) ARM/Nordic/nRF54/nRF54L15/lib/ioc
   6) ARM/Nordic/nRF54/nRF54LM20A/lib/ioc
   7) ARM/Nordic/nRF54/nRF54LM20B/lib/ioc
   8) ARM/Nordic/nRF91/nRF9160/lib/ioc
   9) ARM/Nordic/nRF91/nRF91x1/lib/ioc
   A) Build All
   0) Exit

Select IOsonata project to build (0-9 or A):
```

### What Gets Built

For each MCU target, the build script creates:

```
IOsonata/ARM/Nordic/nRF52/nRF52840/lib/ioc/
├── Debug/
│   └── libIOsonata_nRF52840.a      # Debug build (with symbols)
└── Release/
    └── libIOsonata_nRF52840.a      # Release build (optimized)
```

These libraries are then linked into your firmware projects.

### Build Time

- **First build**: 3-5 minutes per MCU
- **Incremental rebuild**: 1-2 minutes

### Build Output

After successful build:

```
✅ IOsonata library build completed for ARM/Nordic/nRF52/nRF52840/lib/ioc

Libraries created:
-rw-r--r--  1 john  staff   2.1M Jan  3 10:30 Debug/libIOsonata_nRF52840.a
-rw-r--r--  1 john  staff   1.8M Jan  3 10:30 Release/libIOsonata_nRF52840.a

=========================================================
Build complete! You can now use these libraries in your
firmware projects.
=========================================================
```

---

## Common Workflows

### Workflow 1: Fresh Start (New User)

```bash
# 1. Install everything
./install_iocdevtools_macos.sh

# 2. During installation, select MCU to build
#    (e.g., nRF52840)

# 3. Start developing!
# Open IOcomposer and import your firmware project
```

### Workflow 2: Supporting Multiple MCUs

You're developing a product that uses three different MCUs:

```bash
# Build for nRF52840
./build_iosonata_lib_macos.sh
# Select the nRF52840 lib/ioc project

# Build for nRF52832
./build_iosonata_lib_macos.sh
# Select the nRF52832 lib/ioc project

# Build for STM32F4
./build_iosonata_lib_macos.sh
# Select the desired STM32F4 lib/ioc project when available in the current checkout

# All three libraries ready!
```

### Workflow 3: Updating IOsonata

When new IOsonata version is released:

```bash
# 1. Update IOsonata repository
cd ~/IOcomposer/IOsonata
git pull

# 2. Rebuild libraries for your MCU
cd ~/IOcomposer
./build_iosonata_lib_macos.sh
```

### Workflow 4: Contributing to IOsonata

You're making changes to IOsonata framework:

```bash
# 1. Make your changes
cd ~/IOcomposer/IOsonata
vim src/iopincfg.cpp

# 2. Rebuild library to test
cd ~/IOcomposer
./build_iosonata_lib_macos.sh

# 3. Test in your firmware project

# 4. Repeat until satisfied
```

### Workflow 5: Clean Reinstall

Something went wrong, start fresh:

```bash
# 1. Uninstall (keeps repositories and workspaces)
./install_iocdevtools_macos.sh --uninstall

# 2. Reinstall
./install_iocdevtools_macos.sh --force-update
```

### Workflow 6: Setting Up Team Environment

Setting up multiple developers on your team:

```bash
# Each developer runs:
./install_iocdevtools_macos.sh

# Or if team already has standardized tools:
./clone_iosonata_sdk_macos.sh

# Build for your team's MCU target(s)
./build_iosonata_lib_macos.sh
```

---

## Troubleshooting

### Installation Issues

#### "Permission denied" errors

**macOS/Linux:**
```bash
chmod +x install_iocdevtools_macos.sh
./install_iocdevtools_macos.sh
```

**Windows:**
```powershell
# Run PowerShell as Administrator
# Right-click PowerShell → "Run as Administrator"
```

#### IOcomposer/CDT runtime installation fails

**macOS:**
```bash
# Check the installed runtime
ls -la /Applications/IOcomposer.app

# Remove it and try again
sudo rm -rf /Applications/IOcomposer.app
./install_iocdevtools_macos.sh --force-update
```

**Linux:**
```bash
# Check the installed runtime
ls -la ~/iocomposer

# Remove and reinstall
rm -rf ~/iocomposer
./install_iocdevtools_linux.sh --force-update
```

#### Out of disk space

Installation requires approximately:
- **IDE runtime**: 500 MB
- **Toolchains**: 1.5 GB
- **Repositories**: 2 GB
- **Total**: ~4 GB free space needed

### Build Issues

#### "IOcomposer or Eclipse not found"

**macOS:**
```bash
# Check preferred IOcomposer and compatibility fallback locations
ls -ld /Applications/IOcomposer.app /Applications/Eclipse.app 2>/dev/null

# If neither is installed, run the installer
./install_iocdevtools_macos.sh
```

**Linux:**
```bash
# Check preferred IOcomposer and compatibility fallback locations
ls -ld ~/iocomposer /opt/iocomposer ~/eclipse /opt/eclipse 2>/dev/null

# If none is installed, run the installer
./install_iocdevtools_linux.sh
```

#### "IOsonata directory not found"

```bash
# Check IOsonata location
ls -la ~/IOcomposer/IOsonata

# If not found, clone it
./clone_iosonata_sdk_macos.sh
```

#### Build fails with compiler errors

The build script prints the exact log path when a project fails. On macOS and Linux, build logs are created as `/tmp/build_lib_*.log`.

Common causes include a missing toolchain, a corrupted `.cproject`, or an incompatible IOcomposer/CDT runtime.

#### Build hangs indefinitely

The build scripts use `-no-indexer` to avoid indexer-related headless build hangs. If a build still hangs, terminate the current IOcomposer/CDT headless process and run the build script again.

### Repository Issues

#### Git clone fails

```bash
# Check internet connection
ping github.com

# Check if git is installed
git --version

# If git missing, install it first
# macOS: xcode-select --install
# Linux: sudo apt-get install git
# Windows: Download from git-scm.com
```

#### Repository already exists

```bash
# Normal mode skips existing repositories
./clone_iosonata_sdk_macos.sh

# To force re-clone
./clone_iosonata_sdk_macos.sh --mode force
```

---

## Platform-Specific Notes

### macOS

**Requirements:**
- macOS 10.15+ (Catalina or later)
- Xcode Command Line Tools: `xcode-select --install`
- 4 GB free disk space

**Default Paths:**
- IDE runtime: `/Applications/IOcomposer.app`
- Toolchains: `/opt/xPacks`
- IOsonata: `~/IOcomposer`

**Notes:**
- Installation requires `sudo` for the IDE runtime and toolchains
- First launch may show a security warning - allow it in System Preferences
- Build scripts use the IOcomposer/CDT managed-build headless launcher

### Linux

**Requirements:**
- Ubuntu 22.04+ or an equivalent distribution with Python 3.9+ and `venv`
- `sudo` access for system installations
- 4 GB free disk space

Ubuntu 20.04 can be used only when a separate Python 3.9-or-newer interpreter
with `venv` is already available; its default Python 3.8 is insufficient for
the managed pyOCD environment.

**Default Paths:**
- IDE runtime: `~/iocomposer`
- Toolchains: `/opt/xPacks`
- IOsonata: `~/IOcomposer`

**Package Dependencies:**
The installer will check and prompt to install:
- `curl`, `tar`, `wget`
- `git`
- Java Runtime (for the CDT runtime)

**Notes:**
- Installation requires `sudo` for system paths such as the toolchain directory
- Build scripts use the IOcomposer/CDT managed-build headless launcher
- The CDT runtime may require GTK3 libraries on some distributions

### Windows

**Requirements:**
- Windows 10/11
- PowerShell 5.1+ (built into Windows)
- Administrator privileges
- 4 GB free disk space

**Default Paths:**
- IDE runtime: `C:\Program Files\IOcomposer`
- Toolchains: `C:\Program Files\xPacks`
- IOsonata: `%USERPROFILE%\IOcomposer`

**Notes:**
- **Must run PowerShell as Administrator** for installation
- Installation requires 7-Zip (auto-installed if missing)
- Windows Defender may scan downloaded files (slows installation)
- Consider adding exclusions for development directories

**PowerShell Execution Policy:**
```powershell
# If you get execution policy errors
Set-ExecutionPolicy -ExecutionPolicy Bypass -Scope Process

# Then run the script
.\install_iocdevtools_win.ps1
```

---

## Advanced Usage

### Custom Installation Paths

All scripts support custom paths:

```bash
# Install to custom location
./install_iocdevtools_macos.sh --home /Volumes/External/Development

# Clone to custom location
./clone_iosonata_sdk_macos.sh --home /Volumes/External/Development

# Build from custom location
./build_iosonata_lib_macos.sh --home /Volumes/External/Development
```

### Automated/Scripted Installation

For CI/CD or automated setups:

```bash
# Installation scripts can run non-interactively
# They will skip library build prompt if no TTY

# Clone scripts are fully automated
./clone_iosonata_sdk_macos.sh --home /path/to/ci/workspace

# Build scripts require interactive selection
# For automation, call the IOcomposer/CDT managed-build headless application directly
```

### Using a Different Development Environment

If you have a compatible Eclipse Embedded CDT installation, the build scripts can use it as a fallback:

```bash
# Clone repositories only
./clone_iosonata_sdk_macos.sh

# Point the build script to the compatible CDT installation
./build_iosonata_lib_macos.sh --eclipse /path/to/Eclipse.app
```

---

## Getting Help

### Script Help

All scripts have built-in help:

```bash
# macOS/Linux
./install_iocdevtools_macos.sh --help
./clone_iosonata_sdk_macos.sh --help
./build_iosonata_lib_macos.sh --help

# Windows
Get-Help .\install_iocdevtools_win.ps1
Get-Help .\clone_iosonata_sdk_win.ps1
Get-Help .\build_iosonata_lib_win.ps1
```

### Log Files

Build scripts print the exact log path when a project fails. On macOS and Linux, logs are written under `/tmp` using the `build_lib_*.log` pattern.

### Community Support

- **GitHub Issues**: Report bugs or request features
- **IOsonata Website**: [https://iosonata.com](https://iosonata.com)
- **Documentation**: [https://github.com/IOsonata/IOsonata](https://github.com/IOsonata/IOsonata)

---

## FAQ

### Q: Which script should I use?

**A:** For first-time setup, use the **installation script** for your platform. It does everything.

### Q: Can I use an existing Eclipse Embedded CDT installation?

**A:** Yes. IOcomposer is preferred, but the build scripts retain a compatible Eclipse Embedded CDT fallback.

### Q: How do I build for multiple MCUs?

**A:** Run the **build script** multiple times, selecting a different MCU each time.

### Q: Do I need to rebuild libraries when I update IOsonata?

**A:** Yes, after pulling new IOsonata code, run the build script to recompile libraries.

### Q: Can I build libraries without IOcomposer?

**A:** The build scripts require IOcomposer or a compatible Eclipse Embedded CDT installation because they use the managed-build headless application. IOcomposer is the preferred environment.

### Q: What if I don't want to build libraries?

**A:** During installation, select **0) Skip library build** when prompted.

### Q: How do I uninstall?

**A:** On macOS/Linux, run the installer with `--uninstall`. On Windows, use `-Uninstall`. This removes tools but keeps your repositories and workspaces.

### Q: Can I have multiple IOsonata installations?

**A:** Yes. Use `--home` on macOS/Linux or `-SdkHome` on Windows to select a different SDK root.

---

## License

IOsonata is released under the Apache License 2.0. See LICENSE file in the repository for details.

---

## Version History

- **v1.0.0** - Initial release with refactored standalone build scripts
- Current script revisions are maintained in the scripts themselves; use each script's built-in help/version reporting for the installed revision.

---

**Happy Building!** 🚀

For the latest updates and documentation, visit: [https://github.com/IOsonata/IOsonata](https://github.com/IOsonata/IOsonata)


### Compiler toolchains

The IOcomposer development-tool installers provision GNU Arm and RISC-V toolchains. They do not install or configure LLVM; the currently deployed Eclipse Embedded CDT integration does not provide the intended LLVM support. Existing user-managed LLVM installations are not modified.

### Consolidated tools

The installed Python, pyOCD, and IntelHex commands are exposed in `Tools/bin`.
IDAPnRFProg and IDAPSetTarget are also installed into `Tools/bin` when provided
by the downloaded IDAP archive. The SDK clone scripts do not install tools.
The Python virtual environment remains isolated in `Tools/Python` and is not
moved on an existing SDK installation.

LLVM is not installed or configured by the IOcomposer development-tool installers. Existing user-managed LLVM installations are preserved.
