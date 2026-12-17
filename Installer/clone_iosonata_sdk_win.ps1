# clone_iosonata_sdk_win.ps1
# =========================================================
#  clone_iosonata_sdk_win
# ---------------------------------------------------------
#  Purpose: Clone IOsonata SDK and dependencies
#  Platform: Windows (PowerShell)
#  Version: v1.1.4
# =========================================================

param(
    [string]$SdkHome = "$env:USERPROFILE\IOcomposer",
	[ValidateSet("normal", "force")]
    [string]$Mode = "normal",
	[Alias("Iocomposer")]
    [switch]$Eclipse,
    [switch]$NoBuild,
    [switch]$Help
)

$ErrorActionPreference = 'Stop'
$SCRIPT_VERSION = "v1.1.4"

# --- Banner ---
function Show-Banner {
    Write-Host ""
    Write-Host "=========================================================" -ForegroundColor Blue
    Write-Host "     IOsonata SDK Cloning Utility for Windows" -ForegroundColor White
    Write-Host "     Version: $SCRIPT_VERSION" -ForegroundColor White
    Write-Host "=========================================================" -ForegroundColor Blue
}

# --- Help Menu ---
function Show-Help {
    Show-Banner
    Write-Host "Usage: .\clone_iosonata_sdk_win.ps1 [options]" -ForegroundColor White
    Write-Host ""
    Write-Host "Options:" -ForegroundColor White
    Write-Host "  -SdkHome <path>     Set custom root directory (default: ~\IOcomposer)"
    Write-Host "  -Mode <mode>        Clone mode: 'normal' (default) or 'force'"
    Write-Host "  -Iocomposer         Configure IOcomposer/CDT properties (-Eclipse alias)"
    Write-Host "  -NoBuild            Skip IOsonata library auto-build step"
    Write-Host "  -Help               Show this help message and exit"
    Write-Host ""
    Write-Host "Examples:" -ForegroundColor White
    Write-Host "  .\clone_iosonata_sdk_win.ps1                     # Clone into ~\IOcomposer"
    Write-Host "  .\clone_iosonata_sdk_win.ps1 -SdkHome C:\Dev    # Custom directory"
    Write-Host "  .\clone_iosonata_sdk_win.ps1 -Mode force         # Force re-clone all repos"
    Write-Host "  .\clone_iosonata_sdk_win.ps1 -Eclipse            # Also configure Eclipse"
    Write-Host ""
    exit 0
}

if ($Help) { Show-Help }

# --- Prepare directories ---
$ROOT = $SdkHome
if (-not (Test-Path $ROOT)) {
    New-Item -Path $ROOT -ItemType Directory -Force | Out-Null
}
$ROOT = (Resolve-Path $ROOT).Path
$EXT = Join-Path $ROOT "external"
if (-not (Test-Path $EXT)) {
    New-Item -Path $EXT -ItemType Directory -Force | Out-Null
}

Show-Banner
Write-Host "Root directory:       $ROOT" -ForegroundColor White
Write-Host "Mode:                 $Mode" -ForegroundColor White
Write-Host "External path:        $EXT" -ForegroundColor White

# --- Detect Eclipse Installation ---
$ECLIPSE_DIR = "$env:ProgramFiles\IOcomposer"
if (-not (Test-Path "$ECLIPSE_DIR\eclipse.exe")) {
	$ECLIPSE_DIR = "$env:ProgramFiles\Eclipse Embedded CDT"
}
$ECLIPSE_INSTALLED = $false
if (Test-Path "$ECLIPSE_DIR\eclipse.exe") {
    $ECLIPSE_INSTALLED = $true
    Write-Host "   `[OK`] Eclipse detected at $ECLIPSE_DIR" -ForegroundColor Green
    Write-Host "=========================================================`n" -ForegroundColor Blue
}
Write-Host "Configure Eclipse:    $Eclipse" -ForegroundColor White
Write-Host "Skip auto-build:      $NoBuild" -ForegroundColor White
Write-Host "---------------------------------------------------------" -ForegroundColor Blue
Write-Host ""

# Native programs do not throw on nonzero exit codes in Windows PowerShell.
function Invoke-Git {
	& git @args
	if ($LASTEXITCODE -ne 0) {
		throw "Git failed with exit code $LASTEXITCODE`: $args"
	}
}

# --- Function: Clone or update repo ---
function Sync-Repository {
    param(
        [string]$Url,
        [string]$Target,
        [bool]$RecurseSubmodules = $false
    )
    
    if (Test-Path $Target) {
        if ($Mode -eq "force") {
            Write-Host "   `[WARN`] Re-cloning $Target ..." -ForegroundColor Yellow
            Remove-Item -Path $Target -Recurse -Force
            if ($RecurseSubmodules) {
                Invoke-Git clone --depth=1 --recurse-submodules $Url $Target
            } else {
                Invoke-Git clone --depth=1 $Url $Target
            }
        } else {
            Write-Host "   `[INFO`] Updating $Target ..." -ForegroundColor Yellow
            Push-Location $Target
            try {
                Invoke-Git pull --rebase
                if ($RecurseSubmodules) {
                    Write-Host "      -> Updating submodules..." -ForegroundColor Blue
                    Invoke-Git submodule update --init --recursive
                }
            } finally {
                Pop-Location
            }
        }
    } else {
        Write-Host "   `[INFO`] Cloning $Target ..." -ForegroundColor Blue
        if ($RecurseSubmodules) {
            Invoke-Git clone --depth=1 --recurse-submodules $Url $Target
            Write-Host "      `[OK`] Submodules initialized" -ForegroundColor Green
        } else {
            Invoke-Git clone --depth=1 $Url $Target
        }
    }
}

# --- Function: Clone a repository pinned to a tag ---
# Existing checkouts are preserved unless force mode is explicitly requested.
function Sync-PinnedRepository {
    param(
        [string]$Url,
        [string]$Target,
        [string]$Ref
    )

    if ((Test-Path $Target) -and ($Mode -ne "force")) {
        Push-Location $Target
        try {
			$current = $null
			try { $current = git describe --tags --exact-match 2>$null } catch { $current = $null }
			if ($LASTEXITCODE -ne 0) { $current = $null }
        } finally {
            Pop-Location
        }
        if ($current -eq $Ref) {
            Write-Host "   `[INFO`] Keeping $Target at $Ref" -ForegroundColor Yellow
            return
        }
		throw "Pinned checkout needs attention; preserved: $Target (required $Ref). Align it manually or use force mode to replace it."
    }
    if (Test-Path $Target) {
        Remove-Item -Path $Target -Recurse -Force
    }
    Write-Host "   `[INFO`] Cloning $Target at $Ref ..." -ForegroundColor Blue
    Invoke-Git clone --depth=1 --branch $Ref $Url $Target
}

# nRF52 follows the newest stable v3.4.x tag, never main or a release candidate.
function Sync-NrfxlibNrf52 {
	$Url = "https://github.com/nrfconnect/sdk-nrfxlib.git"
	$Target = Join-Path $EXT "sdk-nrfxlib_3.4"
	$tags = @(Invoke-Git ls-remote --tags --refs --sort=-version:refname $Url 'refs/tags/v3.4.*')
	$Ref = $tags | ForEach-Object {
		if ($_ -cmatch '^\S+\s+refs/tags/(v3\.4\.[0-9]+)$') {
			$Matches[1]
		}
	} | Select-Object -First 1
	if (-not $Ref) {
		throw "No stable v3.4.x nrfxlib tag found; checkout preserved: $Target"
	}

	if ((-not (Test-Path -LiteralPath $Target)) -or ($Mode -eq 'force')) {
		Sync-PinnedRepository -Url $Url -Target $Target -Ref $Ref
		return
	}
	$item = Get-Item -LiteralPath $Target -Force
	if (($item.Attributes -band [IO.FileAttributes]::ReparsePoint) -or
		(-not (Test-Path -LiteralPath (Join-Path $Target '.git')))) {
		throw "Expected an nRF52 Git checkout; preserved: $Target"
	}
	$changes = @(Invoke-Git -C $Target status --porcelain --untracked-files=all --ignore-submodules=none)
	if ($changes.Count -ne 0) {
		throw "Local changes found; nrfxlib checkout preserved: $Target. Resolve them before updating."
	}
	$branch = Invoke-Git -C $Target branch --show-current
	$current = @(Invoke-Git -C $Target tag --points-at HEAD --list 'v3.4.*' --sort=-version:refname) |
		Where-Object { $_ -cmatch '^v3\.4\.[0-9]+$' } | Select-Object -First 1
	if ($branch -or (-not $current)) {
		throw "Expected a detached stable v3.4.x release; checkout preserved: $Target. Select a release tag to enable updates."
	}
	if ($current -eq $Ref) {
		Write-Host "Keeping $Target at latest v3.4.x release $Ref"
		return
	}

	Write-Host "Updating $Target from $current to $Ref ..."
	Invoke-Git -C $Target fetch --depth=1 --no-tags $Url "refs/tags/${Ref}:refs/tags/$Ref"
	Invoke-Git -C $Target checkout --detach --no-overwrite-ignore $Ref
}

# STM32CubeWBA holds the platform files of the ST BLE link layer that the
# STM32WBA examples build. Only their platform and utility folders are checked
# out. IOsonata does not require separate HAL or CMSIS downloads.
# Exact example-only SDK revisions; preserve existing checkouts in normal mode.
function Sync-PinnedCommitRepository {
	param(
		[string]$Url,
		[string]$Target,
		[string]$Commit
	)
	if (Test-Path $Target) {
		$current = & git -C $Target rev-parse HEAD 2>$null
		if ($LASTEXITCODE -eq 0 -and $current -eq $Commit) {
			Write-Host "   [INFO] Keeping $Target at $Commit"
			return
		}
		if ($Mode -ne "force") {
			throw "Pinned checkout preserved: $Target (required commit $Commit). Use force mode to replace it."
		}
	}
	$stage = "$Target.stage-$([guid]::NewGuid().ToString('N'))"
	New-Item -ItemType Directory -Path $stage | Out-Null
	try {
		& git -C $stage init -q
		if ($LASTEXITCODE -ne 0) { throw "Failed to initialize $stage" }
		& git -C $stage remote add origin $Url
		if ($LASTEXITCODE -ne 0) { throw "Failed to configure $Url" }
		& git -C $stage fetch -q --depth=1 origin $Commit
		if ($LASTEXITCODE -ne 0) { throw "Failed to fetch pinned commit $Commit" }
		& git -C $stage checkout -q --detach FETCH_HEAD
		if ($LASTEXITCODE -ne 0) { throw "Failed to checkout $Commit" }
		if (Test-Path $Target) {
			Remove-Item -Path $Target -Recurse -Force
		}
		Move-Item -Path $stage -Destination $Target
	} finally {
		if (Test-Path $stage) {
			Remove-Item -Path $stage -Recurse -Force
		}
	}
}

function Sync-CubeWba {
    $Target = Join-Path $EXT "STM32CubeWBA"
    $Ref = "v1.11.0"

    if ((Test-Path $Target) -and ($Mode -ne "force")) {
        Push-Location $Target
        try {
			$current = $null
			try { $current = git describe --tags --exact-match 2>$null } catch { $current = $null }
			if ($LASTEXITCODE -ne 0) { $current = $null }
        } finally {
            Pop-Location
        }
        if (($current -eq $Ref) -and
			(Test-Path "$Target\Projects\Common\WPAN\Interfaces" -PathType Container) -and
			(Test-Path "$Target\Utilities\lpm\tiny_lpm" -PathType Container) -and
						(Test-Path "$Target\Projects\NUCLEO-WBA65RI\Applications\BLE\BLE_DataThroughput_Client\Core\Src\app_entry.c" -PathType Leaf) -and
			(Test-Path "$Target\Drivers\STM32WBAxx_HAL_Driver\Inc\stm32wbaxx_hal.h" -PathType Leaf) -and
			(Test-Path "$Target\Drivers\CMSIS\Device\ST\STM32WBAxx\Include\stm32wbaxx.h" -PathType Leaf) -and
			(Test-Path "$Target\Middlewares\ST\STM32_WPAN\link_layer\ll_sys\src\ll_sys_cs.c" -PathType Leaf) -and
			(Test-Path "$Target\Projects\NUCLEO-WBA65RI\Applications\BLE\BLE_p2pServer\STM32_WPAN\Target\linklayer_plat.c" -PathType Leaf)) {
            Write-Host "   `[INFO`] Keeping $Target at $Ref" -ForegroundColor Yellow
            return
        }
		throw "Pinned checkout needs attention; preserved: $Target (required $Ref). Align it manually or use force mode to replace it."
    }
    if (Test-Path $Target) {
        Remove-Item -Path $Target -Recurse -Force
    }
    Write-Host "   `[INFO`] Cloning $Target at $Ref ..." -ForegroundColor Blue
    Invoke-Git clone --depth=1 --branch $Ref --filter=blob:none --sparse https://github.com/STMicroelectronics/STM32CubeWBA.git $Target
    Push-Location $Target
    try {
        Invoke-Git sparse-checkout set --skip-checks Projects/Common/WPAN Projects/NUCLEO-WBA65RI/Applications/BLE/BLE_p2pServer Projects/NUCLEO-WBA65RI/Applications/BLE/BLE_DataThroughput_Client Drivers/CMSIS Drivers/STM32WBAxx_HAL_Driver Middlewares/ST/STM32_WPAN Utilities
		Invoke-Git submodule update --init --depth=1 -- Drivers/CMSIS/Device/ST/STM32WBAxx Drivers/STM32WBAxx_HAL_Driver Middlewares/ST/STM32_WPAN
    } finally {
        Pop-Location
    }
}

# --- IOsonata Library Build Function ---

# ---------------------------------------------------------
# Clone IOsonata
# ---------------------------------------------------------
Write-Host ">>> Cloning IOsonata..." -ForegroundColor Green
Sync-Repository -Url "https://github.com/IOsonata/IOsonata.git" -Target "$ROOT\IOsonata"
Sync-Repository -Url "https://github.com/IOsonata/TaktOS.git" -Target "$ROOT\TaktOS"

# ---------------------------------------------------------
# Clone External Repos
# ---------------------------------------------------------
Write-Host ""
Write-Host ">>> Cloning dependencies into: $EXT" -ForegroundColor Blue
Write-Host ""

$repos = @{
    "https://github.com/NordicSemiconductor/nrfx.git" = "nrfx"
    "https://github.com/IOsonata/sdk-nrf-bm.git" = "sdk-nrf-bm"
    "https://github.com/nrfconnect/sdk-nrfxlib.git" = "sdk-nrfxlib"
    "https://github.com/nrfconnect/sdk-oberon-psa-crypto.git" = "sdk-oberon-psa-crypto"
    "https://github.com/nrfconnect/sdk-mbedtls.git" = "sdk-mbedtls"
    "https://github.com/IOsonata/nRF5_SDK.git" = "nRF5_SDK"
    "https://github.com/IOsonata/nRF5_SDK_Mesh.git" = "nRF5_SDK_Mesh"
    "https://github.com/boschsensortec/Bosch-BSEC2-Library.git" = "BSEC"
    "https://github.com/xioTechnologies/Fusion.git" = "Fusion"
    "https://github.com/dlaidig/vqf.git" = "vqf"
    "https://github.com/lvgl/lvgl.git" = "lvgl"
    "https://github.com/lwip-tcpip/lwip.git" = "lwip"
    "https://github.com/hathach/tinyusb.git" = "tinyusb"
    "https://github.com/Mbed-TLS/TF-PSA-Crypto.git" = "TF-PSA-Crypto"
}

foreach ($repo in $repos.GetEnumerator()) {
    $target = Join-Path $EXT $repo.Value
    Sync-Repository -Url $repo.Key -Target $target -RecurseSubmodules $false
}

# ---------------------------------------------------------
# nRF52 SDC follows stable v3.4.x releases alongside the default main checkout.
Sync-NrfxlibNrf52

# Preserve current shared SDKs while installing example-specific revisions.
Sync-PinnedCommitRepository -Url "https://github.com/raspberrypi/pico-sdk.git" -Target "$EXT\pico-sdk" -Commit "a1438dff1d38bd9c65dbd693f0e5db4b9ae91779"
Sync-PinnedCommitRepository -Url "https://github.com/hathach/tinyusb.git" -Target "$EXT\tinyusb_lm20" -Commit "064afa3774cbbb2093d6af9805bdaa15b4e0f751"

# Clone FreeRTOS-Kernel
# ---------------------------------------------------------
Write-Host ""
Write-Host ">>> Cloning FreeRTOS-Kernel..." -ForegroundColor Blue
Sync-Repository -Url "https://github.com/FreeRTOS/FreeRTOS-Kernel.git" -Target "$EXT\FreeRTOS-Kernel" -RecurseSubmodules $false

# ST BLE middleware and the platform files it needs, matching versions:
# STM32CubeWBA v1.11.0 uses stm32-mw-wpan v2.11.0.
Write-Host ""
Write-Host ">>> Cloning ST BLE middleware..." -ForegroundColor Blue
Sync-PinnedRepository -Url "https://github.com/STMicroelectronics/stm32-mw-wpan.git" -Target "$EXT\stm32-mw-wpan" -Ref "v2.11.0"
Sync-CubeWba

Write-Host ""
Write-Host "   `[OK`] All repositories cloned successfully!" -ForegroundColor Green

# Generate makefile_path.mk
# ---------------------------------------------------------
Write-Host ""
Write-Host ">>> Generating makefile_path.mk for Makefile-based builds..." -ForegroundColor Cyan

$MAKEFILE_PATH_MK = Join-Path $ROOT "IOsonata\makefile_path.mk"

# Convert Windows paths to Unix-style for Makefiles
$ROOT_UNIX = $ROOT -replace '\\', '/'
$EXT_UNIX = $EXT -replace '\\', '/'

$makefileContent = @"
# makefile_path.mk
# Auto-generated by clone_iosonata_sdk_win.ps1
# This file contains path macros for IOsonata projects
# Include this file in your project Makefile: include `$(IOSONATA_ROOT)/makefile_path.mk

# ============================================
# IOsonata Paths
# ============================================
IOSONATA_ROOT = `$(IOCOMPOSER_HOME)/IOsonata
IOSONATA_INCLUDE = `$(IOSONATA_ROOT)/include
IOSONATA_SRC = `$(IOSONATA_ROOT)/src

# ============================================
# ARM-specific Paths
# ============================================
ARM_ROOT = `$(IOSONATA_ROOT)/ARM
ARM_CMSIS = `$(ARM_ROOT)/CMSIS
ARM_CMSIS_INCLUDE = `$(ARM_CMSIS)/Core/Include
ARM_INCLUDE = `$(ARM_ROOT)/include
ARM_SRC = `$(ARM_ROOT)/src
ARM_LDSCRIPT = `$(ARM_ROOT)/ldscript

# Vendor-specific paths
ARM_NORDIC = `$(ARM_ROOT)/Nordic
ARM_NXP = `$(ARM_ROOT)/NXP
ARM_ST = `$(ARM_ROOT)/ST
ARM_MICROCHIP = `$(ARM_ROOT)/Microchip
ARM_RENESAS = `$(ARM_ROOT)/Renesas

# ============================================
# RISC-V-specific Paths
# ============================================
RISCV_ROOT = `$(IOSONATA_ROOT)/RISCV
RISCV_INCLUDE = `$(RISCV_ROOT)/include
RISCV_SRC = `$(RISCV_ROOT)/src
RISCV_LDSCRIPT = `$(RISCV_ROOT)/ldscript

# Vendor-specific paths
RISCV_ESPRESSIF = `$(RISCV_ROOT)/Espressif
RISCV_NORDIC = `$(RISCV_ROOT)/Nordic
RISCV_RENESAS = `$(RISCV_ROOT)/Renesas

# ============================================
# External Libraries
# ============================================
EXTERNAL_ROOT = `$(IOCOMPOSER_HOME)/external
NRFX_ROOT = `$(EXTERNAL_ROOT)/nrfx
SDK_NRF_BM_ROOT = `$(EXTERNAL_ROOT)/sdk-nrf-bm
SDK_NRFXLIB_ROOT = `$(EXTERNAL_ROOT)/sdk-nrfxlib
SDK_NRFXLIB_NRF52_ROOT = `$(EXTERNAL_ROOT)/sdk-nrfxlib_3.4
NRF5_SDK_ROOT = `$(EXTERNAL_ROOT)/nRF5_SDK
NRF5_SDK_MESH_ROOT = `$(EXTERNAL_ROOT)/nRF5_SDK_Mesh
BSEC_ROOT = `$(EXTERNAL_ROOT)/BSEC
FUSION_ROOT = `$(EXTERNAL_ROOT)/Fusion
VQF_ROOT = `$(EXTERNAL_ROOT)/vqf
LVGL_ROOT = `$(EXTERNAL_ROOT)/lvgl
LWIP_ROOT = `$(EXTERNAL_ROOT)/lwip
FREERTOS_KERNEL_ROOT = `$(EXTERNAL_ROOT)/FreeRTOS-Kernel
TINYUSB_ROOT = `$(EXTERNAL_ROOT)/tinyusb

# ============================================
# Additional IOsonata Modules
# ============================================
FATFS_ROOT = `$(IOSONATA_ROOT)/fatfs
LITTLEFS_ROOT = `$(IOSONATA_ROOT)/littlefs
MICRO_ECC_ROOT = `$(IOSONATA_ROOT)/micro-ecc

# ============================================
# Common Include Paths (for -I flags)
# ============================================
IOSONATA_INCLUDES = -I`$(IOSONATA_INCLUDE) \
                    -I`$(IOSONATA_INCLUDE)/bluetooth \
                    -I`$(IOSONATA_INCLUDE)/audio \
                    -I`$(IOSONATA_INCLUDE)/converters \
                    -I`$(IOSONATA_INCLUDE)/coredev \
                    -I`$(IOSONATA_INCLUDE)/display \
                    -I`$(IOSONATA_INCLUDE)/imu \
                    -I`$(IOSONATA_INCLUDE)/miscdev \
                    -I`$(IOSONATA_INCLUDE)/pwrmgnt \
                    -I`$(IOSONATA_INCLUDE)/sensors \
                    -I`$(IOSONATA_INCLUDE)/storage \
                    -I`$(IOSONATA_INCLUDE)/sys \
                    -I`$(IOSONATA_INCLUDE)/usb

ARM_INCLUDES = -I`$(ARM_INCLUDE) \
               -I`$(ARM_CMSIS_INCLUDE)

RISCV_INCLUDES = -I`$(RISCV_INCLUDE)

# ============================================
# Environment Variables (optional)
# ============================================
ifndef IOCOMPOSER_HOME
`$(error IOCOMPOSER_HOME is not set. Please set it to your IOcomposer root directory)
endif

export NRFX_HOME := `$(NRFX_ROOT)
export NRFXLIB_HOME := `$(SDK_NRFXLIB_ROOT)
export NRFXLIB_NRF52_HOME := `$(SDK_NRFXLIB_NRF52_ROOT)
export NRF5_SDK_HOME := `$(NRF5_SDK_ROOT)
export NRF5_SDK_MESH_HOME := `$(NRF5_SDK_MESH_ROOT)
export BSEC_HOME := `$(BSEC_ROOT)
"@

Set-Content -Path $MAKEFILE_PATH_MK -Value $makefileContent

Write-Host "   `[OK`] makefile_path.mk created at: $MAKEFILE_PATH_MK" -ForegroundColor Green
Write-Host "   Projects can include it with: include `$(IOSONATA_ROOT)/makefile_path.mk"
Write-Host "   Make sure to set IOCOMPOSER_HOME=$ROOT_UNIX in your environment or Makefile"
Write-Host ""

# ---------------------------------------------------------
# Install IOsonata Eclipse Plugin (helper function)
# ---------------------------------------------------------
function Install-IosonataPlugin {
    param([string]$EclipseDir)
    
    Write-Host ""
    Write-Host ">>> Installing IOsonata Eclipse Plugin..." -ForegroundColor Cyan
    
    $pluginDir = "$ROOT\IOsonata\Installer\eclipse_plugin"
    $dropinsDir = "$EclipseDir\dropins"
    
    # Check if plugin directory exists
    if (-not (Test-Path $pluginDir)) {
        Write-Host "   `[WARN`] Plugin directory not found at $pluginDir" -ForegroundColor Yellow
        Write-Host "    Skipping plugin installation."
        return
    }
    
    # Find the latest plugin jar file
    $pluginFiles = Get-ChildItem -Path $pluginDir -Filter "org.iosonata.embedcdt.templates.wizard_*.jar" -ErrorAction SilentlyContinue
    
    if (-not $pluginFiles -or $pluginFiles.Count -eq 0) {
        Write-Host "   `[WARN`] No IOsonata plugin jar file found in $pluginDir" -ForegroundColor Yellow
        Write-Host "    Skipping plugin installation."
        return
    }
    
    # Sort by version and get the latest
    $latestPlugin = $pluginFiles | Sort-Object Name -Descending | Select-Object -First 1
    
    Write-Host "   -> Found plugin: $($latestPlugin.Name)" -ForegroundColor Green
    
    # Create dropins directory if it doesn't exist
    if (-not (Test-Path $dropinsDir)) {
        New-Item -Path $dropinsDir -ItemType Directory -Force | Out-Null
    }
    
    # Remove old versions of the plugin
    $oldPlugins = Get-ChildItem -Path $dropinsDir -Filter "org.iosonata.embedcdt.templates.wizard_*.jar" -ErrorAction SilentlyContinue
    
    if ($oldPlugins) {
        Write-Host "   -> Removing old plugin versions..." -ForegroundColor Yellow
        foreach ($oldPlugin in $oldPlugins) {
            Write-Host "      - Removing: $($oldPlugin.Name)"
            Remove-Item -Path $oldPlugin.FullName -Force
        }
    }
    
    # Copy the latest plugin to dropins
    Write-Host "   -> Installing plugin to $dropinsDir" -ForegroundColor Cyan
    Copy-Item -Path $latestPlugin.FullName -Destination $dropinsDir -Force
    
    Write-Host "   `[OK`] IOsonata Eclipse Plugin installed: $($latestPlugin.Name)" -ForegroundColor Green
}

# ---------------------------------------------------------
# Configure Eclipse (if requested)
# ---------------------------------------------------------
if ($Eclipse) {
    Write-Host ""
    Write-Host "=========================================================" -ForegroundColor Blue
    Write-Host "Configuring Eclipse System Properties" -ForegroundColor White
    Write-Host "=========================================================" -ForegroundColor Blue
    Write-Host ""
    
    $ECLIPSE_INI = Join-Path $ECLIPSE_DIR "eclipse.ini"
    
    if (-not (Test-Path $ECLIPSE_INI)) {
        Write-Host "   `[ERR`] Eclipse not found at: $ECLIPSE_DIR" -ForegroundColor Red
        Write-Host "   Please install Eclipse first or skip Eclipse configuration." -ForegroundColor Yellow
    } else {
        Write-Host "   `[OK`] Eclipse found" -ForegroundColor Green
        Write-Host ""
        Write-Host ">>> Configuring IOsonata and IOcomposer system properties..."
        
        # Convert Windows paths to forward slashes for Java
        $ROOT_JAVA = $ROOT -replace '\\', '/'
        $IOSONATA_PATH_JAVA = $ROOT_JAVA

        # Read eclipse.ini content
        $iniContent = Get-Content $ECLIPSE_INI
        
        # Remove old properties if they exist
        $iniContent = $iniContent | Where-Object { 
            $_ -notmatch '^-Diosonata\.home=' -and 
            $_ -notmatch '^-Diosonata_loc=' -and 
            $_ -notmatch '^-Diocomposer_home=' 
        }
        
        # Find -vmargs line index
        $vmArgsIndex = -1
        for ($i = 0; $i -lt $iniContent.Count; $i++) {
            if ($iniContent[$i] -eq '-vmargs') {
                $vmArgsIndex = $i
                break
            }
        }
        
        if ($vmArgsIndex -ge 0) {
            # Insert after -vmargs
            $newContent = @()
            $newContent += $iniContent[0..$vmArgsIndex]
            $newContent += "-Diosonata_loc=$IOSONATA_PATH_JAVA"
            $newContent += "-Diocomposer_home=$ROOT_JAVA"
            if ($vmArgsIndex + 1 -lt $iniContent.Count) {
                $newContent += $iniContent[($vmArgsIndex + 1)..($iniContent.Count - 1)]
            }
            $iniContent = $newContent
        } else {
            # No -vmargs section, add it at the end
            $iniContent += "-vmargs"
            $iniContent += "-Diosonata_loc=$IOSONATA_PATH_JAVA"
            $iniContent += "-Diocomposer_home=$ROOT_JAVA"
        }
        
        # Write back to eclipse.ini (requires admin if in Program Files)
        try {
            Set-Content -Path $ECLIPSE_INI -Value $iniContent
            
            Write-Host "   `[OK`] Eclipse system properties configured:" -ForegroundColor Green
            Write-Host "   iosonata_loc = $IOSONATA_PATH_JAVA" -ForegroundColor White
            Write-Host "   iocomposer_home = $ROOT_JAVA" -ForegroundColor White
            Write-Host ""
            Write-Host "   `[INFO`] Usage in CDT projects:" -ForegroundColor Yellow
            Write-Host "   `${system_property:iosonata_loc}/include"
            Write-Host "   `${system_property:iocomposer_home}/external/nrfx"
            Write-Host ""
            
            # Install Eclipse plugin
            Install-IosonataPlugin -EclipseDir $ECLIPSE_DIR
            Write-Host ""
            
            Write-Host "   `[WARN`] Restart Eclipse for changes to take effect." -ForegroundColor Yellow
        } catch {
            Write-Host "   `[ERR`] Failed to write eclipse.ini. Try running as Administrator." -ForegroundColor Red
            Write-Host "   Error: $($_.Exception.Message)" -ForegroundColor Red
        }
    }
}

# ---------------------------------------------------------
# Summary
# ---------------------------------------------------------
Write-Host ""
Write-Host "=========================================================" -ForegroundColor Blue
Write-Host "Summary" -ForegroundColor White
Write-Host "=========================================================" -ForegroundColor Blue
Write-Host "IOsonata Root:        $ROOT" -ForegroundColor White
Write-Host "IOsonata Framework:   $ROOT\IOsonata" -ForegroundColor White
Write-Host "External Repos:       $EXT" -ForegroundColor White
Write-Host "IDAP Tools:           $ROOT\Tools\IDAP-Link" -ForegroundColor White
Write-Host ""
Write-Host "Cloned repositories:" -ForegroundColor White
Write-Host "  - IOsonata"
Write-Host "  - nrfx"
Write-Host "  - sdk-nrf-bm"
Write-Host "  - sdk-nrfxlib (main, nRF53 and later)"
Write-Host "  - sdk-nrfxlib_3.4 (latest stable v3.4.x, nRF52)"
Write-Host "  - nRF5_SDK"
Write-Host "  - nRF5_SDK_Mesh"
Write-Host "  - BSEC"
Write-Host "  - Fusion"
Write-Host "  - vqf"
Write-Host "  - lvgl"
Write-Host "  - lwip"
Write-Host "  - FreeRTOS-Kernel"
Write-Host "  - tinyusb"
Write-Host "  - stm32-mw-wpan v2.11.0 and STM32CubeWBA v1.11.0 (pinned)"
Write-Host ""

if ($Eclipse -and (Test-Path "$ECLIPSE_DIR\eclipse.ini")) {
    Write-Host "Eclipse Configuration:" -ForegroundColor White
    Write-Host "  - System properties configured"
    Write-Host "  - iosonata_loc = $ROOT\IOsonata"
    Write-Host "  - iocomposer_home = $ROOT"
    Write-Host ""
}

Write-Host "---------------------------------------------------------" -ForegroundColor Blue

# --- Detect Toolchain Installation ---
$TOOLCHAIN_INSTALLED = $false
$armGcc = Get-Command "arm-none-eabi-gcc" -ErrorAction SilentlyContinue
if ($armGcc) {
    $TOOLCHAIN_INSTALLED = $true
    Write-Host "   [OK] ARM toolchain detected" -ForegroundColor Green
}

# --- Auto-Build IOsonata Libraries (if Eclipse detected) ---
if (-not $NoBuild -and $ECLIPSE_INSTALLED -and $TOOLCHAIN_INSTALLED) {
    $BUILD_SCRIPT = "$ROOT\IOsonata\Installer\build_iosonata_lib_win.ps1"
    
    if (Test-Path $BUILD_SCRIPT) {
        Write-Host ""
        Write-Host "=========================================================" -ForegroundColor Blue
        Write-Host "   IOsonata Library Auto-Build" -ForegroundColor White
        Write-Host "=========================================================" -ForegroundColor Blue
        Write-Host ""
        & $BUILD_SCRIPT -SdkHome $ROOT
		if ($LASTEXITCODE -ne 0) { throw "Library build failed with exit code $LASTEXITCODE" }
    } else {
        Write-Host ""
        Write-Host "Note: Build script not found at:" -ForegroundColor Yellow
        Write-Host "      $BUILD_SCRIPT"
        Write-Host ""
        Write-Host "To build libraries, download build script from:"
        Write-Host "  https://github.com/IOsonata/IOsonata"
        Write-Host ""
    }
} elseif (-not $ECLIPSE_INSTALLED) {
    Write-Host ""
    Write-Host "Note: Eclipse not detected." -ForegroundColor Yellow
    Write-Host "      To build IOsonata libraries, install Eclipse and run:"
    Write-Host "      .\install_iocdevtools_win.ps1"
    Write-Host ""
} elseif (-not $TOOLCHAIN_INSTALLED) {
    Write-Host ""
    Write-Host "Note: ARM toolchain not detected." -ForegroundColor Yellow
    Write-Host "      To build IOsonata libraries, install toolchains first by running:"
    Write-Host "      .\install_iocdevtools_win.ps1"
    Write-Host ""
}

Write-Host "Done. Happy building!" -ForegroundColor Green
Write-Host ""
