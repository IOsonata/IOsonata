# Firmware Update User Guide

On an nRF52840 running the IOsonata `BleOta` application, update firmware over
BLE with one command. Give it the device identifier and the signed release file:

```sh
smpmgr --ble "$ble" upgrade --confirm "$signed_image"
```

The application receives the file in slot 1 and marks it pending. The command
then resets the board. On restart, `DfuBoot` verifies the signature, copies
the payload into slot 0 and starts the application. This is an overwrite
install. A working USB recovery bootloader gives you a way back if the new
application fails to advertise.

Once the board advertises again, verify the running version over BLE:

```sh
smpmgr --ble "$ble" image state-read
```

Look for the expected version in **slot 0** with **active=True**. A reset
acknowledgment alone only tells you that the previous application received
the reset request.

## Prepare a signed release

These commands use the nRF52840/S140 example and run from the IOsonata
repository root on macOS. Build the nRF52840 library, then the
`exemples/BleOta/ioc` project under that target, both in **Release** in
IOcomposer. Build the actual firmware changes before assigning a new version.

Use a Python virtual environment and install the host tools once:

```sh
python3 -m venv ../.venv
. ../.venv/bin/activate
python -m pip install --only-binary=cbor2 'cbor2==5.9.0' imgtool
```

The USB procedure below uses the standalone Nordic nRF Util command
`mcu-manager` (`nrfutil install mcu-manager`) and does not require
`smpmgr`, `smpclient`, or the Zephyr SDK. The BLE interoperability
examples use optional third-party host tools separately.

In subsequent terminals, activate the same environment. Set `version` to the
release you are building. If IOcomposer finds objcopy but the shell cannot,
set `objcopy` to the full path to the executable in the installed Arm xPack.

```sh
target=ARM/Nordic/nRF52/nRF52840
app="$target/exemples/BleOta/ioc/Release"
version=1.3.0
signed_image="$app/BleOta-$version.signed.bin"
objcopy=arm-none-eabi-objcopy

"$objcopy" -O binary "$app/BleOta.elf" "$app/BleOta.bin" &&
python3 Python/iodfu.py sign --key exemples/dfu/dfu_dev_key.pem --version "$version" \
  --slot-size 0x65FE0 \
  "$app/BleOta.bin" "$signed_image"
```

The example boot trusts the public key paired with the repository's
development key. For a product, keep the signing key private and build
`DfuBoot` with its matching public key. Here `0x65FE0` is the nRF52840
slot 1 capacity after reserving its two 16-byte trailer units. Slot 0 limits
the application payload to 396 KiB.

## Rollback protection

Use a monotonically increasing signed release version, including the build
number if used. IODfu does not add a separate security counter. The bootloader
checks the signature and compares the complete version against the accepted
version. A higher authenticated version is recorded before permanent
installation; an equal version may be retried for recovery. A lower version
is refused.

For the nRF52840/S140 development layout, the dedicated version record uses
the existing 4 KiB page at `0x8A000..0x8AFFF`. Slot sizes and addresses
are unchanged. Each 16-byte state unit stores the complete version and its
complement, so the page holds 256 increases, including build increments.
Provision fresh development devices with the new DfuBoot and application
built against the same layout. The old counter format is not a supported
provisioning format for this development revision. No deployed-product
migration is provided.

See [DFU architecture](architecture/dfu.md#persistent-release-version).
The revised bootloader and application have been hardware validated on IBK-NRF52840.

## Provision a board and install its first application

1. Build the nRF52840 `exemples/DfuBoot/ioc` project in **Release** against
   the rebuilt Release MCU library.
2. For initial provisioning, program the Nordic SDK
   `components/softdevice/s140/hex/s140_nrf52_7.2.0_softdevice.hex` and
   `$target/exemples/DfuBoot/ioc/Release/DfuBoot.hex` together. S140 includes
   the MBR. The boot HEX supplies the UICR boot address, `0xF4000`.
   A full-chip erase also clears application data and bonds.
3. Reset and connect native USB. A blank slot 0 enters recovery automatically.
   For a board with a valid application, hold Button 1 (P0.13 on the supplied
   IBK configuration) through reset, then release it. Find the CDC port with
   `nrfutil device list --traits mcuBoot` and select the IOsonata DFU device.
4. Set `port` to the device path shown on your Mac, then upload the signed
   file directly to slot 0:

```sh
port=/dev/cu.usbmodem142301   # replace with your board's port
nrfutil mcu-manager serial image-upload --serial-port "$port" --firmware "$signed_image" &&
nrfutil mcu-manager serial image-list --serial-port "$port"
```

With the bootloader running, a successful upload shows the signed version
and hash, `bootable=True` and `active=False`. Release Button 1 and run
`nrfutil mcu-manager serial reset --serial-port "$port"`. The example
starts S140 and advertises as
`IOsonataOTA`. This same USB procedure recovers a board whose application
cannot start BLE.

The [IODfu host utility](iodfu.md) provides a single confirmed USB or BLE update
operation using the same signed release. Both USB and native BLE installation
have been hardware validated on IBK-NRF52840, including BLE reconnection
and verification of the running image after restart.

## Find the BLE device on macOS

Disconnect any phone already using the example. With the board advertising,
obtain its identifier on the Mac that will perform the update:

```sh
ble=$(python - <<'PY'
import asyncio
from bleak import BleakScanner

device = asyncio.run(BleakScanner.find_device_by_name("IOsonataOTA", timeout=15))
if device is None:
    raise SystemExit("IOsonataOTA not found")
print(device.address)
PY
) && smpmgr --ble "$ble" image state-read
```

Slot 0 should now be active. For the next update, prepare a newer signed
release and use the one-command BLE upgrade above. Leave the upload slot at
its default: the SMP image number is 0, and the running application selects
physical slot 1 for staging.

## Storage and interrupted updates

| Situation | Device behavior |
|---|---|
| BLE upload loses power | Slot 0 can start again. Repeat the upload to replace the partial candidate. A parseable partial image can appear in slot 1; current firmware checks its contents before reporting it bootable and rejects activation on a hash mismatch. |
| An older signed image is uploaded | Upload completion and a later mark-by-hash request both check the version. Bytes can remain visible in slot 1 with `pending=False`. |
| Power fails during installation | The bootloader uses the pending image in slot 1 to retry the copy on restart. This behaviour was hardware validated with the previous bootloader; the revised version storage requires validation. |
| Direct USB recovery is interrupted | The old application may already have been overwritten. Re-enter USB recovery and repeat the upload. |

Full-image application-side OTA needs a complete running image and enough
separate storage for the signed replacement. The native nRF52840/S140 layout
provides 396 KiB for slot 0 and 408 KiB for slot 1. The nRF52832 xxAA/S132
layout provides 148 KiB and 152 KiB respectively. A 600 KiB payload exceeds
both native layouts. A 300 KiB payload fits the nRF52840 slots but exceeds
the nRF52832 slots. Include any linked SDC code when measuring the payload.

The native nRF52832 `DfuBoot` uses UART and `Python/dfu_wire.py` at 115200.
The native nRF52840 example uses SMP over USB CDC. The Nordic SDK
`dfu_ble` and `dfu_usb` projects use their own layouts and packages.
See [DFU architecture](architecture/dfu.md) and the
[DfuWire protocol](architecture/dfu_wire.md).


## nRF52840 validation history

The previous bootloader and signed firmware update implementation was
hardware validated on IBK-NRF52840 over native USB and BLE, including
installation verification and recovery. The new complete-version record
was also validated on the IBK-NRF52840 on 2026-12-07:

- Signed release 1.9.2 installed over USB in 2 seconds, verified and restarted.
- Native BLE update to 1.9.2+1 uploaded in 12 seconds, restarted, reconnected
  and verified the running image.
- Read-only GDB flash readback showed valid records for 1.8.0, 1.9.1,
  1.9.2 and 1.9.2+1. The final record stored the complete version including
  build 1, with both complementary words matching.
- The first USB upload timed out; a normal retry succeeded. A stale BleOta
  build was also identified by its linked symbols and rebuilt before the
  successful BLE test.

These results validate the update and version record readback on this board.
The previous interrupted-installation result remains historical and does
not constitute a new test of the revised record format.
See [IODfu](iodfu.md) for the host update procedure.

## nRF52840 Nordic Secure DFU package profile

Provision this profile once over SWD. Build `dfu_usb` with the
`Release_Package` configuration, nRF5 SDK 17.1 and the public key
corresponding to the product's Nordic package signing key. Use an S140
7.2.0 application linked with `gcc_nrf52840_xxaa_s140_sdk_usb_pkg_dfu.ld`.
Program the MBR/S140 image and the bootloader HEX including its UICR records.
A board with different programmed UICR addresses needs to be backed up and
erased before changing profiles. Enter USB Secure DFU and install the first
signed application, or provision it together with matching Nordic bootloader
settings over SWD.

| nRF52840 flash | Purpose |
|---|---|
| 0x27000 through 0x94FFF | Application and SDK update banks |
| 0x95000 through 0xDCFFF | 288 KiB package staging, including header and init packet |
| 0xDD000 through 0xDFFFF | Application NVM |
| 0xE0000 through 0xFDFFF | Nordic USB bootloader |
| 0xFE000 and 0xFF000 | MBR parameter and SDK settings pages |

An application can receive a Nordic ZIP by any transport. For each manifest
entry, pass the extracted signed init packet and its matching binary as two
`DfuSource_t` readers to `DfuMgr::StageNordic`. Configure the package store between the application linker symbols
`__dfu_nordic_stage_start` and `__dfu_nordic_stage_end`. With S140 enabled,
use `DfuStoreNvm` over the Nordic MCU NVM driver so S140 schedules the flash
operations. A bootloader or application running with the SoftDevice disabled
can use `DfuStoreTgt` over the same range. Reset after success. Stage a combined SoftDevice
and bootloader as the single binary named in its manifest. Deliver a separate
application entry after the system update has activated. The signed replacement
bootloader must preserve this profile to continue accepting staged packages.

On restart the SDK checks the signed command, dependencies, versions, available
bank space and payload hash. Its bootloader and MBR perform the privileged copy.
The native MCUboot trial and confirmation policy belongs to the IOsonata boot
profile. This Nordic profile uses Nordic's version rules. USB Secure DFU remains
available for packages that exceed the staging partition and fit the SDK banks.

### Receive a Nordic package on the DK UART

Build the managed `NordicPackageOta` application in Release and provision it
with the `dfu_usb / Release_Package` bootloader above. Both projects link the
same Nordic-format public key. Replace the supplied demonstration key for a
product. The application leaves the SoftDevice disabled and uses the DK
debug-probe virtual COM port, P0.06 TX and P0.08 RX, at 115200 baud. Use the
Nordic nRF5 SDK-compatible host tool with a ZIP signed for this board.
The DK advertises a 64-byte serial MTU to keep each encoded write within one
J-Link virtual COM USB packet. A packet receipt notification interval of one
makes the host wait for the receiver's offset and CRC after each write.

```sh
nrfutil dfu serial --package release.zip --port "$PORT" --baud-rate 115200 --flow-control 0 --packet-receipt-notification 1
```

The generic `DfuNordicObjects` receiver checks the signed init command and
the payload digest read back from flash. On the DK, executing the signed init
packet erases the first staging page. Each 4096-byte firmware object erases
new pages as it reaches them. This keeps the bulk erase out of the init
reply time. `DfuNordicSerial` provides SLIP
framing for an IOsonata UART or CDC interface. An interrupted connection can
resume at the reported offset while the application is running. After a
power loss during receipt the host starts a fresh upload. After the final
reply the example resets into the SDK bootloader, which independently checks
the package and applies its hardware, SoftDevice dependency and version rules.
A successful serial transfer reports receipt. Check the running application,
SoftDevice or bootloader version after reset to verify physical activation.

### Run the nRF52840 DK package test

Connect a dedicated nRF52840 DK through its J-Link debug USB port and close
the serial terminal. The test uses IOcomposer, nRF5 SDK 17.1 with S140 7.2.0,
Nordic nrfjprog, and nrfutil with the nrf5sdk-tools command (or pc-nrfutil 6.x).
The runner checks the active Python and IOcomposer's Tools/Python for intelhex
and, for hardware tests, pyserial. If needed it installs the packages in a
temporary virtual environment before programming. Run from the repository root.
This command erases the selected DK, including its application and UICR.

```sh
python3 tests/nordic/dfu_package_bench.py --erase-and-test
```

The runner builds the nRF52840 Release library, dfu_usb Release_Package and
NordicPackageOta Release, then checks the factory image and all five signed
packages before erasing. It selects a single probe and its matching virtual
COM port. With multiple probes or ports, specify `--snr` and `--port`.
To generate the same files offline, use `--prepare DIR` with a new directory.
The bench images use the repository's demonstration signing key.

| UART package | Expected state after the DK restarts |
|---|---|
| Application v2 | Application v2 installed, bootloader v1 |
| Signed application v1 | Downgrade consumed and rejected, application v2 still running |
| Bootloader v2 | Bootloader v2 installed, application v2 responds |
| S140 7.2.0 | S140 matches the SDK image, boot validation changes from CRC to SHA-256 |
| S140 and bootloader v3 | Bootloader v3 installed, S140 boot validation returns to CRC |

On 2026-12-05 the nRF52840 DK passed the factory check and all five UART
package tests above. After the combined update, the application responded
as expected and SWD readback confirmed application v2, bootloader v3, and
S140 7.2.0.

After each transfer the runner pings the application, reads the installed images
over SWD, and checks SDK settings and the consumed init packet. The application
and bootloader updates carry distinct bytes. Both SoftDevice transfers reuse
S140 7.2.0, so this run exercises reinstalling that release.

### Upgrade the installed S140 release

Leave the DK in the final state from the five-package bench and close the UART
terminal. Run this once to test S140 7.2.0 to 7.3.0 on the same application
and bootloader.

```sh
python3 tests/nordic/dfu_package_bench.py --upgrade-s140
```

The runner downloads the Nordic S140 HEX from a pinned Adafruit bootloader
revision. To use a local copy, pass its filename after `--upgrade-s140`.
It checks the firmware SHA-256 digest before signing the package. It reads
back the installed 7.2.0 image, application v2 and bootloader v3 over SWD,
then resets the DK and waits for the application to answer on UART before
sending the update. After the update resets the DK, the runner checks the application
ping, the complete 7.3.0 payload, SDK boot validation, and the application
and bootloader bytes against the pre-update readback. This mode skips the
factory erase, provisioning and the five preceding tests.

On 2026-12-05 the nRF52840 DK passed the in-place S140 7.2.0 to 7.3.0
upgrade over UART. After reset, application v2 answered the DFU ping. SWD
readback matched the complete S140 7.3.0 payload and its SDK SHA-256 boot
validation record. Application v2 and bootloader v3 each matched their
pre-upgrade flash contents byte for byte.
