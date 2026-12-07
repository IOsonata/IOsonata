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
imgtool sign --key exemples/dfu/dfu_dev_key.pem --version "$version" \
  --header-size 0x20 --pad-header --align 4 --slot-size 0x65FE0 \
  "$app/BleOta.bin" "$signed_image"
```

The example boot trusts the public key paired with the repository's
development key. For a product, keep the signing key private and build
`DfuBoot` with its matching public key. Here `0x65FE0` is the nRF52840
slot 1 capacity after reserving its two 16-byte trailer units. Slot 0 limits
the application payload to 396 KiB.

## Rollback protection

A newer version number does not stop a signed older release from being
installed again when downgrade is allowed, and a release with a known flaw
stays signed. To retire it, give each release a security counter and raise it
in the release that fixes the flaw:

```sh
imgtool sign --key key.pem --version "$version" --security-counter 2 \
  --header-size 0x20 --pad-header --align 4 --slot-size 0x65FE0 \
  "$app/BleOta.bin" "$signed_image"
```

Once the device records counter 2, it refuses images with a lower counter,
even when version downgrades are allowed. The stock nRF52840 `DfuBoot`
records the counter during permanent installation. In the external-staging
trial configuration, the previous counter stays in force during the first
boot. After the application confirms and resets, stage 0 verifies the new
image and records its counter. A reset before confirmation restores the
previous signed release.

Releases signed without `--security-counter` have counter 0. Keep the same
value until a release needs to retire the earlier ones. The device keeps the
counter in its counter area when the layout has one, and otherwise in the
record of the running image. See [DFU architecture](architecture/dfu.md#security-counter).

### nRF52840/S140 provisioning and migration

The native boot and application share a 4 KiB counter page at
`0x8A000..0x8AFFF`. Slot 0 still starts at `0x27000` and now holds 396 KiB.
Slot 1, its trailer, the bond store, the record and the boot start at their
previous addresses. A fresh page holds 256 counter increases. Signing several
releases at the same counter consumes a single entry.

For first provisioning, start with the counter page erased. For migration,
check the installed payload length in its signed image and read the new
counter page before programming the new boot. Older layouts allowed 400 KiB.
Install a signed application of 396 KiB or less using the existing boot
before migrating any larger application. Complete any pending update first.
Previously used flash can contain bytes from an older, larger application
even when the current payload fits. Establish a blank counter page during the
one-time migration from the old layout, after checking it is outside the
installed payload. Preserve the page during all subsequent programming and
bootloader updates. A mass erase removes the recorded minimum.

Program the counter-aware boot and use a signed application with the intended
nonzero security counter. Stage 0 records that value when it first verifies
the installed image. An older signed application that fits slot 0 still uses
the same upload slot and trailer. Its upload protocol may accept a candidate
that the new stage 0 rejects at installation.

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
| An older signed image is uploaded | With downgrade disabled, upload completion and a later mark-by-hash request both check the version. Bytes can remain visible in slot 1 with `pending=False`. |
| Power fails during installation | The bootloader uses the pending image in slot 1 to retry the copy on restart. The nRF52840 DK completed the copy on cold boot after losing power during the counter 4 install. |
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


## nRF52840 counter and interrupted-update board checks

To exercise the stock permanent-install bootloader on a dedicated DK, connect
the J-Link debug USB port and run this from the repository root. The command
erases the DK, including UICR, bonds and the previous Nordic package profile.

```sh
python3 tests/nordic/dfu_counter_bench.py --erase-and-test
```

The runner builds the Release library, DfuBoot and BleOta in IOcomposer,
checks the boot key and images, then provisions the native layout with S140
7.2.0. SWD stages each signed candidate in slot 1. Stage 0 processes it after
reset. All candidates use version 1.0.0. The runner checks the installed
payload, signed record, consumed trailer and complete counter page after
each reset. It expects counter 1 to install, counter 2 to replace it, the
original counter 1 image to be refused, and a different counter 2 image to
install without consuming another counter entry. Use `--snr` to select
among multiple probes or `--prepare DIR` to generate the files offline.

On 2026-12-05 the nRF52840 DK passed all four permanent-install cases
with bench revision `cd0c523` and S140 7.2.0. The original counter 1
image installed on the first reset. When offered again after counter 2
had installed, stage 0 consumed the candidate and preserved the counter 2
payload and signed record. The peer image then replaced it at counter 2.
The counter page still contained exactly the two entries, 1 and 2.

| Signed image (version 1.0.0+0) | Security counter | SHA-256 reported by imgtool |
|---|---:|---|
| `one` | 1 | `b22efbc32a6b01b99b4e2cac1052f1b7cc4d37efe2337153c104bbb1ce324494` |
| `two` | 2 | `fd3b60ffabe0016d6d6297f87d292e26c75a12dfb5d1a206cb7037146c845e80` |
| `two-peer` | 2 | `b68fb2ea4f2ade08bccb660997bad60147986a4ea4973001ac4f0a8825f23334` |

Leave the DK running `two-peer` after the counter bench. Use the same
BleOta Release build on the Mac, enable Bluetooth, and disconnect any other
central from `IOsonataOTA`. Run:

```sh
python3 tests/nordic/dfu_counter_bench.py --ble-interrupt
```

The runner discovers the board and checks the active image hash against
`two-peer` before writing to slot 1. It uses a different signed image at
counter 2, disconnects after the DK acknowledges 4,352 bytes, then
reconnects to the same Bluetooth identifier. A pass requires the original
slot 0 hash, no bootable or pending slot 1, and an explicit refusal to mark
the partial image pending by hash. The test leaves the partial upload in
slot 1. A subsequent upload starts at offset 0. To select a specific DK,
pass its Bluetooth identifier after `--ble-interrupt`.

On 2026-12-05 the nRF52840 DK passed the interrupted BLE upload test at
bench revision `aadeb4d`. It acknowledged 4,352 of 51,000 bytes of candidate
`43d5db89168e4f4f8ce0b1715c35e990041e4543bf1b0c2f73a1a3cbcf9513dd`
before disconnect. After reconnect, slot 0 still reported the `two-peer`
hash listed above. The DK refused to mark the candidate pending by hash,
and a second state read confirmed slot 1 had no pending image.

### Cut power during a native nRF52840 install

Start with the same DK running `two-peer` at counter 2 and the same BleOta
Release build. Power the DK solely from the J-Link debug USB cable. Remove
the battery, native USB cable and external supplies or powered connections.
Close any debugger using the probe and enable Bluetooth on the Mac.

```sh
python3 tests/nordic/dfu_counter_bench.py --install-power-cut
```

The runner checks the installed counter and application record over SWD, then
restarts the application before scanning for its advertisement. On retry, it completes a pending copy whose counter was already committed.
If the next candidate is pending and its counter has yet to be committed,
the runner resumes the current application and arms the watchpoint for that install.
To select a known DK on macOS, pass its Bluetooth identifier after
`--install-power-cut`. On the first run the candidate has counter 3. On a retry
from counter 3 the candidate has counter 4. The runner uploads it over BLE, checks its complete
slot 1 contents over SWD and marks it pending. A hardware write watchpoint
stops stage 0 at the start of the second slot 0 page. Before prompting, the
runner verifies the copied first page, erased tail and install record,
pending trailer and newly committed counter entry.

Unplug the debug USB cable when the runner prints `Copy stopped`. Keep it
unplugged until the reconnect prompt. The runner waits for the cable without a
time limit. A halt alone leaves the power-cut test pending. After power returns, it checks
the active image hash over BLE before accessing the DK over SWD. It then
verifies the complete installed payload, signed record, done marker and
counter page. A successful run leaves the new image active at the tested counter.

On 2026-12-05 the nRF52840 DK passed the physical power-cut test at bench
revision `be9ae1d`. The DK started at counter 3. Stage 0 stopped with the
first 4,096 bytes of the new image verified, the tail erased and counter 4
committed. The debug USB cable was unplugged and reconnected at the prompts.
On cold boot, the application reported the expected active hash over BLE:
`c0d418dd0d7048f2de625d60363fbe325e5f1a12a5bd42e3ee5e0a143a453e48`.
SWD readback verified the complete payload, signed record, done marker and
counter entries 1 through 4.

### Interrupt direct USB recovery on the counter 4 DK

Use the DK left by the counter 4 install test and the same BleOta Release
build. Connect the J-Link debug USB cable and the DK's native USB data
cable. These must be the only power sources. From the repository root run:

```sh
python3 tests/nordic/dfu_counter_bench.py --usb-recovery-cut
```

After a DfuBoot or nRF52840 USB driver change, add `--refresh-boot` to the
same command. Once the bench has verified the counter 4 fixture, it clean-builds
the nRF52840 Release library and DfuBoot, then programs and verifies only the
stage 0 flash pages. This preserves UICR, the application, staging slot,
installation record and counter page.

You can pass the DK's Bluetooth identifier after the option for the final
active-image check. Leave both buttons released. The bench asks stage 0 for
recovery in one SWD session. It resets the DK, stops at the stage 0 reset
handler from the installed vector table, writes and verifies the reserved RAM
request word, then resumes. It waits up to 30 seconds for native USB CDC
(`1915:5300`). On timeout it samples the CPU and USB registers before
closing that same session. On macOS the bench also looks for the serial
callout under the USB device with that VID and PID in the I/O Registry.
To inspect the current connection without resetting or flashing the DK,
run `python3 tests/nordic/dfu_macos_usb.py`. It lists USB IDs and serial
callouts, plus the attached services for the recovery device. The USB tree
identifies each physical device. The service tree supplies its serial port.
If two recovery devices are present the error lists their USB locations.
The debug connection and the native USB connection use separate cables.
For a standalone test, hold BUTTON1, press and release RESET (SW5), then
release BUTTON1 after the recovery device appears. Run
`python3 tests/nordic/dfu_usb_probe.py` on the Mac to send the SMP
parameters request using only the native USB connection. It uses Python's
standard library and does not open a J-Link session, even on timeout.
For an SWD capture during a CDC timeout, run
`python3 tests/nordic/dfu_usb_probe.py --snr <J-Link serial number>`.
It prints each serial operation and sends a single read-only OS parameters
request. If the port check is still running after five seconds, the same
command samples the USB clock, frame counter, endpoint and CPU registers
through J-Link before stopping the worker. Use `--snapshot` after a timeout
to read the current DK state without opening the callout or resetting it.
The probe briefly halts a running core to read its PC and then resumes it.
If the callout is missing after moving the DK to another host, add
`--enter-recovery`. With both USB cables connected and the buttons released,
the probe can reset the selected DK and request recovery through J-Link.
It then runs the same read-only request. This needs no local firmware build.
To test a changed driver on this DK, pass `--refresh-boot` to the probe.
It checks the installed bootloader address, clean-builds the Release library
and DfuBoot, programs and verifies the stage 0 flash pages, then probes CDC.
The standalone probe does not require the BleOta application build.

The DK factory HEX sets both UICR PSELRESET words to P0.18 for physical
RESET (SW5). On an already provisioned DK, Nordic's `nrfjprog --pinresetenable`
can enable SW5 without repeating factory provisioning. The USB bench
writes 4,352 bytes directly to slot 0 and checks over SWD that its signed
record is erased and the counter page still holds entries 1 through 4.

Unplug **both cables** at the unplug prompt. Reconnect both at the next
prompt with BUTTON1 released. Stage 0 must enter USB recovery on its own.
The bench checks that slot 0 is unbootable and the counter survived. It
uploads a signed counter 3 image and requires the protocol's explicit
counter refusal. It then installs a different signed image of the same
version (`1.0.0`) at counter 4, verifies its payload and signed record over
SWD, resets the DK and checks the active hash over BLE. A successful run
ends with `USB recovery power cut PASS`.

On the nRF52840 PDK, Release build `661a0af5f` enumerated as native USB CDC
on macOS. The first two SMP reads (MCUmgr parameters and image state) timed
out. SWD then showed zero put/get counts in both CDC FIFOs and empty SMP
buffers. After the serial probe exited, a separate SWD read showed EP2 enabled in both directions with both
callbacks installed. Both EP2 DMA register sets were zero and EasyDMA
was idle. On a second Mac, SWD recovery entry and CDC enumeration succeeded.
The Mac accepted the 23-byte SMP parameters frame. While its port was open,
the last SETUP was CDC SET_LINE_CODING with a seven-byte data stage and the
EP2 DMA registers were still zero. The bench stopped before image upload.
A host regression reproduced the nRF52 driver arming the next EP0 OUT
packet before status on a completed control write. With the corrected driver,
the DK received all seven line-coding bytes into RAM (EP0 MAXCNT and AMOUNT
both 7). On two enumerations the Mac selected configuration 1, then recorded
a transaction error on bulk OUT (0x02) with zero bytes transferred. Control
endpoint timeouts followed, including SET_CONTROL_LINE_STATE. Neither EP2
direction showed a DMA transfer in the open-port capture. An SMP response
and the USB recovery power cut were not verified on this PDK. A subsequent
SWD snapshot
showed the frame counter advancing (885 to 911), EP2 OUT enabled and
unhalted, and USB IRQ 39 pending in thread mode. The CPU was halted when
sampled after debugger attachment. Its state during the earlier bulk
transfer is unknown.

On December 6, 2026, the maintainer reproduced the CDC loopback stall on
the PDK with both main and the DFU branch. Its FICR INFO.PART was
0x00052840 and INFO.VARIANT was 0x41414141 (AAAA, Engineering A).
Nordic [Anomaly 104](https://docs.nordicsemi.com/r/bundle/errata_nrf52840_enga/page/err/nrf52840/engineeringa/latest/anomaly_840_104.html)
documents missing EPDATA events and EPDATASTATUS updates on this revision.
Do not use this PDK to validate the IOsonata USB driver.

The experimental nRF52 EP0/EasyDMA changes made during the PDK
investigation were subsequently reverted. The Nordic controller source,
header and the two affected USB regression tests were restored exactly
to their contents before the DFU squash merge (main a8ae6330), preserving
the previously performance-tuned USB baseline. The restored driver
passed the seven Nordic USB host regression suites. On December 6, 2026,
the maintainer reran DfuBoot on IBK-NRF52840 with the restored driver.
The USB-only SMP probe passed, a normal signed version 1.3.0 upload
completed in about two seconds, and the read-only status check verified
the installed version, hash, bootable and confirmed states. After reset,
`IOsonataOTA` advertised successfully. Native USB DFU revalidation with
the restored driver passed. The earlier counter and interruption results
below were obtained before this restoration.

The BLYST840 passed CDC loopback on both branches. With DfuBoot running
on the BLYST840, using IDAP-Link for programming and native USB for CDC,
the maintainer ran the USB-only probe. The callout opened, accepted the
23-byte request, returned SMP sequence 0x31 with buf_size 512 and
buf_count 1, and closed normally. This verifies the USB recovery
communication path without a J-Link UART bridge. To read image state over
the same native USB link without third-party Python packages, run

```sh
python3 tests/nordic/dfu_usb_probe.py --image-state
```

The BLYST840 result does not yet validate an image installation or
recovery after loss of power. nRF Util device 2.3.6 detected IOsonata DFU
and checked the signed image, but rejected the first upload acknowledgement
because its SMP version 1 client expects an explicit success result.
The version 1 upload response now includes that result; version 2
response and signature verification behavior are unchanged. Hardware
installation using the legacy `device program` command remains unverified.

On December 6, 2026, the maintainer validated the normal signed-image USB
installation on a new IBK-NRF52840 through IDAP-Link provisioning of S140
and DfuBoot. nRF Util device 2.22.0 reported a missing SHA-256 hash for
an Intel HEX image that imgtool independently validated, including its
protected security-counter TLV. The dedicated `nrfutil mcu-manager`
command successfully uploaded the same signed image in binary format
in approximately two seconds. Image-list reported slot 0, version
1.0.0, bootable and confirmed, with hash
`67d94c0fbc11e0d85578f6d30b032dfd4ce64f43be94dc4cd947612d4100a620`.
The hash matches the signed release, which carried security counter 1.
After reset, nRF Connect displayed connectable `IOsonataOTA` advertising.
Normal native USB recovery and application startup therefore passed on
IBK-NRF52840. Using IDAP-Link, OpenOCD and GDB, the maintainer observed
`DfuSecCntStored()` return 1 before and after completely power-cycling
both the board and debug connection. The application advertised again
following that cold restart. A second successful native USB installation
of version 1.1.0 with security counter 2 reported slot 0 bootable and
confirmed, with hash
`9240f7022a29e86cd6a7cca0b309f2e229b9b0259ddb34fdfdcb8ee1cc6ab185`.
The stored counter advanced to 2, remained 2 after cold restart, and
`IOsonataOTA` advertised normally. Counter advancement and persistent
retention after completed installations passed.

The maintainer then installed version 1.2.0 over BLE using nRF Connect
Device Manager (Confirm Only mode). The application reported the new
version active and confirmed; the read-only USB status check verified
its signed hash
`aece8e7ae236d81e39bbf3f0574d85f626d83d798f1b1c399e600bf62e15d8bc`.

Following an independently conducted power-loss test of a version 1.3.0
update, DfuBoot enumerated automatically over native USB. Image-list
reported slot 0 unbootable and inactive. The read-only stored counter
measurement still returned 2. A subsequent complete signed version
1.3.0 installation passed the status check (bootable, confirmed, and
matching hash
`8cbb5b57756c3673c80a75522f6049e61f9e6f0a93bbee3054fc3d72ae285eb0`).
On reset the application again advertised as `IOsonataOTA`. The
IBK-NRF52840 hardware test therefore passed interruption recovery,
counter retention, and successful signed application restoration. This
is a single observed hardware interruption case, not exhaustive fault
coverage.

The nRF52840 Release bootloader also passed an emulated permanent install
with counter 2 interrupted at eight NVMC writes. These covered all four
words of the counter entry, a payload write, a verification record write
and the last two trailer writes. After each restart the bootloader reached
the SoftDevice entry with the expected payload in slot 0 and counter 2 in
flash. The emulator reports the interrupted address and fails if the
requested write is never reached.

USB recovery and BLE update have earlier board results. Record the boot
revision, signed hashes, counter values and actual observations for this
counter layout when running these checks.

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
