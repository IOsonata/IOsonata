# IODfu host utility

IODfu performs an ordinary signed firmware installation on a selected device.
The end user selects a device and a signed release, confirms once, and waits
for installation and verification. The CLI and future graphical application
share the functions in `Python/iodfu_host.py`.

## Sign a release (developer only)

Use the configured product signing key, image layout size and version.
For the nRF52840 BleOta example:

```sh
python3 Python/iodfu.py sign --key exemples/dfu/dfu_dev_key.pem \
  --version 1.9.0 --slot-size 0x65FE0 BleOta.hex BleOta-1.9.0.signed.bin
```

IODfu signs the complete version using imgtool and verifies the signed
output. It does not add a separate counter field.
The optional build number is accepted as `major.minor.revision+build`.
Use the matching version-based DfuBoot and application; see the
[firmware update guide](dfu-user-guide.md#rollback-protection).

## Initial USB support

The first implementation uses the Nordic `nrfutil mcu-manager` program for
the already validated SMP USB CDC recovery path and MCUboot `imgtool` for
local signature verification. There is no Zephyr SDK or smpmgr dependency.
The embedded DFU implementation and signed-image format are unchanged.

Use the existing IOsonata Python environment with imgtool installed and
the nRF Util `device` and `mcu-manager` commands available in PATH.

The product supplies its trusted verification public key once; end users
should not select a signing key or security counter. For a development board,
the repository's development key may be used only with the development boot
configuration.

```sh
export IODFU_VERIFY_KEY=/path/to/product-public-key.pem
python3 Python/iodfu.py list
python3 Python/iodfu.py update /path/to/signed-release.bin
```

If exactly one compatible IOsonata DFU device is connected, it is selected
automatically. For multiple devices use `list` and select a single port
with `--port`. A compatible device must enumerate as IOsonata DFU and
advertise the mcuBoot trait in nRF Util. The board must be in its normal
USB recovery mode.

The utility verifies the local signature, asks for confirmation, installs
the selected BIN, compares the installed version and SHA-256 digest and
checks that the device reports the image bootable and confirmed. It requests
an ordinary restart only if those checks pass. Application startup is not
independently measured by this USB-only implementation.

## USB hardware validation

The maintainer ran IODfu on IBK-NRF52840 with signed BleOta 1.3.0.
Automatic USB selection, local signature verification, upload (2 seconds),
installed image verification and restart request passed. The maintainer
confirmed that the application advertised as IOsonataOTA after restart.

## Native BLE discovery

With BleOta advertising and any phone disconnected, use:

```sh
python3 -m pip install bleak
python3 Python/iodfu.py list --transport ble
```

Bleak uses the operating system's Bluetooth interface without a second
radio or a Zephyr SDK. The discovery command lists IOsonataOTA advertising
candidates and their operating-system identifiers. The name is not proof of
device identity or firmware compatibility. On macOS the identifier is a
CoreBluetooth UUID rather than a Bluetooth MAC address. Grant Bluetooth
access if macOS prompts for it. No GATT connection or firmware update is
performed by discovery. USB operation does not require Bleak.

The maintainer's iMac detected IOsonataOTA using native BLE discovery
on the IBK-NRF52840.

## BLE installation

Install only the BLE extra of the Python SMP client:

```sh
python3 -m pip install --only-binary=cbor2 'smpclient[ble]'
python3 Python/iodfu.py update --transport ble /path/to/signed-release.bin
```

Do not install the all or HCI firmware extras: they are not needed. With
more than one IOsonataOTA candidate, select the identifier using
`--device` from the list command. The same trusted product key and
confirmation prompt are used as with USB. The selected device must be
running the compatible BleOta application. The utility displays the upload progress and elapsed time, installs the signed
release via the existing SMP client, verifies the staged image, marks it
for installation and requests restart. It then reconnects to the selected
device and checks the running version, hash and image state. A restart
request alone is not reported as successful installation.

## BLE hardware validation

The maintainer ran IODfu on the IBK-NRF52840 from an Intel iMac using
smpclient 7.3.0, smp 4.2.0 and bleak 3.0.2. Native BLE discovery, automatic
selection, signature verification, upload of signed BleOta 1.4.0 (100%),
staged image verification, restart, reconnection and verification of the
running image passed. No USB recovery, external BLE adapter or Zephyr
component was needed for this update.

## Complete-version hardware validation

On 2026-12-07 the maintainer installed signed BleOta 1.9.2 through USB,
then 1.9.2+1 through native BLE on IBK-NRF52840. Both updates verified and
restarted successfully. BLE reconnected and verified the running build.
Read-only GDB flash inspection confirmed the full 1.9.2+1 version persisted.
The signing command used only the release version, without a separately
assigned security value.

## Desktop application

The Tkinter desktop application uses the same verified-release and
installation functions as the CLI. The trusted product verification key
must be configured before starting the application:

```sh
python3 Python/iodfu_gui.py --key /path/to/product-public-key.pem
```

Select USB or Bluetooth, select the device, browse for a signed BIN file
and click Update Firmware. Confirm the displayed device and verified
version. Wait for the completion status before disconnecting the device.
Both transports display upload percentage from their respective clients.
USB uses nRF Util's streaming JSON progress messages; if unavailable,
the activity indicator remains until upload completes. Both use the existing image
verification and restart checks. The GUI requires Python with Tkinter
support. No additional embedded firmware is needed.

## Design state

`DfuTransport` describes the host operations used by `Update`. The
`SmpUsbTransport` implementation uses the validated external client; future
transports can be added without changing the CLI update sequence. Firmware
signature verification on the target remains authoritative. The signed
image format does not in itself identify all compatible hardware, so a
product must supply its own trusted key and appropriate release.

USB and native BLE discovery and signed installation are hardware validated
on IBK-NRF52840. IOsonata wire-protocol integration, standalone transport
implementations are pending. The desktop application is implemented and
has been hardware validated on IBK-NRF52840: the maintainer confirmed
BLE OTA and USB installation (version 1.8.0, bootable and confirmed).
On 2026-12-07 the maintainer confirmed a successful USB installation and
live percentage display on the integrated complete-version GUI. The BLE
desktop update was validated earlier; the shared BLE complete-version
installation was separately hardware validated through the CLI.

Host-only tests use simulated command results:

```sh
python3 -m unittest discover -s tests/dfu -p test_iodfu_host.py -v
```
