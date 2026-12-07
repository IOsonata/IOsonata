# IODfu host utility

IODfu performs an ordinary signed firmware installation on a selected device.
The end user selects a device and a signed release, confirms once, and waits
for installation and verification. The CLI and future graphical application
share the functions in `Python/iodfu_host.py`.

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

## Design state

`DfuTransport` describes the host operations used by `Update`. The
`SmpUsbTransport` implementation uses the validated external client; future
transports can be added without changing the CLI update sequence. Firmware
signature verification on the target remains authoritative. The signed
image format does not in itself identify all compatible hardware, so a
product must supply its own trusted key and appropriate release.

The current version is a USB-only command line implementation. BLE,
IOsonata wire-protocol integration, standalone transport implementations
and the graphical application are pending. This initial host utility has
not yet been run on hardware; the underlying nRF Util USB procedure has.

Host-only tests use simulated command results:

```sh
python3 -m unittest discover -s tests/dfu -p test_iodfu_host.py -v
```
