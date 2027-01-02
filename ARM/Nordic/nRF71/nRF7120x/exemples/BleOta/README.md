# nRF7120 DK signed updates over Bluetooth LE

BleOta advertises as `IOsonataOTA`. It receives a signed image over SMP and
writes it to slot 1 through NvmMcuIntrf under MPSL. On reset, DfuBoot checks
the signature, installs the image in slot 0 and starts the application.
DfuBoot also accepts a signed image over the DK UART.

## Build and sign

1. Import the [library](../../lib/ioc/), [DfuBoot](../DfuBoot/ioc/) and
   [BleOta](ioc/) into IOcomposer. Use the same configuration in all three.
   The default part is `NRF7120E_XXAA`. For nRF7120, change the symbol to
   `NRF7120_XXAA` in both C and C++ in all three projects.
2. Clean-build the library, DfuBoot and BleOta in that order. The commands
   below use Release. For Debug change the configuration directory.
3. Run these commands from the IOsonata root with the Arm toolchain on PATH.

The example uses the development key pair published in
[exemples/dfu](../../../../../../exemples/dfu/). For a product, sign with
your own private key and rebuild DfuBoot with the matching public key in
`dfu_boot_key.c`. See the [DFU guide](../../../../../../docs/architecture/dfu.md).

```sh
python3 -m pip install imgtool intelhex pyserial
app=ARM/Nordic/nRF71/nRF7120x/exemples/BleOta/ioc/Release
key=exemples/dfu/dfu_dev_key.pem
version=1.0.0
image="$app/BleOta-$version.signed.bin"
arm-none-eabi-objcopy -O binary "$app/BleOta.elf" "$app/BleOta.bin"
python3 Python/iodfu.py sign --key "$key" --version "$version" \
    --align 16 --slot-size 0x156FE0 "$app/BleOta.bin" "$image"
```

## First installation

Program `DfuBoot.hex` and the following `BleOta-init.hex` together, with
no erase between them. The generated file places the signed image in
slot 1 and marks it pending. Flashing the ordinary `BleOta.hex` alone
leaves the boot record missing.

```sh
python3 Python/dfu_prod_hex.py \
    --layout ARM/Nordic/nRF71/ldscript/gcc_nrf7120_xxaa_dfu_layout.ld \
    "$image" "$app/BleOta-init.hex"
```

Reset the board with button 1 released. Scan for `IOsonataOTA`. Check that
the active image reports version `1.0.0`.

## BLE update

Rebuild BleOta and sign version `1.0.1` in the same shell. Use the
`IOsonataOTA` identifier reported by [IODfu](../../../../../../docs/iodfu.md#ble-installation)
for the update.

```sh
version=1.0.1
image="$app/BleOta-$version.signed.bin"
arm-none-eabi-objcopy -O binary "$app/BleOta.elf" "$app/BleOta.bin"
python3 Python/iodfu.py sign --key "$key" --version "$version" \
    --align 16 --slot-size 0x156FE0 "$app/BleOta.bin" "$image"

python3 -m pip install --only-binary=cbor2 'smpclient[ble]'
python3 Python/iodfu.py list --transport ble
device='replace with the identifier for IOsonataOTA'
python3 Python/iodfu.py update --transport ble --device "$device" --key "$key" "$image"
```

Confirm the update. Check that IODfu reconnects after reset and verifies
the active version and hash. Power cycle and check version `1.0.1` again.

## UART recovery

Program DfuBoot if the board is blank. Hold button 1 (P4.00) during reset,
then release it. Close the terminal on the first DK virtual COM port.
UARTE20 uses P1.00 for TX and P1.01 for RX at 115200 baud, 8N1, without
flow control. Select the DK port and send the signed binary.

```sh
port=/dev/cu.usbmodem14201
python3 Python/dfu_wire.py --port "$port" --baud 115200 "$image"
```

After the transfer, check that the application advertises and reports the
installed version.

## MRAM layout

Both projects use the [same layout](../../../ldscript/gcc_nrf7120_xxaa_dfu_layout.ld).

| Area | First address | Last address | Size |
|---|---|---|---|
| DfuBoot | `0x00000000` | `0x0000FFFF` | 64 KiB |
| Image record | `0x00010000` | `0x00010FFF` | 4 KiB |
| Slot 0, running image | `0x00011000` | `0x00165FFF` | 1364 KiB |
| Slot 1, signed update | `0x00166000` | `0x002BCFFF` | 1372 KiB |
| NVM0 | `0x002BD000` | `0x002BFFFF` | 12 KiB |

The last 32 bytes of slot 1 hold two 16-byte state words. The maximum
signed image size is `0x156FE0` bytes. The application payload must fit
slot 0. The top 16 bytes of RAM0 at `0x2007FFF0` hold the recovery request
across reset.

The [register tests](../BleAdvertiser/#validation) cover SMP requests after
BLE reassembly, installation, restart, rejection of a damaged image,
preservation of NVM0 and UART recovery selection. BLE and UART transfers
on the DK remain pending.
