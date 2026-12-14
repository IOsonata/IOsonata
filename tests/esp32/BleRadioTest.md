# ESP32-C3 and ESP32-C6 Bluetooth radio bring-up

`BleRadioTest` uses the normal IOsonata reset entry, UART and Eclipse managed
projects. It prints the Espressif controller and PHY versions, runs full RF calibration from
the chip-specific default table, and initializes the Bluetooth baseband.
Reset the board between runs. The reported result covers these calls only.
Advertising, scanning and connections require the controller worker as well.

## Install the radio files

From the IOsonata repository, run:

```sh
python3 Installer/install_esp32_ble.py
```

Add `--target esp32c3` or `--target esp32c6` for a single chip. This uses
Python's standard library. The installer places the pinned radio archives,
ROM symbol maps and upstream notices under `../external/esp32-ble`. It
checks every file against the SHA-256 manifest and reuses matching installed
files. Builds after installation work offline. The package can also be
copied from another machine. The compiler is the normal xPack RISC-V GCC.

## Run on a board

1. Build the matching `lib/ioc` project under
   `RISCV/Espressif/ESP32C/ESP32C3` or `ESP32C6`.
2. Import `exemples/BleRadioTest/ioc` from the same target and select the
   same Debug or Release configuration.
3. Program the direct-boot `BleRadioTest.bin` at flash offset zero using
   the same procedure as CoreClockTest. Open UART0 at **1000000 baud, 8N1**
   and reset. The C3 TX pin is GPIO21 and the C6 TX pin is GPIO16.

The expected last line is
`RF calibration and Bluetooth baseband initialization returned`. A nonzero
calibration result prints its value before returning. A reset or hang
after `Starting RF calibration` identifies an earlier bring-up failure.

## Packet interface

The C3 port uses the controller's VHCI callbacks. The C6 port transfers
command buffers and chained ACL buffers through the controller's own pools.
Both deliver received packets through the existing IOsonata H4 host.
The packet tests in `tests/bluetooth/host` use simulated controller callbacks.
