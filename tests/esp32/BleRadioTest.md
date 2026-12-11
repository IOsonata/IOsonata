# ESP32-C3 and ESP32-C6 Bluetooth radio bring-up

`BleRadioTest` uses the normal IOsonata reset entry, UART and Eclipse managed
projects. It prints the Espressif controller and PHY versions, runs full RF calibration from
the chip-specific default table, and initializes the Bluetooth baseband.
It then runs a separate interrupt and worker test on the same boot. Reset the
board between runs.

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

A successful run ends with

```text
RF calibration and Bluetooth baseband initialization returned
Controller worker IRQ: PASS (3 wakes)
```

A calibration failure prints the return code and stops before the worker
test. The worker test routes the chip's FROM_CPU3 software interrupt through
the interrupt matrix. Each interrupt sends one C3 OSI queue message or posts
one C6 NPL event. The worker checks the message or event and its own stack
state after each wake. The test allows 100 ms for each wake and reports
`Controller worker IRQ: FAIL` on failure. The interrupt source is released
when the test finishes.

## Bare-metal worker

The controller task has one statically allocated 4096-byte RV32 stack.
The interrupt handler runs immediately on the interrupted stack. IOsonata
resumes the worker in foreground context from `AppRun` or during an HCI
wait. Custom foreground loops can call `Esp32BtWorkerPoll()` with interrupts
enabled. An indefinite queue wait permits the normal idle instruction. A
timed wait keeps the main loop awake until SYSTIMER reaches the deadline.
The port leaves the timer comparators available to the application.

The regression test executes the context switch on RV32 and calls the
callback registration routines from the installed radio archives. It models
the privileged interrupt registers and SYSTIMER. With xPack RISC-V GCC and
QEMU user mode on PATH, run

```sh
python3 tests/esp32/run_ble_worker.py
```

The board test uses a diagnostic worker. Starting the vendor link layer
and receiving an HCI Reset Command Complete from silicon are the next
bring-up steps.

## Packet interface

The C3 port uses the controller's VHCI callbacks. The C6 port transfers
command buffers and chained ACL buffers through the controller's own pools.
Both deliver received packets through the existing IOsonata H4 host.
The packet tests in `tests/bluetooth/host` use simulated controller callbacks.
