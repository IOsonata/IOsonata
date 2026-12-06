# ESP32-C6 UartPrbsTxTestTaktOS

The UartPrbsTxTest example with the transmit loop in a TaktOS thread.
ESP32-C6-DevKitC-1 N8, UART0 through the board USB-to-UART bridge:
GPIO16 TX, GPIO17 RX, 1,000,000 baud, 8N1, interrupts enabled, DMA disabled.
Use the bridge USB connector; native USB Serial/JTAG is not this UART path.

The managed project links the shared `exemples/uart/uart_prbs_tx_taktos.cpp`
example, unchanged. Only pin assignments and UART options are in
`src/board.h`.

## TaktOS on this chip

TaktOS is expected next to IOsonata, in a folder named `TaktOS`.

The project also links two files of the TaktOS ESP32-C6 glue,
`TaktOS/KVB/Targets/ESP32C6/src/takt_esp32c6.cpp` and
`takt_esp32c6_vectors.S`. The glue installs a trap vector table whose entries
3 (machine software interrupt) and 7 (machine timer) go to the kernel, every
other entry still goes to the IOsonata handler, and it gives the kernel the
addresses of the core-local timer and software interrupt registers.

The shared example makes no chip-specific call. `TaktOSInit()` runs the glue
through `TaktHalChipInit()` and takes the software-interrupt address from
it, so `TaktOSCfg_t` only carries the clock.

## Build

Import `ioc` in IOcomposer. Build these first, in the same configuration
(Debug or Release) as the example:

- `IOsonata_ESP32C6`: `RISCV/Espressif/ESP32C/ESP32C6/lib/ioc`
- `TaktOS_RV32`: `TaktOS/RISCV/rv32/ioc`

The project selects `rv32imc_zicsr`, `ilp32`, and the C6 linker script. The
TaktOS library is built as rv32imac; the chip has the A extension and the
objects link together.

## Run

Run `python3 Python/uartprbs_rx.py --port <bridge-port> --baud 1000000`.
The shared example sends 16-byte buffers.

## Status

The project compiles and links with the command-line equivalent of the
Eclipse settings. TaktOS itself is validated on this board with the KVB suite
(`TaktOS/KVB/Targets/ESP32C6`). This example has not yet been run on the
board.
