# ESP32C6 UartPrbsTxTestTaktOS

IOcomposer project for the existing shared TaktOS UART PRBS example on
ESP32-C6-DevKitC-1 N8.

The project compiles `exemples/uart/uart_prbs_tx_taktos.cpp` unchanged,
with the UART configuration in `src/board.h`. It follows the existing
Nordic TaktOS example layout and links the prebuilt IOsonata MCU and
TaktOS architecture libraries.

UART0 uses GPIO16 TX and GPIO17 RX through the USB-to-UART bridge,
1,000,000 baud, 8N1, interrupts enabled and DMA disabled. The native USB
Serial/JTAG connector is a different path.

## Build

Place `TaktOS` beside `IOsonata`. Build the matching archives first (Debug/Release for IOsonata,
Debug_imac/Release_imac for TaktOS):

- `IOsonata_ESP32C6`: `RISCV/Espressif/ESP32C/ESP32C6/lib/ioc`
- `TaktOS_RV32_INTMTX`: `TaktOS/RISCV/rv32/intmtx/ioc`

Import this example's `ioc` folder in IOcomposer and select the same
configuration. Leave the libraries unchecked in Project References.
The application uses `rv32imac_zicsr`, `ilp32`, the ordinary
MCU linker script and `nosys` in both configurations.

## Validation

With TaktOS `0fc6449` and IOsonata `f0361b5`, Debug and Release compile and
link in a command-line check using xPack RISC-V GCC 15.2.0. The check uses
production startup and UART objects from the MCU library project in a
separate archive and the RV32 kernel archive. It is not an IOcomposer
managed build or a hardware result.

The maintainer confirmed that the UART PRBS example works on ESP32-C6
hardware. This result supersedes the earlier assessment that the C6 example
was blocked. The shared application source remains unchanged. The maintainer confirmed successful operation again on 2026-12-07 after
the INTMTX/SYSTIMER architecture refactoring. Receiver statistics, duration
and build profile were not supplied.

## UART output

The shared example sends 16-byte PRBS buffers without a text banner.
Check the stream from the IOsonata root:

```sh
python3 Python/uartprbs_rx.py --port <serial-port> --baud 1000000
```

Use Release application and library builds for throughput measurements.
