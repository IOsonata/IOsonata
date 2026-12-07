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

Place `TaktOS` beside `IOsonata`. Build the matching Debug or Release
archives first:

- `IOsonata_ESP32C6`: `RISCV/Espressif/ESP32C/ESP32C6/lib/ioc`
- `TaktOS_RV32`: `TaktOS/RISCV/rv32/ioc`

Import this example's `ioc` folder in IOcomposer and select the same
configuration. Leave the libraries unchecked in Project References.
The application uses `rv32imac_zicsr`, `ilp32`, the ordinary
MCU linker script and `nosys` in both configurations.

## Current RV32 limitation

With TaktOS `0fc6449` and IOsonata `f0361b5`, Debug and Release compile and
link in a command-line check using xPack RISC-V GCC 15.2.0. The check uses
production startup and UART objects from the MCU library project in a
separate archive and the RV32 kernel archive. It is not an IOcomposer
managed build or a hardware result.

The linked kernel still selects its standard CLINT defaults: software
interrupt address `0x02000000`, standard timer offsets and no ISR detection.
Those defaults do not match this MCU. The reusable RV32 port must support
the unchanged application before this project can be considered runnable.
The C6 KVB result uses benchmark-specific initialization and does not
establish that support.

## UART output

The shared example sends 16-byte PRBS buffers without a text banner.
Once the RV32 port supports it, check the stream from the IOsonata root:

```sh
python3 Python/uartprbs_rx.py --port <serial-port> --baud 1000000
```

Use Release application and library builds for throughput measurements.
