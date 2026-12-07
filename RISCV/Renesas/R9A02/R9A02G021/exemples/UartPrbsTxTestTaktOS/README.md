# R9A02G021 UartPrbsTxTestTaktOS

IOcomposer project for the existing shared TaktOS UART PRBS example on
FPB-R9A02G021.

The project compiles `exemples/uart/uart_prbs_tx_taktos.cpp` unchanged,
with the UART configuration in `src/board.h`. It follows the existing
Nordic TaktOS example layout and links the prebuilt IOsonata MCU and
TaktOS architecture libraries.

SAU UART0 uses P302 TX and P303 RX through the on-board J-Link OB virtual
COM port, with R31/R33 fitted and E56 closed. The shared example selects
1,000,000 baud, 8N1, interrupts and DTC transmit. IOsonata supplies the
default 48 MHz HOCO clock configuration.

## Build

Place `TaktOS` beside `IOsonata`. Build the matching Debug or Release
archives first:

- `IOsonata_R9A02G021`: `RISCV/Renesas/R9A02/R9A02G021/lib/ioc`
- `TaktOS_RV32`: `TaktOS/RISCV/rv32/ioc`

Import this example's `ioc` folder in IOcomposer and select the same
configuration. Leave the libraries unchecked in Project References.
The application uses `rv32imac_zba_zbb_zbs_zicsr_zifencei`, `ilp32`, the ordinary
MCU linker script and `nosys` in both configurations.

## Validation status

With TaktOS `0fc6449` and IOsonata `f0361b5`, Debug and Release compile and
link in a command-line check using xPack RISC-V GCC 15.2.0. The check uses
production startup and UART objects from the MCU library project in a
separate archive and the RV32 kernel archive. It is not an IOcomposer
managed build or a hardware result.

R9A02 hardware validation is blocked: the maintainer reports that the
FPB-R9A02G021 board is no longer working. Debug and Release compile/link
checks passed; no R9A02 runtime result is available.

Local link inspection selects the standard CLINT defaults: software interrupt address `0x02000000`,
standard timer offsets and no ISR detection. Those defaults do not match
R9A02 and remain an unresolved concern for this build. The maintainer's
C6 UART hardware confirmation does not establish an R9A02 result.

## UART output

The shared example sends 16-byte PRBS buffers without a text banner.
For the board test, check the stream from the IOsonata root:

```sh
python3 Python/uartprbs_rx.py --port <serial-port> --baud 1000000
```

Use Release application and library builds for throughput measurements.
