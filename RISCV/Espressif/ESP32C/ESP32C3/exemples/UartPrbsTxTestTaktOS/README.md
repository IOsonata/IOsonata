# ESP32C3 UartPrbsTxTestTaktOS

This IOcomposer project compiles the existing
`exemples/uart/uart_prbs_tx_taktos.cpp` unchanged. Its only local application
file is `src/board.h`, containing UART pins and settings for ESP32-C3-DevKitM-1.

## Build and run

Place `TaktOS` beside `IOsonata`. Build the precompiled libraries first:

| Application | IOsonata_ESP32C3 | TaktOS_RV32_INTMTX |
| --- | --- | --- |
| Debug | `ESP32C3/lib/ioc/Debug` | `TaktOS/RISCV/rv32/intmtx/ioc/Debug_imc` |
| Release | `ESP32C3/lib/ioc/Release` | `TaktOS/RISCV/rv32/intmtx/ioc/Release_imc` |

Import this example's `ioc` folder in IOcomposer. Leave the libraries
unchecked in Project References. All three builds use `rv32imc_zicsr` and
`ilp32`; do not link the IMAC archive on C3. The project uses the existing
C3 linker script, ResetEntry and ordinary flat Direct Boot binary, exactly
as the bare-metal C3 example does. It adds no startup or linker script.

UART0 uses GPIO21 TX and GPIO20 RX through the USB-to-UART bridge, at
1,000,000 baud, 8N1, with interrupts enabled and DMA disabled. The shared
example transmits PRBS bytes without a text banner. From the IOsonata root:

```sh
python3 Python/uartprbs_rx.py --port <serial-port> --baud 1000000
```

## Scheduler integration

The INTMTX architecture library implements the scheduler tick directly
using SYSTIMER COMP0 and interrupt input 9. The MCU library supplies only
the hardware target data and clock initialization. FROM_CPU0 (source 50)
is routed by TaktOS to input 3 for deferred context switching. TIMG0 and
TIMG1 remain available to IOsonata drivers. The SRAM1 instruction alias
is 0x40380000; startup writes through the data alias at 0x3FC80000.
No application code or HAL Timer integration is needed.

## Validation

Before this refactoring, command-line builds with xPack RISC-V GCC 15.2.0 compile the production
startup, timer and UART dependencies from the MCU library project into a
separate archive, then link the unchanged example. Debug and Release pass.
The same archive links the unchanged bare-metal UART source with no TaktOS
symbols retained. Linked vector checks confirm slot 3 reaches the generic
context entry with TaktOS and the HAL dispatcher without it. Direct Boot
magic is present in both TaktOS binaries.

The generic RV32 QEMU regression on IMC passes 6,077 checks with zero
failures in normal and inline builds, with the A extension disabled.
QEMU does not validate C3 peripheral routing. The maintainer confirmed
successful C3 UART PRBS TX operation with TaktOS on 2026-12-07 after
the INTMTX/SYSTIMER refactoring. The PRBS receiver statistics, duration
and build profile were not supplied.
