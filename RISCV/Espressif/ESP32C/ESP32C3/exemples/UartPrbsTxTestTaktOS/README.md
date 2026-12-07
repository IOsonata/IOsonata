# ESP32C3 UartPrbsTxTestTaktOS

This IOcomposer project compiles the existing
`exemples/uart/uart_prbs_tx_taktos.cpp` unchanged. Its only local application
file is `src/board.h`, containing UART pins and settings for ESP32-C3-DevKitM-1.

## Build and run

Place `TaktOS` beside `IOsonata`. Build the precompiled libraries first:

| Application | IOsonata_ESP32C3 | TaktOS_RV32 |
| --- | --- | --- |
| Debug | `ESP32C3/lib/ioc/Debug` | `TaktOS/RISCV/rv32/ioc/Debug_imc` |
| Release | `ESP32C3/lib/ioc/Release` | `TaktOS/RISCV/rv32/ioc/Release_imc` |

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

The generic RV32 TaktOS library implements `TaktOSTickInit`. It selects the first high-frequency timer (TIMG0)
through the existing Timer interface, requests approximately 1000 counter
ticks per scheduler tick and accepts period rounding within one counter
tick. TIMG0 remains owned by the scheduler until reset; TIMG1 is available
for other uses. Initialization stops if the timer is already owned or the
requested period cannot be supplied.

The MCU library's `TaktRiscvIrqInit` maps FROM_CPU0 (source 50, register `0x600C0028`) to CPU input 3
at priority 1. Reserve that source and input whenever TaktOS is linked.
The vector jumps directly to the generic RV32 `MSIP_IRQHandler`. UART1
uses input 5, avoiding the scheduler input; UART0 remains on input 2.
Ordinary HAL interrupts remain non-nesting and use the existing dispatcher.
The hook selects TaktOS's existing MPP ISR detection for machine-mode tasks.

Tick priority 0 selects hardware priority 2. Values 1..31 map upward to
1..15, with values above 31 clamped. The processor/default clock selection
uses the timer driver's clock selection. Reference-clock selection is not
supported. IOsonata resolves the generic software-interrupt address before
launching the first thread, so the shared example needs no chip-specific
configuration. An explicit incompatible address stops initialization.

The HAL interrupt definition stays in the SystemInit object; the generic
TaktOS library requires it at link time. The same IOsonata archive works
without TaktOS: unused interrupt setup and its weak references are removed
by section garbage collection. Clean-build both archives after this change. The C3 linker script also
sets the SRAM1 write alias (0x3FC80000) for the startup IRAM copy while
keeping the vectors at executable address 0x40380000.

Hardware details follow the ESP32-C3 TRM v1.4, sections 1.4 (MPP/U-mode),
8.2 (interrupt sources) and register 16.13 (FROM_CPU0):
https://documentation.espressif.com/esp32-c3_technical_reference_manual_en.pdf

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
QEMU does not validate C3 peripheral routing. IOcomposer managed builds and
C3 hardware execution remain pending.
