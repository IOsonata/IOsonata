# RP235xB Hazard3 UART PRBS with TaktOS

Import `ioc/` into IOcomposer. It compiles the unchanged shared
`exemples/uart/uart_prbs_tx_taktos.cpp`; only `src/board.h` supplies board data.

Keep IOsonata, TaktOS and external as sibling directories. Build these
precompiled libraries before the application, matching its profile:

| Library project | Debug | Release |
|---|---|---|
| `RISCV/RPI/RP23/RP235xB/lib/ioc` | `Debug` | `Release` |
| `TaktOS/RISCV/rv32/clint/ioc` | `Debug_imac` | `Release_imac` |

The application links `IOsonata_RP235xB_RISCV` and `TaktOS_RV32_CLINT`.
IOsonata owns reset, clocks, vectors and peripheral interrupts. Its weak
MSIP and MTIP vector entries resolve to separate kernel switch and tick handlers.
The 1 kHz kernel tick uses the SIO machine timer at 1 MHz, independent of
CPU clock division. TIMER0 and TIMER1 remain available to the HAL.

The managed post-build step uses IOcomposer's `Tools/bin/picotool` to produce
an RP2350 RISC-V UF2. Use a 12 MHz board and the linker script matching its flash. Connect GP0 TX to
the receiver's RX and connect ground. UART0 uses 1,000,000 baud, 8-N-1,
interrupts and DMA, and the shared example's 16-byte PRBS buffer mode.
Use Release libraries and application for throughput measurements.

This integration runs on Hazard3 core 0 only, with non-nesting peripheral
handlers. It has no SMP support.
No RP235xB board run has been recorded.
