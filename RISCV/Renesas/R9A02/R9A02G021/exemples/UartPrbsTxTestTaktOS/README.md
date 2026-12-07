# R9A02G021 UartPrbsTxTestTaktOS

UART PRBS transmission from a TaktOS thread on FPB-R9A02G021.
SAU UART0 uses the on-board J-Link OB virtual COM port: P302 TX and P303 RX,
with R31/R33 fitted and E56 closed (board defaults). The shared example
selects 1,000,000 baud, 8N1, interrupts and DTC transmit. The existing
IOsonata library supplies the default 48 MHz HOCO clock configuration.

## Integration

The project links the shared `exemples/uart/uart_prbs_tx_taktos.cpp` source.
Thread storage uses `TAKTOS_THREAD_MEM_SIZE`; the usable stack is 1024 bytes,
including application and interrupt call depth.

`board.h` supplies `TAKTOS_APP_SOFTINT_ADDR` to the existing
`TaktOSCfg_t.SoftIntAddr` field. ARM examples leave it at zero. The local
`src/taktos_platform.cpp` defines the existing `TaktKernelHandlerAssign`
and `TaktOSTickInit` hooks, following the corresponding KVB integration.
It uses IOsonata's `TimerInit` and continuous trigger callback for the
1000 Hz scheduler tick. There is no additional startup or vector table.

IOsonata keeps reset, clocks, vectors, device interrupt routing and timer
hardware. The TaktOS RV32 archive supplies the complete `MSIP_IRQHandler`
context-switch entry. Other interrupts keep their IOsonata handlers.

## Build

Place `TaktOS` beside `IOsonata`. Use TaktOS main at `0fc6449` or newer and
IOsonata containing the C6 software-interrupt vector update (`f0361b5`).
Build the matching Debug or Release archives first:

- `IOsonata_R9A02G021`: `RISCV/Renesas/R9A02/R9A02G021/lib/ioc`
- `TaktOS_RV32`: `TaktOS/RISCV/rv32/ioc`

Import this example's `ioc` folder in IOcomposer and build the same
configuration. The application links those archives; it does not compile
the HAL or kernel sources. Leave the libraries unchecked in Project References.

The application selects `rv32imac_zba_zbb_zbs_zicsr_zifencei`, `ilp32`
and the ordinary R9A02G021 linker script. Both configurations run without
semihosting. The generic TaktOS archive remains `rv32imac_zicsr`.

The software interrupt uses `R9A02_IMT->MSIP`, with trigger 0 and clear 1.
CLIC level 1 is reserved for deferred switching; the tick and kernel-aware
peripheral handlers must use levels above 1. The integration selects the
MIL ISR test and uses the first high-frequency Timer device (TAU channel 0).

## Run and validation

Flash the image, then run from the IOsonata root:

```sh
python3 Python/uartprbs_rx.py --port <serial-port> --baud 1000000
```

The example sends 16-byte PRBS buffers without a text banner. Record the
byte-integrity result and sustained receive rate. Use Release for throughput
comparisons, including Release libraries. Do not compare DMA and non-DMA
results as though they used the same configuration.

Debug and Release, with both C and C++ UART API selections, were
cross-compiled and linked using xPack RISC-V GCC
15.2.0 and the production startup, UART and Timer source selected from the
IOsonata library project. Linked symbols confirm the application tick hooks,
TaktOS software-interrupt entry and IOsonata reset/device handlers. This was
a command-line link check, not an IOcomposer managed build or hardware run.
R9A02 TaktOS scheduling and nested CLIC operation still need hardware
validation. A successful link does not establish either result.
