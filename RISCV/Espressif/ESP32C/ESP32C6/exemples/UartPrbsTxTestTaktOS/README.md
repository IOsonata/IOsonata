# ESP32-C6 UartPrbsTxTestTaktOS

UART PRBS transmission from a TaktOS thread on ESP32-C6-DevKitC-1 N8.
UART0 uses the board USB-to-UART bridge: GPIO16 TX and GPIO17 RX,
1,000,000 baud, 8N1, interrupts enabled, DMA disabled. Use the bridge USB
connector; the native USB Serial/JTAG connector is a different path.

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

- `IOsonata_ESP32C6`: `RISCV/Espressif/ESP32C/ESP32C6/lib/ioc`
- `TaktOS_RV32`: `TaktOS/RISCV/rv32/ioc`

Import this example's `ioc` folder in IOcomposer and build the same
configuration. The application links those archives; it does not compile
the HAL or kernel sources. Leave the libraries unchecked in Project References.

The application selects `rv32imac_zicsr`, `ilp32` and the ordinary C6
linker script. The software interrupt uses the C6 machine-software register.
The tick uses the first high-frequency Timer device (TIMG0). C6 handlers
run without nesting; the integration selects the MPP ISR test.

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
The C6 KVB port has separate 12/12 hardware results; this UART example
still needs its own board run.
