# RV32 target data

IOsonata supplies MCU-specific configuration for the RISC-V architecture
libraries without depending on a scheduler. The target system source
exports register addresses, clock frequency and any target-specific
interrupt mapping or polarity data. It initializes target clocks and
vectors as usual. Architecture libraries own interrupt controller and
scheduler timer programming.

| MCU | Target data source | Architecture |
| --- | --- | --- |
| ESP32-C3 | ESP32C3/lib/src/system_esp32c3.c | INTMTX / SYSTIMER |
| ESP32-C6 | ESP32C6/lib/src/system_esp32c6.c | INTMTX / SYSTIMER |
| R9A02G021 | R9A02G021/lib/src/system_r9a02.c | CLIC / MTIMER |

The data contract is described in the TaktOS repository,
RISCV/rv32/include/port_rv32_target.h. These are plain C scalar symbols;
IOsonata does not include TaktOS headers, call TaktOS or link TaktOS.
The HAL's startup vector defaults remain usable in bare-metal builds.
When the application links an architecture library, its strong handlers
replace the architecture vector defaults.

The INTMTX ports reserve CPU inputs 3 and 9 when a scheduler is running;
both TIMG channels remain available to IOsonata. The CLIC port uses
MTIMER in ICLK mode while the scheduler is running; IOsonata TimerInit
refuses to allocate that active hardware timer. The TAU channels remain
available. Keep ICLK fixed during scheduler operation.

The three MCU libraries link without a scheduler. Their application
projects link the matching architecture library; no target-specific
scheduler setup is compiled in the application.
