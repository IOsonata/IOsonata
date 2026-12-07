# RV32 target data

IOsonata supplies MCU-specific configuration for the RISC-V architecture
libraries without depending on a scheduler. The target system source
exports register addresses, clock frequency and any target-specific
interrupt mapping or polarity data. It initializes target clocks and
vectors as usual. Architecture libraries own interrupt controller and
scheduler timer programming.

| MCU | Target data source | Architecture |
| --- | --- | --- |
| ESP32-C3 | [system_esp32c3.c](Espressif/ESP32C/ESP32C3/lib/src/system_esp32c3.c) | INTMTX / SYSTIMER |
| ESP32-C6 | [system_esp32c6.c](Espressif/ESP32C/ESP32C6/lib/src/system_esp32c6.c) | INTMTX / SYSTIMER |
| R9A02G021 | [system_r9a02.c](Renesas/R9A02/R9A02G021/lib/src/system_r9a02.c) | CLIC / MTIMER |

The data contract is described in the [TaktOS repository](https://github.com/IOsonata/TaktOS),
`RISCV/rv32/include/port_rv32_target.h`. These are plain C scalar symbols;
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

## Managed project selection

| MCU | IOsonata library | TaktOS project | TaktOS Debug / Release |
| --- | --- | --- | --- |
| ESP32-C3 | IOsonata_ESP32C3 | TaktOS/RISCV/rv32/intmtx/ioc | Debug_imc / Release_imc |
| ESP32-C6 | IOsonata_ESP32C6 | TaktOS/RISCV/rv32/intmtx/ioc | Debug_imac / Release_imac |
| R9A02G021 | IOsonata_R9A02G021 | TaktOS/RISCV/rv32/clic/ioc | Debug_imac / Release_imac |

In wizard schema version 1, the optional `taktos_arch` string names the
MCU's interrupt controller. IOcomposer wizard bundles from version 0.1.9 use
that field and the application ISA in `cpu` to select the prebuilt TaktOS
library. Leave the field absent on RV32 targets without a validated port.

The IOsonata MCU libraries and applications keep Debug/Release. Only the
TaktOS RV32 architecture libraries have ISA-suffixed configurations.
The selected TaktOS architecture and IOsonata MCU library are linked
at the final application link. TaktOS requires target data at link time
rather than silently selecting default peripheral addresses.

Import the matching project from the sibling TaktOS checkout with
IOcomposer. The original TaktOS_RV32 project has been replaced by the
three architecture projects (CLINT, CLIC and INTMTX). Installer library
builders v2.4.3 discover the nested projects on macOS, Linux and Windows
and require all eight ISA/ABI and build-profile archives per architecture.

### ISA and ABI selection

The three architecture projects use the same configurations:

| Debug | Release | ISA | ABI |
| --- | --- | --- | --- |
| Debug_imc | Release_imc | rv32imc_zicsr | ilp32 |
| Debug_imac | Release_imac | rv32imac_zicsr | ilp32 |
| Debug_imafc | Release_imafc | rv32imafc_zicsr | ilp32f |
| Debug_imafdc | Release_imafdc | rv32imafdc_zicsr | ilp32d |

Use the F/D configurations only on hardware with the corresponding
extension and FPU initialization during startup. The current three MCU
ports use integer ISA and software floating-point. The F/D entries are
TaktOS architecture build variants, not additional IOsonata-supported
MCU targets.

## Verification status

The compile/link results are command-line cross-build checks using the
managed source lists and production core HAL objects, not complete
IOcomposer managed-builder runs or physical hardware tests.

| Check | Status |
| --- | --- |
| C3, C6, R9A02 architecture KVB Debug/Release compile and link | PASS |
| C3, C6, R9A02 TaktOS UART PRBS Release compile and link | PASS |
| Standalone IOsonata MCU library link without TaktOS | PASS, all three |
| All 24 TaktOS architecture configurations | Compile PASS |
| Managed project configuration and archive references | 24 configurations, 50 references PASS |
| QEMU CLINT IMC and IMAC | 6,077 checks each, zero failures |
| QEMU CLINT IMAFC and IMAFDC | 6,146 checks each, zero failures |
| ESP32-C3 new INTMTX/SYSTIMER Release hardware KVB | PASS, 12/12 (2026-12-07) |
| ESP32-C3 UART PRBS TX with TaktOS hardware | Operational (maintainer report, 2026-12-07; receiver statistics not supplied) |
| ESP32-C6 new INTMTX/SYSTIMER Release hardware KVB | PASS, 12/12 (2026-12-07) |
| ESP32-C6 UART PRBS TX with TaktOS hardware | Operational (maintainer report, 2026-12-07; receiver statistics not supplied) |
| R9A02 CLIC/MTIMER hardware KVB | Deferred: defective board |
| Hardware FPU validation | Pending |

The previous C6 KVB 12/12 board result used the old TIMG0 integration.
The new C6 Release KVB run validates the SYSTIMER integration separately.
The earlier MCU peripheral hardware results are unchanged.

### Hardware test examples

- [C3 UART PRBS with TaktOS](Espressif/ESP32C/ESP32C3/exemples/UartPrbsTxTestTaktOS/README.md)
- [C6 UART PRBS with TaktOS](Espressif/ESP32C/ESP32C6/exemples/UartPrbsTxTestTaktOS/README.md)
- [R9A02 UART PRBS with TaktOS](Renesas/R9A02/R9A02G021/exemples/UartPrbsTxTestTaktOS/README.md)
