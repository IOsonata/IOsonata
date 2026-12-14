# RP235x Hazard3

Import the matching `lib/ioc` and `exemples/<name>/ioc` projects into IOcomposer.

| Target | Parts | Library |
|---|---|---|
| [RP235xA](RP23/RP235xA/) | RP2350A (Pico 2), RP2354A | `IOsonata_RP235xA_RISCV` |
| [RP235xB](RP23/RP235xB/) | RP2350B, RP2354B | `IOsonata_RP235xB_RISCV` |

The shared [NvmDemo test and flash layout](../../ARM/RPI/README.md#flash-storage)
apply to Hazard3 as well. Use the Release library with `Release_RP2354`
for the 2 MiB RP2354A/B or `Release` (UART) or `Release_USB` (native USB CDC)
for the 4 MiB Pico 2. The test erases NVM1 once per run.
[Pico 2 hardware results](../../ARM/RPI/README.md#pico-2-nvm-hardware-results)
confirm that Hazard3 read all 128 bytes after a power cycle before erasing NVM1.

For record storage on Pico 2, build the RP235xA library and
[NvmRecordDemo](RP23/RP235xA/exemples/NvmRecordDemo/ioc/) in `Release`. The
[NvmRecord test](../../docs/nvm-user-guide.md#nvmrecord-hardware-test) uses USB CDC
and replaces the raw NvmDemo pattern in NVM1. The
[Pico 2 NvmRecord results](../../ARM/RPI/README.md#pico-2-nvmrecord-hardware-results)
cover reading Arm records and retaining records written by Hazard3.

The [package pin numbering and wiring](../../ARM/RPI/README.md#rp23-targets)
are shared with Arm. Use the [RISC-V linker scripts](RP23/ldscript/).
The examples default to `gcc_rp2350_riscv.ld` for 4 MiB external flash.
Select `gcc_rp2354_riscv.ld` in the application linker settings for the
2 MiB in-package flash on RP2354A/B. Both use 520 KiB SRAM.

Build both projects in the same configuration for Debug or Release. The
projects use xPack riscv-none-elf-gcc and the RP2350 register headers from
pico-sdk in the sibling external/pico-sdk directory.

Core 0 runs RV32IMAC machine-mode code at 150 MHz or 75 MHz. The machine
external interrupt handler dispatches GPIO, timer, UART and USB interrupts.
Short delays read mcycle and use the current CPU frequency. TIMER0 provides
four 1 MHz alarms (devices 0 through 3). TIMER1 provides four 4 MHz alarms
(devices 4 through 7). Both use the 12 MHz crystal reference. Light sleep
uses WFI with timer or GPIO wake. System OFF is unsupported. Both UART examples use the shared RP2 interrupt and DMA driver. UART0 and UART1 share TIMER0 compares 2 and 3 with application triggers to check for the final stop bit after TX. All eight timer devices remain available. Select the function for each TX and RX pad in the pin map. For example, UART0 uses function 2 on GP0/GP1 or function 11 on GP2/GP3. On B, GP32/GP33 use port 1 pins 0/1 for UART0 function 2.

The post-build step uses `Tools/bin/picotool` under the configured IOcomposer home. Each example writes
`<project>.uf2` beside its ELF and BIN in Debug and Release.

Copy the UF2 to the Pico 2 BOOTSEL drive. The image identifies the RISC-V
CPU and supplies the reset entry point and stack pointer. Use UART0 at
1,000,000 baud, 8-N-1, GP0 to adapter RX, GP1 to adapter TX and common
ground. For CorePowerTest, momentarily ground GP15 at each button prompt.

For logs over the Pico 2 USB connector, build IOsonata_RP235xA_RISCV in Release
and TimerTest in `Release_USB`. Flash its UF2 and open the CDC serial port.
The shared [USB test instructions](../../ARM/RPI/README.md#usb-cdc-on-pico-and-pico-2)
also cover the UsbCdcLoopback project.

On Pico 2, CoreClockTest passed at 150 and 75 MHz. TimerTest passed on all
eight alarms at 150 MHz with their measured setup times. The Release_USB build
sent the complete TimerTest report through USB CDC SysLog and finished with
zero failures. The first sDelay(1) took 1,000,165 us. Across the eight alarms,
individual sDelay(1) measurements ranged from 1,000,000 to 1,000,006 us.
CorePowerTest
passed all 32 checks, including three timer wakes and three GP15 wakes.
UartPrbsTxTest sustained 99,995 bytes/s at 1 Mbaud after synchronization.
With interrupts and DMA enabled, UART0 loopback reported zero errors across
26 intervals at 1 Mbaud.

## TaktOS on Hazard3 core 0

The existing `TaktOS_RV32_CLINT` library supplies scheduler context switching
and the machine timer tick. Select its `Debug_imac` or `Release_imac`
configuration and match the IOsonata and application build profile.
The [UART PRBS TaktOS project](RP23/RP235xA/exemples/UartPrbsTxTestTaktOS/README.md)
compiles the shared example unchanged. In the sibling TaktOS repository,
import `KVB/Targets/RP235x/TaktOS_RP235xA_RISCV_KvbSuite/ioc` for Pico 2
or `KVB/Targets/RP235x/TaktOS_RP235xB_RISCV_KvbSuite/ioc` for RP235xB.

IOsonata owns startup and `mtvec`. Its 256-byte-aligned table is copied to
RAM by the existing ResetEntry. Slots 3 and 7 jump directly to weak
`MSIP_IRQHandler` and `MTIP_IRQHandler` entries, which the selected kernel
replaces at link time. Other slots enter the existing HAL dispatcher;
bare-metal software/timer interrupts retain its unhandled-trap behavior.
RAM placement keeps each fixed-width vector jump within range of its
handler. TaktOS switches threads directly in the software interrupt.
The timer entry runs the scheduler tick and requests MSIP if needed.
Neither vector runs a HAL ISR prologue before entering the kernel.

The existing `g_Rv32*` target data describes core 0 SIO software interrupt
set bit 0 and clear bit 8, MTIME, and the core-local MTIMECMP. The RISCV
reference tick generator divides the 12 MHz crystal clock by 12. MTIME
therefore runs at 1 MHz at both CPU speeds; it pauses when core 0 is halted
for debugging. The core 1 debug pause is not enabled. The scheduler does
not use any TIMER0/TIMER1 alarm or the external SIO timer IRQ mirror.

This is single-core machine-mode operation with non-nesting ordinary
peripheral handlers, as required by the CLINT port's MPP ISR detection.
Do not run a second scheduler or change the reference tick generator while
TaktOS is running.

On Pico 2 Hazard3 at 150 MHz, the TaktOS KVB `Release_USB` suite reported
12 of 12 tests passed over USB CDC. The TIMER0 alarm 0 probe completed
64 samples with zero trigger or ISR errors. The UART PRBS TaktOS example
still awaits a hardware run.

After building, `tests/riscv/check_rp2350_image.py <image.elf>` checks the boot
block and vector destinations. Add `--taktos` for the UART TaktOS or KVB
image; it also checks kernel entry selection and the linked target data.

Build validation (2026-12-08): xPack RISC-V GCC 15.2.0 with the Eclipse
managed builder passed Debug and Release for the complete MCU library,
bare-metal UART PRBS, UART PRBS with TaktOS, and RP2350 KVB. All six
application builds produced ELF/BIN/UF2 and passed the linked-image check.
The linker reports the existing RWX load segment for executable RAM; there
were no build errors. Release uses the normal library LTO settings; the
weak machine IRQ aliases are retained explicitly so bare-metal linking
works under LTO as well as when a kernel overrides them.
