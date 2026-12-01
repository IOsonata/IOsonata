# RP2350 Hazard3 on Pico 2

Import the IOsonata_RP2350_RISCV library and the desired example from
RP23/RP2350 into IOcomposer. Build both in the same configuration. The
projects use xPack riscv-none-elf-gcc and the RP2350 register headers from
pico-sdk in the sibling external/pico-sdk directory.

Core 0 runs RV32IMAC machine-mode code at 150 MHz or 75 MHz. The machine
external interrupt handler dispatches GPIO, timer and UART interrupts.
Short delays read mcycle and use the current CPU frequency. TIMER0 provides
four 1 MHz alarms (devices 0 through 3). TIMER1 provides four 4 MHz alarms
(devices 4 through 7). Both use the 12 MHz crystal reference. Light sleep
uses WFI with timer or GPIO wake. System OFF is unsupported. Both UART examples use the shared RP2 interrupt and DMA driver.

The post-build step uses `Tools/bin/picotool` under the configured IOcomposer home. Each example writes
`<project>.uf2` beside its ELF and BIN in Debug and Release.

Copy the UF2 to the Pico 2 BOOTSEL drive. The image identifies the RISC-V
CPU and supplies the reset entry point and stack pointer. Use UART0 at
1,000,000 baud, 8-N-1, GP0 to adapter RX, GP1 to adapter TX and common
ground. For CorePowerTest, momentarily ground GP15 at each button prompt.

On Pico 2, CoreClockTest passed at 150 and 75 MHz. TimerTest passed on all
eight alarms at 150 MHz with their measured setup times. CorePowerTest
passed all 32 checks, including three timer wakes and three GP15 wakes.
UartPrbsTxTest sustained 99,995 bytes/s at 1 Mbaud after synchronization.
With interrupts and DMA enabled, UART0 loopback reported zero errors across
26 intervals at 1 Mbaud.
