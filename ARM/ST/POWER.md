# STM32 power functions

`ARM/ST/src/system_power_stm32.cpp` implements the power functions of
`include/coredev/system_core_clock.h` on the F0, F3, F4, L1, L4, L4+, G4 and H7
families: `SystemResetReason`, `SystemPowerOff`,
`SystemRetRegCount`, `SystemRetRegRead`, `SystemRetRegWrite` and
`SystemRamRetain`. One source serves them all; the differences are keyed on
the CMSIS device header. STM32WBA65 uses its own implementation in
`ARM/ST/STM32WBAxx/src/system_power_stm32wba.cpp` on the 0.14 working branch.

`SystemPowerCapabilitiesGet` reports System Off on every family. The F0, F3, L152RE,
F4, L4, L4+, G4 and H7 also report sleep, wake pin and low power mode from
their system files (`ARM/ST/STM32F0xx/src/system_stm32f0xx.c`,
`ARM/ST/STM32F3xx/src/system_stm32f3xx.c`,
`ARM/ST/STM32F4xx/src/system_stm32f4xx.c`,
`ARM/ST/STM32L1xx/src/system_stm32l1xx.c`,
`ARM/ST/STM32L4xx/src/system_stm32l4xx.c`,
`ARM/ST/STM32G4xx/src/system_stm32g4xx.c`,
`ARM/ST/STM32H7xx/src/system_stm32h7xx.c`). The other families report their
sleep and low power capabilities when they move to the 0.14 clock and power
functions.

## Power off

`SystemPowerOff` enters Standby, or Shutdown on the L4, L4+ and G4 when no RAM
is kept (`SystemRamRetain`). Shutdown draws the least current; it has no brown
out reset and its exit is a power on reset. The function returns only when a
debugger keeps the MCU running.

Standby and Shutdown wake up on the WKUP pins, the RTC alarms and wakeup
timer, the IWDG and NRST. Only the WKUP pins wake the MCU from power off. The
pin driver arms them, `IOPinSetSense` or the pin interrupt, through
`ARM/ST/src/stm32_wakepin.h`; the power source keeps no wake state:

| Family | WKUP1 | WKUP2 | WKUP3 | WKUP4 | WKUP5 | WKUP6 | Levels |
|---|---|---|---|---|---|---|---|
| F030x8 | PA0 | PC13 | | | | | rising |
| F301x8, F302x8 | PA0 | PC13 | | | | | rising |
| F401 | PA0 | | | | | | rising |
| L152xE | PA0 | PC13 | PE6 | | | | rising |
| L4, L4+, G4 | PA0 | PC13 | PE6 | PA2 | PC5 | | both |
| H7 | PA0 | PA2 | PI8 | PC13 | PI11 | PC1 | both |

A pin the package does not have is accepted but cannot wake the MCU (PC13,
PE6 and PC5 on the L432KC, PE6 on the LQFP64 parts, PI8 and PI11 on the
LQFP144 H753). On the F0, F3, F4 and L1 the hardware forces an enabled WKUP pin to
input pull down. On the L4, L4+ and G4 the pull resistor of the pin GPIO
configuration is kept in power off by PWR PUCRx/PDCRx and APC (left set after
the wake up), on the H7 by PWR WKUPEPR WKUPPUPDx. A pin interrupt set up with the pin driver on a
WKUP pin arms the wake up of the power off with the same edge (rising only on the F030x8 and
L152xE), the interrupt removed disarms it. A pin already at its wake up
level, or an RTC event flag left set, wakes the MCU at once. The RTC events
are set up with `RtcStm32`.

The option bytes nRST_STDBY and nRST_SHDW at 0 reset the MCU instead of
entering the mode. On the H7, VOS0 (SYSCFG PWRCR ODEN) must not be active;
`SystemInit` does not set it.

## Reset reason

`SystemResetReason` reads and clears the reset flags of RCC CSR (RCC RSR on
the H7) and the Standby and wake up flags of PWR on its first call:

| Flags | Reason |
|---|---|
| PORRSTF, BORRSTF, V18PWRRSTF | `SYSTEM_RESET_POWERON` |
| IWDGRSTF, WWDGRSTF | `SYSTEM_RESET_WDT` |
| SFTRSTF, OBLRSTF, LPWRRSTF, FWRSTF | `SYSTEM_RESET_SOFT` |
| PINRSTF alone | `SYSTEM_RESET_PIN` |
| Standby flag and a WKUP pin flag | `SYSTEM_RESET_WAKE_PIN` |
| Standby flag and WUFI (L4, G4) or an RTC alarm or wakeup timer flag | `SYSTEM_RESET_WAKE_TIMER` |

An internal reset is output on NRST and sets PINRSTF with its own flag: the
reset pin is reported only when no other flag is set. After a Standby exit the
power reset flags are not reported. On the F0, F3, F4 and L1 the wake up flag WUF
is set by the pins and by the RTC events, the RTC flags tell them apart. A
Shutdown exit is a brown out reset, reported as a power on.

## Retention registers and RAM

The retention registers are the backup registers of the RTC (TAMP on the G4),
the same registers as `RtcStm32::ReadBackup` and `WriteBackup`: none on the
F030x8, 16 on the F3, 20 on the F4, 32 on the others, 32 bits each. They are kept over a
system reset, Standby and Shutdown, and lost on a backup domain reset or a
tamper event. A write enables the backup domain write access (PWR DBP), left
enabled as `RtcStm32` does.

| Family | RAM kept in power off |
|---|---|
| L432 | SRAM2, 16 KB at 0x10000000, alias 0x2000C000 |
| L476 | SRAM2, 32 KB at 0x10000000 |
| L496 | SRAM2, 64 KB at 0x10000000, alias 0x20040000 |
| L4S9 | SRAM2, 64 KB at 0x10000000, alias 0x20030000 |
| G474 | SRAM2, 16 KB at 0x20014000 (not the CCM SRAM) |
| H753 | Backup SRAM, 4 KB at 0x38800000 (PWR CR2 BREN) |
| F030x8, F302x8, F401, L152xE | none |

SRAM2 and the backup SRAM are kept whole: a `SystemRamRetain` range must be
inside one of them, other ranges are refused. Keeping SRAM2 selects Standby
instead of Shutdown.

## Libraries and tests

The F030x8, F302x8, F401, L152RE, L432, L476, L496, L4S9, G474 and H753 library
projects build the functions. The F301x8 library builds them too. Example `exemples/misc/core_power_test.cpp`:
`STM32L4xx/STM32L476/exemples/CorePowerTest` (B-L475E-IOT01A, USART1 virtual
COM port, user button B1 PC13 to ground), `STM32G4xx/STM32G474/exemples/CorePowerTest`
(NUCLEO-G474RE, LPUART1 virtual COM port, B1 PC13 to the supply) and
`STM32H7xx/STM32H753/exemples/CorePowerTest` (NUCLEO-H753ZI, USART3 virtual
COM port, B1 PC13 to the supply). It logs the reset reason and a start count
kept in retention register 0, then powers off; B1 wakes the MCU. On the L476
and G474 the demo keeps no RAM, the MCU goes to Shutdown and its wake up is
reported as a power on.

`tests/stm32/run_power.py` builds them with `power_fw.cpp` for the F030x8,
F302x8, F401xC, L152xE, L432, L476, L496, L4S9, G474 and H753 at -O0 and -Os and calls
each function in Unicorn against a model of the RCC reset flags, PWR, the RTC
backup registers and alarm flag, the GPIO pull resistors and SCB SCR. The wake
up pins and the RAM kept come from the reference manuals and datasheets in the
script. On the NUCLEO-L152RE, CorePowerTest also verified that B1 (PC13)
wakes the MCU from Stop and that an external button on PA0 (WKUP1) wakes it
from both Stop and System OFF. Each of the four System OFF wakes reported
reset reason `0x100` and preserved the backup-register marker. SRAM retention
was verified across Stop. The L152RE loses SRAM in System OFF.
[NUCLEO-L152RE hardware results](../../docs/architecture/core-clock-power-validation.md#nucleo-l152re-hardware-results)

## STM32WBA65 (0.14 branch)

The standalone WBA65 power source is linked to the managed STM32WBA65 MCU
library. It implements reset reason, Standby through the PWR CR1 LPMS field,
wake GPIO input selection/polarity on WUCR1/2/3 and TAMP backup registers.
Wakeup lines 1–8 have selectable input pins, not the fixed STM32L4 mapping.
The pin driver (`ARM/ST/src/stm32_wakepin.h`) sets only the wakeup line of the
pin it is given, preserving other drivers' wake settings. The power code only
enters Standby. The application must release Bluetooth/radio
and autonomous peripheral resources before entering Standby.

The STM32WBA65I-DK1 has an analog joystick, not a GPIO button. Hardware
wakeup validation therefore needs an external input wired to a supported
wakeup pin and a suitable pull resistor. The on-board VCOM uses USART1,
RX PA8 and TX PB12. SRAM Standby retention is implemented for the STM32WBA65 I memory
variant. SystemRamRetain selects whole-bank retention for SRAM1
(0x20000000, 448 KB) or SRAM2 (0x20070000, 64 KB). A range inside a
bank selects retention of the entire bank, not merely those bytes. The
standard linker script allocates all 512 KB as contiguous RAM and does not
reserve a test range. Use a dedicated linker reservation when testing
persistence after wake reset. The WBA65 G variant has less SRAM1; the
current retention bounds apply to the I variant only. Standby, backup registers and SRAM retention have now been validated on STM32WBA65I-DK1. The earlier WBA2/WBA5 series are
not covered by this source yet.

The WBA65 clock and Stop are in `ARM/ST/STM32WBAxx/src/system_stm32wbaxx.c`
(0.14 design, see the WBA README). `SystemPowerCapabilitiesGet` in
`system_power_stm32wba.cpp` reports sleep, System OFF, wake pin, RAM
retention, retention registers and low power mode. System OFF is Standby with
SRAM2 kept. When a pin interrupt is enabled on a WKUP pin the pin driver arms
the wake of System OFF in the PWR, and disabling the interrupt disarms it.
`IOPinSetSense` does the same with no interrupt. `SystemSleep` is Stop 1 and starts the HSE32 and PLL1 again on
exit. The CorePowerTest board header enables System OFF on PC13, the button
is wired to GND and wakes on the falling edge. Not run on hardware yet.

Hardware validation on STM32WBA65I-DK1 (MB2143), November 14, 2026:
two consecutive PC13 WKUP2 Standby wake resets (0x100) passed, with the
backup-register count advancing to 2 and 3. Each wake preserved all
8192/8192 words in the selected 32 KB SRAM2 test region and yielded
0/8192 unchanged words in the non-retained SRAM1 test region.
The working example must stop USART1 and DMA before entering Standby;
earlier tests with the UART active did not wake. The exact individual
peripheral/clock cause was not isolated. This result does not cover
active Bluetooth or USB power transitions.

