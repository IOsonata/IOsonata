# STM32F4 MCU port

IOsonata MCU port for the STM32F4 Cortex-M4 series. The library project in
`STM32F401/lib/ioc` is built for the STM32F401, selected by `STM32F401xC`. The
system file `src/system_stm32f4xx.c` also builds for the F405, F407, F410,
F411, F412, F413, F415, F417, F423, F427, F429, F437, F439, F446, F469 and
F479. Only the F401 has a library project and examples in this repository.
NUCLEO-F401RE is the board of the supplied example configurations.

## Clocks and power

SystemInit sets the clock once from `g_McuOsc`. The sources are the HSI
(16 MHz) and the HSE, a crystal or an external clock of 4 to 50 MHz (type TCXO
sets the bypass), direct or through the PLL. The PLL input after the divider is
1 to 2 MHz, the VCO 192 to 432 MHz, N 50 to 432, P 2, 4, 6 or 8. The PLLQ
output is set to the closest divider that keeps the 48 MHz clock of the USB and
the SDIO at or below 48 MHz.

The CPU runs at `g_McuOsc.CoreFreq`: the fastest the part supports when it is
0, otherwise the fastest at or below it, or the slowest when it is below all
of them. The limit is 84 MHz on the F401, 100 MHz on the F410, F411, F412, F413
and F423, 168 MHz on the F405, F407, F415 and F417, 180 MHz on the F427, F429,
F437, F439, F446, F469 and F479. Over-drive is turned on above 168 MHz and
off below it. At the same frequency the HSE wins over the HSI, a direct source
over the PLL, then a PLL setting with a 48 MHz clock for the USB, then the
highest PLL input. Default declaration, the HSI: the F401 runs at 84 MHz, 16
MHz / 8 x 168 / 4. If the HSE does not start or the PLL does not lock after a
bounded wait, SystemInit runs on the HSI, and on the HSI without the PLL when
that fails too.

The regulator stays in scale 1, the setting of the reset. APB1 and APB2 each
run at the highest frequency within the limit of their bus, for example 42 and
84 MHz at 84 MHz, 42 and 84 MHz at 168 MHz, 45 and 90 MHz at 180 MHz.
`SystemPeriphClockSet` index 0 is APB1 and index 1 is APB2, it chooses the
closest divider within the limit and returns the frequency in effect. The APB
prescalers are at 16 while the clock switches, no bus runs above its limit.

Flash wait states are one per 30 MHz of HCLK, for a supply of 2.7 V to 3.6 V.
Define `SYSTEM_FLASH_STEP` for a lower supply. They are set to the value of
the fastest clock before a switch and to the exact value after.

`SystemHighFreqClockEnable` and `Disable` are counted, the clock of the CPU
runs from SystemInit. `SystemLowFreqClockEnable` and `Disable` are counted and
start the LSI, or the LSE when `g_McuOsc.LowPwrOsc` is a crystal or an external
clock, and stop it with the last user unless the RTC counts on it or it ran
before the first request. SystemInit does not start the LSE.

`SystemPowerModeSet(SYSTEM_POWER_MODE_LOW_POWER)` divides HCLK by two. The APB
prescalers drop a step to keep the APB frequency, and the wait states follow.
`SystemSleep` enters Stop with the regulator in low power. Over-drive is turned
off before Stop and on again after. The HSE and the PLL start again on exit and
the clock of before is selected, or the HSI when the source does not come back.
A pin of the pin driver or an RTC interrupt wakes the MCU. The delay loop
factors are the earlier ones until CoreClockTest measures them on the board.

`SystemCoreClockSelect` and `SystemLowFreqClockSelect` are gone, the clock is
set once in `SystemInit`. The external memory setup of ST (`DATA_IN_ExtSRAM`,
`DATA_IN_ExtSDRAM`) is kept and runs before the clock setup, on the HSI.

## Examples

`STM32F401/exemples/TimerTest` runs the shared `exemples/timer/timer_test.cpp`
on the 8 TIM instances (TIM1 to TIM5, TIM9 to TIM11), with USART2 on the
ST-LINK virtual COM port at 1000000 baud 8N1. The F401 has no low power timer.
CoreClockTest, CorePowerTest, TimerDemo, Blinky, UartLoopback, UartPrbsTxTest,
WdtDemo and SPILoopback are the other examples.

## Validation

`python3 tests/stm32f4/run.py` runs `tests/stm32f4/run_clock.py`, an
instruction set emulator with a model of the RCC, the PLL limits, the flash
wait states, the APB limits, over-drive and Stop, for the F401, F411, F407 and
F429 at -O0 and -Os. It checks the clock chosen for many declared clocks and
CoreFreq values against a search of every PLL setting, a crystal that does not
start, entry with the PLL or over-drive left on, the power mode, the clock
requests, Stop and the restore of the clock. It is not hardware validation:
nothing of the F4 port ran on a board yet, and the over-drive path has no
board in this repository.
