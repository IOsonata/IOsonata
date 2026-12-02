# STM32F3xx port: STM32F301x8 and STM32F302x8

Two parts of the F3 family: the STM32F301x8 and the STM32F302x8, 64 KB flash
and 16 KB RAM, Cortex-M4 with FPU. Library projects are in `STM32F301x8/lib`
and `STM32F302x8/lib`, with the example projects CoreClockTest, CorePowerTest
and TimerTest in each `exemples` folder.

Hardware not tested. The port was written from the reference manual and
datasheet and checked by build and by host models, see Tests. The ST devkit
used as the reference is the NUCLEO-F302R8. The STM32F301x8 has no ST devkit,
its example projects use the pin map of the NUCLEO-F302R8 and are build only.

## Clock, power and timers

`SystemInit` (`src/system_stm32f3xx.c`) sets the clock once from `g_McuOsc`.
`CoreOsc` is the HSI for an RC, or the HSE crystal (4 to 32 MHz) or external
clock. The PLL input is the HSI/2 or the HSE through PREDIV, 1 to 24 MHz,
multiplier 2 to 16, output 16 to 72 MHz. The HSI/2 input reaches 64 MHz at
most, the HSE reaches 72 MHz. `CoreFreq` 0 and `UINT32_MAX` select the fastest, any other
value the closest supported rate. A crystal that does not start leaves the
HSI.

Flash wait states are 0, 1 and 2 for HCLK up to 24, 48 and 72 MHz, with the
prefetch buffer on, set before the clock switches. APB1 is limited to 36 MHz,
its divider is 2 above that. APB2 runs at HCLK. `SystemPeriphClockGet(0)` is
PCLK1 and `(1)` is PCLK2. `SystemCoreClockGet` and `SystemPeriphClockGet` read
the switch status, PLL and prescaler registers and have no side effects.

`SystemPowerModeSet` divides HCLK by two for `SYSTEM_POWER_MODE_LOW_POWER`.
`SystemSleep` enters Stop with the regulator in low power and starts the HSE
and the PLL again on exit. `SystemPowerOff` enters Standby. Wake pins are PA0
(WKUP1) and PC13 (WKUP2), rising edge, armed by the pin driver. There is no
RAM retention in Standby, the 16 backup registers are kept. The RTC alarm and
wakeup timer are on EXTI lines 17 and 20, each with its own interrupt.

`SystemHighFreqClockEnable` and `Disable` count the requests, the oscillator
runs from `SystemInit`. `SystemLowFreqClockEnable` starts the LSI (40 kHz), or
the LSE for a crystal or an external clock set in `LowPwrOsc`. Calibration
of both returns false.

The TIM timers of the shared driver are TIM1, TIM2, TIM6, TIM15, TIM16 and
TIM17. TIM1 update and TIM16 share one vector, as do TIM1 break and TIM15, and
TIM1 trigger and TIM17.

## Not in the F3 library projects

- UART DMA: `UARTInit` refuses `bDMAMode` on this family.
- I2C, SPI, USB and the DFU target: the shared drivers have no F3 instance
  tables or flash code yet.
- The delay loop factors in `system_stm32f3xx.c` use the divisors of the F4
  port. They are estimates until CoreClockTest measures them on a board.

## Tests

- `tests/stm32f3/run_clock.py`: the system file for both parts at `-O0` and `-Os` in an
  instruction set emulator, clock plans, flash wait states, APB1 divider,
  RTC clock ownership, power modes, Stop,
  and a compile check of the two vector files.
- `tests/stm32/run_power.py`, `run_timer.py`, `run_rtc.py`, `run_wdt.py` and
  `run_uart.py` include the STM32F302x8.
