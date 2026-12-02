# STM32G4 port status

STM32G474 has a library project, `STM32G474/lib/ioc`, and UART and timer
example projects for the NUCLEO-G474RE (2026-10-13). Startup, GPIO, UART and
timers (LPTIM1 and the TIM) are implemented, the minimum for a supported
MCU. Tested on the NUCLEO-G474RE, see Hardware results.
Other G4 parts need their own library project; the shared sources take the
G4 device headers in `include/`.

## Files

- `include/`: ST CMSIS device headers for the G4 family, release 1.2.6 of
  https://github.com/STMicroelectronics/cmsis_device_g4, Apache 2.0, see
  `include/LICENSE.md`. `iopinctrl.h` includes the shared STM32 GPIO header.
- `src/system_stm32g4xx.c`: SystemInit, SystemCoreClockUpdate,
  SystemPeriphClockGet and SystemPeriphClockSet, the counted high and low
  frequency clock requests, SystemPowerModeSet and SystemSleep.
- `STM32G474/lib/src/Vector_STM32G474xx.c`: vector table in the STM32G474xx
  interrupt order, 102 interrupt entries up to FMAC.
- `ldscript/gcc_stm32g474xx.ld`: STM32G474xE.
- Shared with the other STM32 families: `ARM/ST/src/iopincfg_stm32.cpp`
  (GPIO and EXTI, the L4 register names), `ARM/ST/src/uart_stm32.cpp`, the
  timer driver, `ARM/ST/src/timer_stm32.cpp`, `timer_lptim_stm32.cpp` and
  `timer_tim_stm32.cpp`, the ADC1 driver of the L4 and G4,
  `ARM/ST/src/adc_stm32.cpp`, the PWM driver, `ARM/ST/src/pwm_stm32.cpp`, and
  the watchdog driver, `ARM/ST/src/wdt_stm32.cpp`.

## Clock

SystemInit sets the clock once from `g_McuOsc`. The sources are the HSI16 and
the HSE, a crystal or an external clock of 4 to 48 MHz, direct or through the
PLL (input 2.66 to 16 MHz, VCO 96 to 344 MHz, N 8 to 127, R 2, 4, 6 or 8). The
core runs at `g_McuOsc.CoreFreq`: the fastest the part supports, 170 MHz,
when it is 0, otherwise the fastest at or below it, or the slowest when it is
below all of them. At the same frequency the HSE wins over the HSI16, and a
direct source over the PLL. Default declaration, HSI16 and a 32768 Hz LSE
crystal: 170 MHz is HSI16 / 4 x 85 / 2. The NUCLEO-G474RE has a 24 MHz crystal
on the HSE input when the board declares it: 24 / 6 x 85 / 2. If the HSE is not
ready after 1000000 polls, SystemInit uses the HSI16.

Above 150 MHz the regulator runs in range 1 boost mode. Flash wait states are
34 MHz per state in boost mode and 30 MHz in normal mode, set to the maximum
before a switch and to the exact count after. A switch to or from a clock above
80 MHz goes through HCLK divided by 2, as RM0440 requires. APB1 and APB2 run
at half of HCLK at startup. SystemPeriphClockSet returns the configured bus
rate and leaves the shared APB divider in effect. The FPU is enabled when the code is built for
it. The vector table base is set to `__Vectors`.

`SystemHighFreqClockEnable` and `Disable` are counted, the clock of the CPU
runs from SystemInit. `SystemLowFreqClockEnable` and `Disable` are counted and
start the LSI, or the LSE when `g_McuOsc.LowPwrOsc` is a crystal or an
external clock, and stop it with the last user unless the RTC counts on it or
it ran before the first request. SystemInit does not start the LSE. LPTIM1 takes
its kernel clock through this request.

`SystemPowerModeSet(SYSTEM_POWER_MODE_LOW_POWER)` divides HCLK by two. The APB
prescalers drop a step to keep the APB frequency, and the wait states follow.
`SystemSleep` enters Stop 1. The HSE and the PLL start again on exit and the
clock of before is selected, or the HSI16 when the source does not come back.
A pin of the pin driver or an RTC interrupt wakes the MCU. `SystemPowerOff`
enters Standby, or Shutdown when no RAM is kept, with the wake pins PA0, PC13,
PE6, PA2 and PC5. The STM32G474 uses the delay loop rates measured on the
NUCLEO-G474RE at 85 and 170 MHz. See the [hardware validation record](../../../docs/architecture/core-clock-power-validation.md#nucleo-g474re-hardware-results).

## Virtual device numbers

UART indices are 0 for LPUART1, 1 for USART1, 2 for USART2, 3 for USART3,
4 for UART4 and 5 for UART5, as on L4. Polling, interrupt and DMA
(`bDMAMode`, with or without `bIntMode`) on every instance. With a
non-blocking CFIFO each TX DMA block, at most 32 bytes, is a copy taken out
of the CFIFO, see `ARM/ST/STM32F0xx/README.md`. USART1 to UART5
run from PCLK, the driver writes their CCIPR kernel clock selection to 0.
LPUART1 selects LSE, HSI16 or PCLK1 for the requested rate.

DMAMUX1 routes any request to any channel. The driver uses channels 1 to 6
of each controller, which every G4 part has. DMA2 channel 1 is DMAMUX1
channel 8 on the G474, the number of DMA1 channels.

| DevNo | Hardware | RX DMA | TX DMA | DMAMUX1 RX, TX |
|---|---|---|---|---|
| 0 | LPUART1 | DMA2 channel 5 | DMA2 channel 6 | 34, 35 |
| 1 | USART1 | DMA1 channel 1 | DMA1 channel 2 | 24, 25 |
| 2 | USART2 | DMA1 channel 3 | DMA1 channel 4 | 26, 27 |
| 3 | USART3 | DMA1 channel 5 | DMA1 channel 6 | 28, 29 |
| 4 | UART4 | DMA2 channel 1 | DMA2 channel 2 | 30, 31 |
| 5 | UART5 | DMA2 channel 3 | DMA2 channel 4 | 32, 33 |

Timer DevNo (`ARM/ST/include/timer_stm32.h`): 0 LPTIM1, 1 TIM6, 2 TIM7,
3 TIM16, 4 TIM17, 5 TIM15, 6 TIM2, 7 TIM3, 8 TIM4, 9 TIM5, 10 TIM1, 11 TIM8,
12 TIM20. `TimerGetLowFreqDevCount` returns 1.

LPTIM1 is a 16 bits counter extended in software, one compare trigger.
Clock: LSI (`TIMER_CLKSRC_LFRC`), the LSE (`TIMER_CLKSRC_LFXTAL`, crystal or
bypass with `OSC_TYPE_TCXO`, started by TimerInit, which fails if it does
not run within at least 2 s, SystemCoreClock / 2 polls) or HSI16;
`TIMER_CLKSRC_DEFAULT` picks LSI or LSE from `g_McuOsc.LowPwrOsc`. The
frequency is the closest of the kernel clock divided by 1 to 128. RM0440
allows writes to LPTIM_IER and LPTIM_CFGR only with the timer disabled: both
interrupts are enabled at initialization and a disabled trigger only stops
its callback, a frequency change restarts the counter. ARR and CMP are
written with the timer enabled, each confirmed by ARROK or CMPOK. The count
is extended from the previous read and a continuous trigger is scheduled one
period after its previous compare value.

The TIM count at the APB timer clock, 170 MHz, divided by 1 to 65536,
`TIMER_CLKSRC_DEFAULT` only. The triggers are the compare channels: 1 on
TIM16 and TIM17, 2 on TIM15, 4 on TIM1 to TIM5, TIM8 and TIM20; the basic
timers TIM6 and TIM7 have one trigger, the counter period. External trigger
and the tick interrupt are not supported. The timer vectors of
`Vector_STM32G474xx.c` are weak aliases of `Stm32TimerVector`, TimerInit
refuses a timer whose vector is replaced by an application handler (TIM6
and TIM7 share theirs with the DACs), see `ARM/ST/STM32F0xx/README.md`.

## Limits

No I2C, SPI, QSPI, USB or FDCAN driver for G4. ADC1 only, see ADC. The library project
leaves out `ARM/ST/src/dfu_stm32.cpp` (no G4 flash programming support).
The CCM SRAM is linked as RAM2 only.

## ADC

`AdcStm32` (`ARM/ST/include/adc_stm32.h`, `ARM/ST/src/adc_stm32.cpp`, shared
with the L4) implements the generic AdcDevice API on ADC1: software triggered
scans of up to 16 inputs read by polling, resolution 6 to 12 bits, hardware
oversampling 2 to 256 times, the pins of inputs 1 to 12, 14 and 15 (PA0 to
PA3, PB14, PC0 to PC3, PF0, PB12, PB1, PB11, PB0, the same map on every G4
part) and the internal inputs temperature sensor (16), VBAT (17, through the
1/3 bridge, Data is VBAT) and VREFINT (18). Input 13, the OPAMP1 output,
interrupt, DMA, continuous mode and differential inputs are refused. The
clock is HCLK / 2, or HCLK / 4 when HCLK / 2 is above the 60 MHz ADC clock
limit: HCLK / 4 at the 170 MHz of SystemInit. The sampling time covers
AcqTime and the datasheet minimum of the internal inputs. Each scan begins
with a conversion whose result is not used, the workaround of ES0430 2.7.9 (a
conversion started more than 1 ms after the previous one can be wrong). The
library builds it. `tests/stm32/run_adc.py` runs the driver for the G474 and
G431 in Unicorn against a model of the ADC registers. The example AdcDemo
(`exemples/converters/adc_demo.cpp`) prints VREFINT, the temperature sensor,
VBAT and Arduino A0 (PA0) once per second, on the ST-LINK virtual COM port,
LPUART1 at 1000000 baud 8N1, in Release, with semihosting in Debug. Not run on
hardware yet.

## PWM

The library builds the shared STM32 PWM driver, `ARM/ST/src/pwm_stm32.cpp`,
on the TIM output channels: the generic PWM API with DevNo the timer DevNo
(TIM2 is 6), edge or center aligned, the pin alternate function in
`PwmChanCfg_t::PinOp`. See [STM32 PWM](../PWM.md). The example PwmDemo
(`exemples/pwm/pwm_demo.cpp`) runs TIM2 at 1 kHz on LD2 (PA5, TIM2_CH1) and
Arduino A1 (PA1, TIM2_CH2), both AF1: 50 and 25 percent for one second, then
the two duty cycles sweep in opposite directions, 1 percent every 5 ms. Not
run on hardware yet.

## Watchdog

The library builds the shared STM32 watchdog driver,
`ARM/ST/src/wdt_stm32.cpp`, on the IWDG: the generic watchdog API, timeout up
to 32.8 s from the 32 kHz LSI, window, software reload channels, freeze while
a debugger halts the core. The G4 IWDG has no interrupt: no timeout event. See
[STM32 watchdog](../WDT.md). The example WdtDemo (`exemples/misc/wdt_demo.cpp`)
prints on the ST-LINK virtual COM port (LPUART1, 1000000 baud 8N1) in Release, with
semihosting in Debug: timeout 2000 ms, ten reloads every 500 ms, then the IWDG
resets the MCU and the demo starts again. Not run on hardware yet.

## RTC

The library builds the shared STM32 RTC driver, `RtcStm32`
(`ARM/ST/src/rtc_stm32.cpp`), the generic RTC device of `miscdev/rtc.h`
(`src/miscdev/rtc.cpp`): calendar in the C runtime types, alarms A and B,
wakeup timer, 32 backup registers in TAMP, from the LSE or the 32 kHz LSI. See
[STM32 RTC](../RTC.md). The example RtcDemo (`exemples/misc/rtc_demo.cpp`)
prints on the ST-LINK virtual COM port (LPUART1, 1000000 baud 8N1) in Release, with
semihosting in Debug: the clock in use, a boot count in backup register 0, the
date and time every second from the wakeup event, an alarm event each minute.
Not run on hardware yet.

The library also builds the shared STM32 power functions of
`system_core_clock.h`, `ARM/ST/src/system_power_stm32.cpp`: reset reason,
power off in Shutdown, or Standby with SRAM2 kept (not the CCM SRAM), wake up
on WKUP1 to WKUP5 (PA0, PC13, PE6, PA2, PC5) on either level with the pin pull
resistor kept, the 32 TAMP backup registers as retention registers. See
[STM32 power functions](../POWER.md). The example CorePowerTest
(`exemples/misc/core_power_test.cpp`) logs the reset reason and a start count
in retention register 0 on the ST-LINK virtual COM port (LPUART1, 1000000
baud 8N1), then powers off; the user button B1 (PC13) wakes it. Not run on
hardware yet.

## Memory

`gcc_stm32g474xx.ld`: 496 KB of the 512 KB flash for the image, two 8 KB
storage partitions at the top of bank 2 (dual bank, the reset setting, 2 KB
pages), 96 KB of SRAM1 and SRAM2 as RAM, the 32 KB CCM SRAM at 0x10000000 as
RAM2.

## Example projects

`STM32G474/exemples/Blinky` (`exemples/misc/blinky.c`),
`STM32G474/exemples/UartLoopback` (`exemples/uart/uart_loopback.cpp`),
`STM32G474/exemples/UartPrbsTxTest` (`exemples/uart/uart_prbs_tx.cpp`),
`STM32G474/exemples/TimerDemo` (`exemples/timer/timer_demo.cpp`),
`STM32G474/exemples/AdcDemo` (`exemples/converters/adc_demo.cpp`),
`STM32G474/exemples/PwmDemo` (`exemples/pwm/pwm_demo.cpp`),
`STM32G474/exemples/WdtDemo` (`exemples/misc/wdt_demo.cpp`) and
`STM32G474/exemples/RtcDemo` (`exemples/misc/rtc_demo.cpp`) link
`IOsonata_STM32G474` from `STM32G474/lib/ioc` in the same Debug or Release
configuration. Build the library first. `board.h` selects
`#define BOARD NUCLEO_G474RE` (`ARM/ST/include/stm32_boards.h`). Blinky blinks
LD2 (PA5) until B1 (PC13) is pressed. The UART examples use the ST-LINK
virtual COM port, LPUART1, DevNo 0, RX PA3 and TX PA2, AF12, at 1 Mbaud:
interrupts without DMA for the loopback, polling for PRBS TX, as set at the
top of the example sources. For USART1 on
Arduino D0 PC5 RX and D1 PC4 TX, AF7, use `BOARD_UART_DEVNO` and
`BOARD_UART_PINS`. The Debug builds link `rdimon` semihosting: run them from
a debugger with semihosting enabled. The Release builds link `nosys` and
define `NDEBUG`.

TimerDemo toggles LD2 on trigger 0 and prints with semihosting in Debug, on
the ST-LINK virtual COM port, LPUART1 at 1000000 8N1, in Release.
`TIMER_DEMO_DEVNO` in `board.h` selects the timer, LPTIM1 by default, from the LSE crystal, 100 ms per
trigger 0 event (3277 ticks, 100.006 ms). The TIM run at 100 kHz, a four
channel TIM prints triggers 0 to 3: 100 ms, 1 s, 250 ms and 500 ms.

## Hardware results

NUCLEO-G474RE, 2026-10-19, core at 170 MHz from HSI16, LPUART1 on the
ST-LINK virtual COM port at 1 Mbaud from HSI16.

- Blinky: LD2 blinks, B1 (active high, EXTI line 13) stops it.
- UartPrbsTxTest, Release, `Python/uartprbs_rx.py`: interrupts and DMA
  99.5 kB/s, interrupts 100.02 kB/s, polling 100.02 kB/s, DMA without
  interrupts 99.25 kB/s. No loss after the script syncs: the drop counts of
  the interrupt (1) and polling (8) runs happen once at the start and do not
  grow. 100.02 kB/s is within 0.02 percent of the 1 Mbaud line rate.
- UartLoopback, Release, `Python/uartprbs_lb.py` (window 128): DMA without
  interrupts and DMA with interrupts echo about 69 kB/s with 0 errors. The
  window is nearly always full: the rate is the round trip of the ST-LINK
  virtual COM port, not the MCU. The runs made as polling and as interrupts
  without DMA also ran with DMA: board.h defined `UART_DMA_MODE` true, which
  overrides the define at the top of `uart_loopback.cpp`. With the define
  removed from board.h, interrupts without DMA also echo about 69 kB/s with
  0 errors.

- TimerDemo, Debug with semihosting: LPTIM1 (LSE) and TIM7 trigger every
  100 ms; the printed periods (86 to 101 ms) are distorted by the
  semihosting halts, each printed line takes about 3.2 s.
- TimerDemo, Release, TIM1 (DevNo 10) at 100 kHz, output on the virtual COM
  port: triggers 0 to 3 at 100000, 1000000, 250000 and 500000 us exactly.
  The first period of triggers 1 to 3 reads a little long (1000170, 250340,
  500510 us): it is counted from 0 and includes the time the demo takes to
  enable and print the triggers one after the other.

## Validation

```sh
python3 tests/stm32g4/run.py
python3 tests/stm32/run_uart.py
python3 tests/stm32/run_timer.py
python3 tests/stm32/run_adc.py
```

`tests/stm32g4/run.py` runs `tests/stm32g4/run_clock.py`: `system_stm32g4xx.c`
in an instruction set emulator with a model of the RCC, the PLL limits, the
flash wait states, the boost mode, the AHB step above 80 MHz, PWR and Stop 1.
It checks the clock chosen for HSI16 and for HSE crystals and external clocks
from 4 to 48 MHz at many CoreFreq values against a search of every PLL setting,
HSE bypass, HSE start failure, entry with the PLL already running, the
peripheral clocks, the power mode, the clock requests, SystemSleep and the
delay factors.
`tests/stm32/run_timer.py` runs the timer driver for the G474: LPTIM1 clock
selection and prescaler, tick count across the counter wrap, continuous and
single compare trigger, frequency change, disable and enable, every TIM with
a register model, and the timer vectors of the vector file.
`tests/stm32/run_uart.py` runs the UART
driver with the STM32G474 and STM32G431 headers (the G431 has 6 DMA channels
per controller): instance clocks, kernel clock selection, vectors, DMAMUX1
requests, polling, interrupt and DMA transfers, RX errors and LPUART1 clock
selection.

The library in its Debug, Release, Debug_FPU and Release_FPU configurations
and the three examples in Debug and Release were built from their `.project`
and `.cproject` settings with arm-none-eabi-gcc 13.2.1, outside IOcomposer; all
118 vector table words match the STM32G474xx interrupt list. The example
images ran in an instruction set emulator with USART1, DMA1, DMAMUX1, RCC and
flash models: SystemInit left PLLCFGR at HSI16 / 4 x 85 / 2, 4 wait states and
boost mode, USART1 BRR 170 at 1 Mbaud; the loopback echoes in order with no
lost character in polling, interrupt, DMA without interrupts and DMA with
interrupts, and the PRBS output matches `Prbs8()`. With a non-blocking CFIFO
the loopback echoed 98.4 kB/s in order in both DMA modes. TimerDemo, built
for LPTIM1, TIM6, TIM17, TIM5, TIM1 and TIM20, ran in the emulator with
LPTIM, TIM, RCC and LPUART1 models: 100 ms trigger 0 periods, the four
triggers of TIM5, TIM1 and TIM20, no LPTIM write order violation. This does
not replace a run on the board.

References: RM0440 (STM32G4 reference manual), UM2505 (NUCLEO-G474RE).
