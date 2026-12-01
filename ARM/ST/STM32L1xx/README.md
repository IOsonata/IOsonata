# STM32L152RE / NUCLEO-L152RE

The NUCLEO-L152RE uses the STM32L152RET6 Cortex-M3. CoreClockTest passed
with zero failures at 32 and 16 MHz, including the first timing block at
each speed using the compiled-in factors. TimerTest passed on all nine HF
timers at 32 MHz with compensated one-second errors from -16 to +14 us.
CorePowerTest verified three B1 wakes and 12 PA0 wakes from Stop. Four
System OFF wakes on PA0 verified reset-on-wake and backup-register retention. See the
[hardware record](../../../docs/architecture/core-clock-power-validation.md#nucleo-l152re-hardware-results).

## Build and board tests

Import `STM32L152RE/lib/ioc` and the required projects under
`STM32L152RE/exemples` into IOcomposer. Build the library first, then the
example with the matching Debug or Release configuration. Both library
configurations produce `libIOsonata_STM32L152RE.a` in their own output folder.
The device define is `STM32L152xE`; compiler options are Cortex-M3 and Thumb.
This core has no FPU.

Use OpenOCD board configuration `board/st_nucleo_l1.cfg`. It selects the
ST-LINK interface and `target/stm32l1x_dual_bank.cfg` for this device:

```sh
openocd -f board/st_nucleo_l1.cfg
```

1. Run Blinky: the green LD2 on PA5 should flash at 1-second intervals.
2. Run UartPrbsTxTest in Release, then:
   `python3 Python/uartprbs_rx.py --baud 1000000 --port <serial-port>`.
3. Run UartLoopback in Release, then:
   `python3 Python/uartprbs_lb.py --baud 1000000 --port <serial-port>`.
4. Run TimerDemo in Release. Open the ST-LINK virtual COM port at 1000000
   baud, 8N1. Default DevNo 5 selects TIM2 at 100 kHz, with trigger periods
   of 100, 1000, 250 and 500 ms. Override `TIMER_DEMO_DEVNO` to test other TIMs.

The UART examples use USART2 (DevNo 1), PA3 RX and PA2 TX, AF7, interrupt
mode and DMA disabled. The onboard ST-LINK virtual COM port uses these pins
with the default solder bridges; no external serial adapter is needed.
Arduino D0/D1 share the same UART pins. Board mappings are selected with
`BOARD NUCLEO_L152RE` in `stm32_boards.h`. B1 is PC13, active low.

Debug examples link rdimon semihosting. Enable it before resuming in the
OpenOCD debugger with `monitor arm semihosting enable`. Debug TimerDemo prints
to the OpenOCD console. Use Release UART output for timing and throughput
checks: semihosting halts the CPU and distorts interrupt timing.

## Clock, timer and power validation

Build the Release library and the three matching Eclipse projects. Capture the
ST-LINK virtual COM port at 1000000 baud, 8N1.

1. Run CoreClockTest at the default 32 MHz and the 16 MHz reduced speed. Keep
   the first timing block at each speed and the measured factors. The test
   can measure with DWT and uses a 250 kHz TIM6 reference for timing delays.
2. Run TimerTest at 32 MHz. Record the first `sDelay(1)` separately, then
   compare each timer's one-second error with its original measurement in
   the hardware record. The library uses the nine measured setup times.
3. Run CorePowerTest. Press and release B1 on PC13 at each Standby prompt
   to resume from STM32 Stop mode. The GPIO, UART rate, clocks and SRAM can
   be checked across resume. The TIM devices stop counting in Stop.
4. For System OFF, build CorePowerTest with `NUCLEO_L152RE_WAKE_PA0` defined
   in the project's C++ settings. Connect a normally open button from PA0
   (Arduino A0) to 3.3 V. The test uses a pull-down. Press that button for
   each Stop wake and again after the System OFF prompt. Capture the next
   boot for the reset reason and backup-register marker. System OFF enters
   STM32 Standby, which requires a rising wake input and loses SRAM.

## Clocks and memory

Startup selects voltage range 1, 64-bit flash access, prefetch and one wait
state. HSI16 feeds PLL x6 /3 for 32 MHz CPU, AHB, APB1 and APB2. No external
oscillator or ST-LINK MCO bridge is required. Oscillator and voltage waits
are bounded, and `SystemCoreClockUpdate` reports the selected clock even
if startup cannot complete the PLL switch.

The board oscillator descriptor can select an HSE crystal or external clock
and request a startup CPU speed. The default reduced running mode divides
HCLK by two. APB1 (index 0) and APB2 (index 1) each supply multiple devices.
`SystemPeriphClockSet` returns the active bus rate. TIM clocks double PCLK
when an APB divider is greater than one.

The shared LF clock uses the 32.768 kHz crystal by default. MB1136-L152RE-C01
has no X2 crystal. For that revision, set `g_McuOsc.LowPwrOsc` to
`OSC_TYPE_RC`, 37000 Hz. C02 and C03 have X2 fitted.

The linker uses all 512 KiB of flash at 0x08000000 and 80 KiB of SRAM at
0x20000000. The separate 16 KiB data EEPROM at 0x08080000 is available through
`NvmMcuIntrf` and `Nvm`; program-flash storage is not exposed.

## Device numbers

UART virtual indices are 0 USART1, 1 USART2, 2 USART3, 3 UART4 and 4 UART5.
The peripheral instance must also have usable pins on the selected package.

Timer DevNo values are virtual indices, not hardware timer numbers:

| DevNo | Timer | Triggers |
|---|---|---|
| 0, 1 | TIM6, TIM7 | 1 each |
| 2, 3 | TIM10, TIM11 | 1 each |
| 4 | TIM9 | 2 |
| 5, 6, 7, 8 | TIM2, TIM3, TIM4, TIM5 | 4 each |

All use the shared STM32 TIM driver with a 16-bit counter extended in software.
There is no LPTIM on this MCU. `TimerGetLowFreqDevCount()` returns 0.
The timer tick interrupt and external trigger modes are not implemented.

The library builds the shared STM32 PWM driver, `ARM/ST/src/pwm_stm32.cpp`:
the generic PWM API on the output channels of TIM10, TIM11 (1 channel), TIM9
(2) and TIM2 to TIM5 (4), with the timer DevNo above. See
[STM32 PWM](../PWM.md). No example project; not run on hardware yet.

The library builds the shared STM32 watchdog driver,
`ARM/ST/src/wdt_stm32.cpp`, on the IWDG: timeout up to 28.3 s from the 37 kHz
LSI, no window register, no timeout event. See [STM32 watchdog](../WDT.md). No
example project; not run on hardware yet.

The library builds the shared STM32 RTC driver, `RtcStm32`
(`ARM/ST/src/rtc_stm32.cpp`), the generic RTC device of `miscdev/rtc.h`
(`src/miscdev/rtc.cpp`): calendar in the C runtime types, alarms A and B,
wakeup timer, 32 backup registers, from the LSE or the 37 kHz LSI. See [STM32
RTC](../RTC.md). No example project; not run on hardware yet.

The library also builds the shared STM32 power functions of
`system_core_clock.h`, `ARM/ST/src/system_power_stm32.cpp`: reset reason,
power off in Standby, wake up on WKUP1 PA0, WKUP2 PC13 and WKUP3 PE6 (rising
level), the 32 backup registers as retention registers, no RAM kept. See
[STM32 power functions](../POWER.md). CorePowerTest exercises the board wake inputs described above.

## Validation and limits

`python3 tests/stm32l1/run.py` builds the library and seven examples in
Debug and Release with GNU Arm GCC. Python `unicorn` and `pyelftools` are
required for the Cortex-M instruction tests. The tests use ST's CMSIS header
and model oscillator readiness and the clock switch on wake from Stop.

GNU Arm GCC 13.2.1 Debug and Release builds pass. Register checks cover the
32 MHz startup, voltage/flash setup, shared APB rates, LF clock ownership,
16 MHz Stop and clock restoration, GPIO and L1 EXTI
port encoding, USART2 baud/pins/interrupt configuration, DMA rejection, all
nine TIM indices and trigger counts, and TIM clock calculation with APB
prescalers. H753 library/example/register tests also pass after the shared
GPIO and timer additions. Hardware checks have confirmed Blinky and UART TX: the byte PRBS test at
1 Mbaud delivered about 26.8 KB/s in Debug and 74.64 KB/s in Release.
An earlier TimerDemo run printed its trigger setup without subsequent events.
TimerTest subsequently verified single and continuous triggers on all nine timers.

UART initialization rejects DMA. Timed wake from Stop through the generic
timer API and SRAM retention in System OFF are unsupported.

## Data EEPROM

`NvmMcuCfgInit(cfg, 0)` configures the linker-reserved 16 KiB EEPROM region at 0x08080000:
byte writes, 64-byte transfer chunks and `EraseSize=0`. `Nvm::Write` overwrites
bytes, including zeros and ones. `Nvm::Erase` is a no-op for this geometry;
write the desired fill bytes to clear a region. Program flash and option
bytes are not unlocked or modified.

Import `STM32L152RE/exemples/EepromDemo/ioc`, rebuild the library and example,
and open the ST-LINK UART at 1000000 baud, 8N1. This example uses UART in both
Debug and Release. It runs once and prints `ALL PASS` when checks succeed.
It overwrites **0x08083D00-0x08083FFF** (the last 768 bytes of EEPROM).
The last 256-byte unit contains a boot stamp; power cycle without erasing
EEPROM and confirm that the reported previous boot stamp increases.

The controller port is polling-only: `NvmMcuIntrf::Init(..., true)` returns false.
An installed arbiter blocks operations because this port does not implement
timeslots. Access through Nvm/NvmMcuIntrf; do not access the flash controller from
another driver concurrently. Waits are bounded. On a busy timeout, no further
EEPROM access is allowed until BSY clears; the next readiness check relocks it.
A failed write can leave a partially changed range and is not atomic.

Debug/Release library and EepromDemo compile/link checks pass with GCC 13.2.1.
`tests/storage/data_nvm/run.py` executes the actual ARM port and generic Nvm
code under a register model, covering overwrite, boundaries, lock handling,
program errors, busy timeout and subsequent recovery. EEPROM hardware testing
is pending.

## References

- ST STM32L151xE/STM32L152xE datasheet and RM0038 reference manual.
- NUCLEO-L152RE / MB1136 board documentation, UM1724.
- Unmodified ST CMSIS device headers from `cmsis-device-l1` commit
  `a23ade4ccf14012085fedf862e33a536ab7ed8be`, with the vendor license in `include`.
- STM32CubeL1 `Projects/NUCLEO-L152RE/Templates/Src/main.c`: HSI16 x6 /3,
  voltage range 1 and one flash wait state. The port uses CMSIS registers
  directly; it does not depend on HAL.
