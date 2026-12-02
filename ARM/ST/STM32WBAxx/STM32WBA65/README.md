# STM32WBA65 MCU library

Target: STM32WBA65RIV7 (STM32WBA65I-DK1 Discovery Kit).

`lib/ioc` holds the Debug/Release Cortex-M33 library configurations
(`STM32WBA65xx`), including the Bluetooth stack glue (see Bluetooth in the
library). It uses the shared IOsonata directory structure. Flash
and SRAM size do not define a separate library variant; applications select
their linker script. A different peripheral inventory or interrupt vector
layout requires a separate library configuration.

## Port status

The core STM32WBA65 port and the main STM32WBA65I-DK1 onboard peripherals
are implemented. Hardware bring-up covers startup, GPIO, UART, timers,
I2C, SPI, BLE, hardware crypto, native USB CDC, OLED, joystick, microphone
level capture and headphone tone playback. This is the supported TZEN = 0
layout; secure/nonsecure image provisioning is not implemented.

| Area | Status |
| --- | --- |
| Startup, GPIO and EXTI | Boots on DK1; LED output and external input/EXTI tested |
| UART | 1 Mbaud PRBS TX and loopback tested; optional retarget/SLIP examples build |
| Timers | LPTIM and TIM callbacks tested |
| I2C and SPI | Master/slave mode matrices tested on hardware |
| BLE | Advertising, central scan/connect/discovery/notification/reconnect, Numeric Comparison and bonded reconnect tested |
| Crypto | RNG, AES and P-256 hardware test: 51 passed, 0 failed |
| USB | Native CDC TX/RX tested, including 60-second Release loopback |
| SSD1315 OLED | Console, graphics and interactive examples exercised |
| Analog joystick | Menu, stopwatch and countdown examples tested; PongGame hardware validation pending |
| M95P32 SPI EEPROM | SeepDemo uses the generic Nvm driver; command-model tests and builds pass; hardware result not recorded |
| WM8904 and MP23DB01HP | Microphone level meter and stereo headphone tones tested |
| Microphone/headphone loopback | Data path implemented; unresolved clock-associated headphone buzz on DK1 |
| Native SAI PDM | Implemented and simulated; needs an external directly connected PDM microphone for hardware validation |
| Optional features | RTC calendar/alarms, deep-sleep wakeup, analog audio input and line output are outside this bring-up |

Additional validation remains for explicit BLE characteristic reads, USB
reconnect/suspend/resume/FS fallback, and optional modes listed below. These
are separate from the working core port. Absolute timer/clock frequency has
not been measured against an external reference. The audio noise investigation
is closed for this bring-up; its findings are recorded in the loopback section.

## BLE validation projects

Import the projects below from `exemples/<project>/ioc`. They link the common
application sources, the same WBA65 library and the same two ST archives as
the hardware-tested BleAdvertiser. Build the library and application with
matching Debug or Release configurations. BleAdvertiser and BleSecurityDemo
are hardware validated. Central scan/connect/discovery/notification/reconnect
and the OLED BLE examples also have hardware results recorded below. Keep
per-example validation separate; a successful central connection does not
establish explicit characteristic-read coverage.

All use USART1 (DevNo 1), PA8 RX / PB12 TX, on the first ST-LINK virtual COM
port, 8N1 without flow control. Board headers contain mappings only.
Application entry is the shared source's standard `main()`.

| Project | Shared source | UART baud | Purpose |
|---|---|---|---|
| UartBleDemo | uart_ble.cpp | 1000000 | Open-link peripheral, BlueIO UART writes and notifications |
| BleIntrfPrbsTx | bleintrf_prbs_tx.cpp | 1000000 | BtIntrf PRBS notification stream, advertised name BlePrbs |
| BleCentralScanDemo | ble_central_scan.cpp | 1000000 | Advertising reports, device names and RSSI |
| UartBleCentral | uart_ble_central.cpp | 1000000 | Find UARTDemo, connect, discover its service and CCCD, subscribe and exchange UART data |
| BleSecurityDemo | ble_security_demo.cpp | 1000000 | LE Secure Connections, MITM, Numeric Comparison, bonding and protected UART service, advertised name BLESec |

UartBleCentral sets `BLE_SC_METHOD=0` in both configurations for the first
open-link test against UartBleDemo. Security belongs to the stack; this does
not change the common example's security selection on other boards.
BleSecurityDemo selects LE Secure Connections with MITM and DisplayYesNo.
Numeric Comparison uses the UART confirmation described below.

The UART peripheral/security examples map their optional UART-toggle button
to the already-tested external input PC13 (Arduino D4) with EXTI13. Leave it
open during data tests; momentarily grounding it toggles the UART. The DK1
joystick is analog and is not used as a GPIO button.

Hardware sequence:

1. Run UartBleDemo and connect to UARTDemo with an external BLE central.
   Discover the BlueIO UART service, subscribe to its notify characteristic,
   send UART bytes and receive them over BLE; write the BLE characteristic
   and verify UART output. Disconnect and reconnect.
2. Run BleIntrfPrbsTx, subscribe, and check the received PRBS stream.
3. Run BleCentralScanDemo and verify names/RSSI from known external advertisers.
4. Run UartBleCentral with an external IOsonata UARTDemo peripheral.
   Verify connection, service/characteristic/CCCD discovery, subscription,
   both transfer directions and automatic scan/reconnect after disconnect.
   This example does not establish characteristic-read coverage.
5. Run BleSecurityDemo; test pairing, protected data transfer, disconnect,
   reconnect and bond reuse after reset. Record unsupported security modes.

Maintainer hardware results on October 17, 2026: GPIO output/input and EXTI
work; UART PRBS TX at 1 Mbaud reports about 100139 B/s and loopback about
67150 B/s with zero errors; LPTIM and TIM callbacks were tested at 100 ms
and 1000 ms without an external frequency reference. Advertising and counter
updates pass on WBA65. BleSecurityDemo is hardware validated as of October 18,
2026. Central scanning, connection, UART service discovery, notification data and
scan/reconnect are hardware validated. Explicit characteristic reads remain
unvalidated.
Earlier sections below retain the compiler and emulator test results.

## Crypto hardware validation

STM32WBA65I-DK1, October 18, 2026: **51 passed, 0 failed**.

The WBA crypto engines in `../src/crypto_stm32wba.cpp` use the RNG, AES and
PKA peripherals. The hardware test passed:

- Engine construction and AES/P-256 self-tests.
- RNG draws, odd-length buffer bounds, a 4 KB sample distribution check and
  the source's security-grade capability flag.
- AES ECB, CBC and CTR known-answer tests; CTR carry, wrap and partial blocks;
  invalid block lengths and key-usage rejection.
- CMAC, CCM and GCM known-answer tests; authenticated decryption rejects bad
  tags and clears the output.
- AES ECB/CBC/CTR/CMAC/CCM/GCM comparisons against software, 200 random rounds.
- P-256 public keys and ECDH shared secrets; consumed-key handling and rejection
  of invalid peer points and private scalars.
- ECDSA signing, verification in both hardware/software directions, and
  rejection of modified signatures and hashes.
- P-256 public-key, shared-secret and signature comparisons, 8 random rounds.

P-256 scalar multiplication, mean of 8: **31072 us** on the engine and
**188099 us** in software (6.05 times faster).

These results cover the standalone crypto engines. The ST BLE adapter uses the
AES and PKA engines. On the DK1, BleSecurityDemo paired with numeric comparison
and reconnected encrypted from the stored bond after reset. The prompt took
197 ms in the recorded run; reconnect encryption took 45 ms. The adapter also runs on the instruction
set emulator (`tests/stm32wba/run_bt_crypto.py`).

## USB CDC hardware validation

STM32WBA65I-DK1 native USB (CN5), October 18, 2026:

| Application | Build | Result |
|---|---|---|
| UsbCdcPrbsTx | Debug | Approximately 194.5 kB/s |
| UsbCdcPrbsTx | Release | Approximately 649 kB/s |
| UsbCdcLoopback | Release, 60 seconds | PASS: 72094720 bytes sent and received, 0 errors, 0 pending |

Loopback averaged 1201554.01 B/s TX and 1201451.62 B/s RX. First RX was
3 ms after the test started. The longest TX wait was 130 ms and the longest
RX gap was 129 ms. The host received the banner after toggling DTR.

Enumeration and CDC TX/RX are hardware validated. Cable reconnect,
suspend/resume, explicit FS fallback and other USB classes remain untested.
The host log did not record negotiated USB speed. The serial baud argument
does not set native USB throughput. See [STM32 USB](../../USB.md) for the
driver's supported modes and test commands.

## Integration status

The IOC library includes IOsonata `ResetEntry.c`, the WBA65 interrupt
vector table, a shared system initializer with the 100 MHz clock setup,
shared GPIO configuration,
the shared STM32 UART driver (`ARM/ST/src/uart_stm32.cpp`) and the shared
STM32 timer driver (`ARM/ST/src/timer_stm32.cpp`, `timer_lptim_stm32.cpp`,
`timer_tim_stm32.cpp`). The vector table follows STM32WBA65xx interrupt
order; its timer vectors are weak aliases of `Stm32TimerVector`, which runs
the timer driver when the application uses it. The library is built for the FPU
with the hard float ABI; the system initializer enables CP10 and CP11,
installs the vector base and sets the core clock (see Core clock below). It
does not configure TrustZone.

The core port is hardware operational on STM32WBA65I-DK1. Use the status
table above for tested peripherals and the documented optional limitations.
The supplied linker layout assumes TrustZone disabled (TZEN = 0); a secure
application needs its own provisioning and memory partition review.

Use the WBA65 device definitions and interrupt mapping from a consistent
STM32CubeWBA release. Do not compile WBA5x startup or link with the WBA5x
1 MB/128 KB linker script. The STM32WBA Bluetooth adapter in `../src/`
uses the ST BLE middleware and the CubeWBA platform files, not the ST HAL. See
External middleware checkout and Bluetooth in the library.

## Software validation

The core startup, clock, timer, I2C, SPI, crypto, storage, ADC, PDM and I2S
regression runners are in `tests/stm32wba`. Generic display and audio tests
are in `tests/display` and `tests/audio`. They exercise production sources
against register/transport models; they do not establish electrical timing,
analog audio quality or physical power-interruption behavior. Each peripheral
section records its build, simulation and hardware evidence separately.

BLE applications link the ST archives after the application objects through
the project Libraries setting. Build the MCU library and application in the
same Debug or Release configuration.

## GPIO: Blinky

Start hardware validation with `exemples/Blinky/ioc`. It links the common
`exemples/misc/blinky.c` and uses the existing DK1 board map. Build the MCU
library and Blinky in the same Debug or Release configuration, then flash
Blinky through the configured debugger. No serial terminal is needed.

Expected sequence: both LEDs off, LD6 green (PD8) on for approximately 250 ms,
all off for approximately 250 ms, LD5 red (PD9) on for approximately 250 ms,
all off for approximately 250 ms, repeated. Both LEDs are active low. These
are software delays; this is GPIO output validation, not timer calibration.

The project uses nosys and does not require semihosting. Its board.h contains
only mappings. It does not configure UART, BLE, or a hardware timer. The DK1
joystick is an ADC resistor ladder. The external button mapping uses PC13,
Arduino D4 on CN10 pin 5, as an input with an internal pull-up and falling-edge
EXTI13. Wiring follows UM3462 Table 8.

Input/EXTI test:

1. Leave D4 disconnected and reset. The LEDs should alternate normally.
2. Momentarily connect CN10 pin 5 (D4/PC13) to CN9 pin 6 (GND).
3. Blinking should stop with both LEDs off after the current blink finishes
   (allow 500 ms). The common button callback sets `g_bBut1Pressed` true.
4. Remove the jumper and reset; blinking should resume. Repeat the test.

The example uses the interrupt callback, not input polling, to stop blinking.
This checks the pull-up and falling-edge interrupt path; it does not establish
rising-edge/both-edge behavior or the GPIO read API. The falling-edge EXTI
callback is hardware validated. The callback's existing printf uses nosys; no UART output
is required for the LED indication.

The common Blinky source, GPIO driver, ResetEntry, system initializer and
vector table were compiled and linked locally with the WBA65 I linker script
at -O0 and -Os using GNU Arm 14.3.1, with warnings treated as errors. Both
images ran in the emulator: GPIOD clock enabled, PD8/PD9 configured as outputs,
and the expected alternating BSRR set/clear sequence observed. The full MCU
library was not rebuilt for this check. The maintainer confirmed LED operation
on the DK1 on October 17, 2026. GPIO input/EXTI, UART TX/RX, timer callbacks,
BLE advertising and BleSecurityDemo have also passed hardware testing.

## UART example projects

`exemples/UartLoopback` (`exemples/uart/uart_loopback.cpp`) and
`exemples/UartPrbsTxTest` (`exemples/uart/uart_prbs_tx.cpp`) link
`IOsonata_STM32WBA65` from `lib/ioc` in the same Debug or Release
configuration and use `ldscript/gcc_stm32wba65_i.ld`. Build the library first.

Each `src/board.h` selects the board pin map with
`#define BOARD STM32WBA65I_DK1` (`ARM/ST/include/stm32_boards.h`): USART2,
DevNo 2, RX PA11 on Arduino D0 and TX PA12 on D1, AF3. UM3462 also names these
pins as the second ST-LINK virtual COM port. For USART1 on the first ST-LINK
virtual COM port (RX PA8, TX PB12) use `BOARD_VCP_DEVNO` and `BOARD_VCP_PINS`.

Both run at 1 Mbaud, 8N1, from the 100 MHz core clock. A character takes 1000
CPU cycles, so UartLoopback sets `UART_DMA_MODE` in its board.h and runs with
interrupts and DMA: RX on GPDMA1 channel 2 with the linked list ring, TX on
channel 3. UartPrbsTxTest uses the example defaults, DMA without interrupts,
one character per transfer (`BYTE_MODE`), starting with 0xFF followed by
`Prbs8()`.

The projects link `rdimon` semihosting like the F030 and L476 examples: run
them from a debugger with semihosting enabled.

Validation: the library and both projects were built in Debug and Release
from their `.project` and `.cproject` settings with arm-none-eabi-gcc 13.2.1, outside
IOcomposer. The four images were run in an instruction set emulator with a
USART2 and GPDMA1 model at 1 Mbaud: the loopback echoes in order with no lost
character, and the PRBS output matches `Prbs8()`. This does not replace a
hardware run on the Discovery Kit.

## Core clock

`SystemInit` (`ARM/ST/STM32WBAxx/src/system_stm32wbaxx.c`, run by ResetEntry)
sets the core clock once from `g_McuOsc`, following `HAL_RCC_OscConfig` and
`HAL_RCC_ClockConfig` of the ST HAL:

1. HSI16 with PLL1 off and the bus dividers cleared, the reset state.
2. HSE32 is started when `g_McuOsc.CoreOsc` is `OSC_TYPE_XTAL` or
   `OSC_TYPE_TCXO` at 32000000 Hz. If it does not start, or the frequency is
   another one, `g_McuOsc.CoreOsc` is set back to the internal RC and HSI16 is
   used. The default `g_McuOsc` is the internal RC for both clocks, so the
   default source is HSI16. The DK1 has a 32 MHz crystal and a 32768 Hz LSE; an
   application overrides `g_McuOsc` to use them (TimerTest does). The HSE trimming
   register is left at its reset value.
3. The core runs at `g_McuOsc.CoreFreq`: the fastest, 100 MHz, when it is 0,
   otherwise the fastest at or below it, or the slowest (1 MHz) when it is
   below all of them. The dividers are searched with the PLL input at 4 to
   16 MHz and the VCO at 128 to 544 MHz. At the same frequency the HSE32 wins,
   then no PLL, then the lowest VCO, then the lowest M. 100 MHz is M 4, N 25,
   R 2 from HSE32 (VCO 200 MHz), M 2, N 25, R 2 from HSI16. 32 MHz is HSE32 and
   16 MHz is HSI16, both direct.
4. Voltage scaling range 1 (above 16 MHz), then the flash wait states (0 up to
   32 MHz, 1 up to 64, 2 up to 96, 3 up to 100), then PLL1 on. The wait states
   also cover the HSI16 that runs until the switch, in the range of before and
   the range to come.
5. The switch goes through the PLL1R two step divider as the ST HAL does, then
   the divider is released. HCLK, PCLK1, PCLK2 and PCLK7 are not divided.
   HCLK5, the 2.4 GHz RADIO bus clock, is limited to 32 MHz in range 1:
   HPRE5 is set before the switch, divide by 4 (25 MHz) at 100 MHz. With a
   direct source HDIV5 keeps its reset value, divide by 2.

If PLL1 does not lock the clock stays on HSI16. Startup also stops clock
reconfiguration when HSI readiness, the switch back to HSI, PLL shutdown or
either voltage-ready acknowledgement times out. It leaves the current clock
running and updates SystemCoreClock instead of proceeding to an unsafe step.
`SystemCoreClockUpdate` applies the AHB divider to the stored clock.
`SystemCoreClockSelect` and `SystemLowFreqClockSelect` are not present.
`SystemPeriphClockSet` returns the configured shared bus rate for index 0
(PCLK1), 1 (PCLK2) or 2 (PCLK7).
`SystemPowerModeSet(SYSTEM_POWER_MODE_LOW_POWER)` divides HCLK by two and lowers
the APB prescalers one step, the flash wait states follow. `SystemSleep` is
Stop 1: the HSE32 and PLL1 start again on exit and the clock of before is
selected, on the HSI16 if the HSE32 does not come back.

Validation: `tests/stm32wba/run_clock.py` runs the setup in an instruction set
emulator with a model of the RCC, PWR, flash and BDCR1 registers that checks the
order of the steps, the PLL limits, the flash wait states against the frequency
and the range, the switch rules of the PLL1R divider, the fall back when HSE
does not start or has another frequency, the counted LSI1 and LSE requests,
the CoreFreq values, the Stop sequence and its restore (86 checks, including
cache enable, retention and preservation across clock changes, failed voltage
acknowledgements, a refused switch to HSI and a PLL that does not stop). It
does not model lock time. Not tested on hardware.

Startup enables the instruction cache in the direct-mapped mode used by
CubeWBA's throughput client and retains its RAM in Stop mode. A cache already
enabled by a boot loader or an earlier clock selection keeps its existing mode.
The NVM and DFU drivers invalidate enabled cache lines after flash changes.
Bluetooth startup reports the actual core frequency and cache enable state.
Flash prefetch remains enabled; it does not replace the instruction cache.

## TimerTest example project

`exemples/TimerTest` links `IOsonata_STM32WBA65` from `lib/ioc` and runs the
shared `exemples/timer/timer_test.cpp` on the eight timers (LPTIM1, LPTIM2,
TIM16, TIM17, TIM2, TIM3, TIM4 and TIM1) with the sDelay of the library. Output
on USART1 (PA8 RX, PB12 TX, AF7) at 1000000 baud 8N1 on the ST-LINK virtual
COM port. `src/board.h` declares the 32 MHz crystal and the 32768 Hz LSE, so the
core runs at 100 MHz from HSE32 through PLL1R. Not run on hardware yet.

## Timer example project

`exemples/TimerDemo` (`exemples/timer/timer_demo.cpp`) links
`IOsonata_STM32WBA65` from `lib/ioc` in the same Debug or Release
configuration and uses `ldscript/gcc_stm32wba65_i.ld`. Build the library
first. `src/board.h` selects `#define BOARD STM32WBA65I_DK1`: Timer DevNo 0,
LPTIM1, from the LSI at 32 kHz (`TIMER_DEMO_DEVNO` 1 for LPTIM2, 2 to 7 for
TIM16, TIM17, TIM2, TIM3, TIM4 and TIM1 at 100 kHz), trigger 0 every 100 ms
toggles LD6 (PD8), trigger 1 every 1 s toggles LD5 (PD9). The
demo prints on the first ST-LINK virtual COM port, USART1 DevNo 1, RX PA8 and
TX PB12, AF7, 1000000 baud 8N1, interrupt mode. It links `nosys`, not semihosting.
Expected output:

```
Timer 0 trigger 0: 100 ms
Timer 0 trigger 1: 1000 ms
Count = 100 ms, T0 = 100093 us, T1 = 0 us
Count = 200 ms, T0 = 100000 us, T1 = 0 us
...
Count = 1002 ms, T0 = 100000 us, T1 = 1001250 us
```

The first periods count from the start of the timer; the next ones are
100000 and 1000000 us at 32 kHz.

Validation: the library and the project were built in Debug and Release
from their `.project` and `.cproject` settings with arm-none-eabi-gcc 13.2.1,
outside IOcomposer. The images ran 3.3 s in an instruction set emulator
with an LPTIM1, LPTIM2, RCC and USART1 model that flags the LPTIM register
writes the reference manual does not allow (CFGR with the timer enabled;
DIER, ARR, CCR1, CCR2 with it disabled or before the previous write is
confirmed) and backup domain writes without DBP: no violation, the output
above, the counter extended across its wrap at 2.048 s, LPTIM2 and the LSE
crystal as well. With the first write after ENABLE lost, the DIER write made
again starts the timer. The same runs were made with the shared timer
driver, where the LPTIM vectors reach the driver through `Stm32TimerVector`.
`tests/stm32wba/run.py` runs the LPTIM driver source on the host with the
device header, `tests/stm32/run_timer.py` the TIM with a register model. The
TIM were not run in the emulator. This does not replace a hardware run.

The application linker layouts are now provided in `ldscript/`:

- `gcc_stm32wba65_i.ld`: 2 MB flash, 512 KB SRAM (STM32WBA65RIV7).
- `gcc_stm32wba65_g.ld`: 1 MB flash, 256 KB SRAM.

Each reserves two 16 KB flash NVM partitions at the upper end of its
variant's flash. The memory boundaries require verification against the
chosen ST secure/nonsecure image layout, option bytes, and radio firmware
reservation before flashing.

The shared GPIO implementation now supports input, output, alternate functions,
pull resistors, output type, pin speed, and atomic BSRR set/clear. GPIO EXTI0-EXTI15 now route callbacks by pin number; interrupt allocation uses
the fixed EXTI line matching that pin, and a line cannot be assigned to two
ports simultaneously. LED output and external input/EXTI are hardware validated.
Pull-resistor configurations and other interrupt edge modes were not tested separately.

The initial bring-up sequence is startup, GPIO, UART, Timer, then BLE.
Discovery Kit GPIO/USART wiring belongs in each example's `board.h`,
not in the library.

References: STM32WBA6 reference manual RM0515 and STM32CubeWBA:
https://github.com/STMicroelectronics/STM32CubeWBA

## I2C and example project

`ARM/ST/src/i2c_stm32v2.cpp` is the I2C driver shared by the STM32 families
that have the I2C v2 peripheral (WBA, L4, G4). The WBA instance table selects
the RCC bits, the interrupts and the GPDMA requests. DevNo 0 to 3 select
I2C1, I2C2, I2C3 and I2C4. I2C3 is on APB7, the others on APB1. The kernel
clock is PCLK. The timing register is computed from the requested rate
(100 kHz, 400 kHz, 1 MHz) and the rate set is the closest the dividers give.
An address probe in StartTx returns false when the device does not
acknowledge, as `i2c_scan.cpp` expects. Transfers longer than 255 bytes use
RELOAD. Error handling follows the ST HAL (`I2C_IsErrorOccurred`,
`I2C_Flush_TXDR`).

Master: polling, interrupt (`bIntEn`) and GPDMA (`bDmaEn`). The GPDMA
channels come from `gpdma_stm32wba.cpp`, which the UART shares, so UART and
I2C do not take the same channel. Slave: interrupt driven, one or two 7 bit
addresses, with the read and write request events of the other IOsonata I2C
slaves.

A master transfer of the I2C and SPI drivers is synchronous in every mode:
`TxData` and `RxData` return the count of bytes moved when the transfer is
done, and the master reports no `DEVINTRF_EVT_COMPLETED`. With `bIntEn` each
wait of the transfer waits for the bus or GPDMA channel interrupt; the
handler masks the interrupt and tells the wait, which reads the flags as in
polling mode. The application sets the interrupt priority: a transfer is not
called from an interrupt handler of the same or a higher priority than the
bus and its GPDMA channels.

Limits: 7 bit addresses only, no general call. In slave mode a GPDMA channel pair moves the data of a request into the buffer that the application installs from the request event; bytes past the buffer are dropped on a write and read as 0xFF on a read.

`exemples/I2CScan` (`exemples/i2c/i2c_scan.cpp`) scans the bus on the board
I2C of `STM32WBA65I_DK1`: SDA PB1, SCL PB2, AF4 (Arduino D14 and D15). These
pins match the ST board support package for the DK1 (I2C1, SCL PB2, SDA PB1,
AF4). The scan result is printed on USART2 through the UART retarget.

`exemples/I2CMasterSlave` (`exemples/i2c/i2c_master_slave.cpp`) runs the master
on I2C1 and the slave on I2C2 of the same chip, AF4. Master SDA PB1 (D14) and
SCL PB2 (D15), slave SDA PB11 (D9) and SCL PB10 (D13). Wire D14 to D9 and D15
to D13 (UM3462 table 8), the same wires as SPIMasterSlave uses. D13 also drives LED3 through R42, so use 4.7k
external pull-ups to 3.3V on the slave bus or remove R42. PB13 and PB14 (D3 and
D5) cannot be used: SB24 and SB22 tie them to the audio codec signals (a
hardware run showed PB13 held low). One run tests the master in polling,
interrupt, DMA and DMA with interrupt mode against the slave in interrupt and
DMA mode (8 combinations) and prints a summary line. `I2C_TEST_MASTER_MASK` and
`I2C_TEST_SLAVE_MASK` in `board.h` restrict the set.

Validation: the driver is checked by `tests/stm32wba/run_i2c.py` in an
instruction set emulator with an I2C model and a GPDMA model (75 checks: polling,
interrupt, DMA, slave in interrupt and DMA mode). In the interrupt runs the
emulator runs the I2C1 and GPDMA1 channel vectors of the enabled flags, and
checks that each wait ends on its vector and that the handler leaves its
interrupt masked. On the DK1 the I2CScan example found the codec at 0x1A,
and the I2CMasterSlave example passed all 8 combinations in one run: the master
in polling, interrupt, DMA and DMA with interrupt mode against the slave in
interrupt and DMA mode (I2C1 to I2C2, 100 kHz). That run was made with the
earlier master driver, which completed an interrupt transfer from the
handler. The synchronous master (Nov. 26, 2026) is not run on hardware yet.

## SPI and example project

`ARM/ST/src/spi_stm32.cpp` is the SPI driver for the STM32 families with the
SPI peripheral that has CFG1, CFG2 and TSIZE (WBA; the same IP is in the U5,
H5 and N6). DevNo 0 to 2 select SPI1, SPI2 and SPI3. SPI3 is on APB7, SPI1 on
APB2, SPI2 on APB1. The kernel clock is PCLK. The rate is the closest the MBR
divider gives (2 to 256), and the rate set is returned. The data size is 4 to
16 bits, one byte per item up to 8 bits and two bytes per item above.

Master: each TxData or RxData call is one hardware transfer, in chunks of up
to 65535 items, as `HAL_SPI_TransmitReceive` does. The chip select is a GPIO
of the pin map (index `SPI_CS_IOPIN_IDX` and up), low from StartTx or StartRx
to StopTx or StopRx, so it stays low between the command and the data of a
read. With `SPICSEL_MAN`, or no chip select pin in the map, the application
drives it. Receive clocks out `DummyByte`. Polling, interrupt (`bIntEn`) and
GPDMA (`bDmaEn`, shared with the UART and I2C through `gpdma_stm32wba.cpp`).
A master transfer is synchronous in every mode, see the I2C master above.

Slave: interrupt driven, with or without DMA. The fourth pin of the map is the
NSS pin, used by the hardware. Each frame is announced by
`DEVINTRF_EVT_STATECHG` (give the buffers with `SetSlaveRxBuffer` and
`SetSlaveTxData`, index 0) and ended by `DEVINTRF_EVT_COMPLETED` with the byte
count, or -1 after an overrun or a frame longer than the receive buffer. The
`DummyByte` follows the transmit data. The frame ends when NSS goes inactive:
the peripheral raises no EOT for it while the transfer size is open, so the
driver watches the NSS pin (an EXTI line, DevNo of the pin number) and also
accepts the EOT flag. The EXTI line of the NSS pin must be free. While the
transmit FIFO is empty TXC stays set and EOTIE raises the interrupt for it, so
the handler puts one underrun item in the FIFO each time TXC is set with no
data left.

Limits: `SPIPHY_NORMAL` only. The families with the older SPI registers (F0,
F4, L4, G4) keep their own SPI files.

`exemples/SPILoopback` (`exemples/spi/spi_loopback.cpp`) runs the four SPI
modes with MOSI wired to MISO: SPI2, AF5, SCK PB10 (D13), MISO PA9 (D12), MOSI
PC3 (D11), chip select PB9 (D10) as a GPIO (UM3462 table 8). Wire D11 to D12. The AF numbers come from the ST pin
data for the STM32WBA65RI, and the ST board support package does not use
these pins (it uses SPI3 on PA0, PA1, PB8 for the LCD and EEPROM). The result
is printed on USART1, the first ST-LINK virtual COM port (PA8 RX, PB12 TX,
AF7, which matches the ST board support package).

`exemples/SPIMasterSlave` (`exemples/spi/spi_master_slave.cpp`) runs the master
on SPI3, AF6, and the slave on SPI2, AF5, on the Arduino pins of UM3462
table 8. Master: SCK PA0 (A5), MISO PA1 (A3), MOSI PC3 (D11), chip select PA10
(D8, a GPIO). Slave: SCK PB10 (D13), MISO PA9 (D12), MOSI PB0 (D6, also drives
LED3), NSS PB9 (D10). Wire A5 to D13, D11 to D6, A3 to D12 and D8 to D10.
One run tests the master in polling, interrupt, DMA and DMA with interrupt mode
against the slave in interrupt and DMA mode, in each SPI mode, with frames of 1,
16 and 129 bytes (`SPI_TEST_MASTER_MASK`, `SPI_TEST_SLAVE_MASK` and
`SPI_TEST_MODE_MASK` in `board.h` restrict the set).

Connectors (MB2143 schematic, checked on the DK1): CN8 pin 9 is D15 and pin 10
is D14, pins 1 to 6 are D8 to D13; CN10 pins 1 to 8 are D0 to D7; A3 and A5 are
CN11 pins 4 and 6. UM3462 table 8 lists D15 and D14 on pins 10 and 9, the
opposite of what the DK1 did. The I2CMasterSlave example adds D14 to D9
(CN8 10 to CN8 2) and needs D15 to D13 (CN8 9 to CN8 6) for SCL, while the SPI
example needs A5 to D13 (CN11 6 to CN8 6) for SCK. Two wires cannot share the
D13 socket, so one wire stays on CN8 6 and its other end moves between CN11 6
(SPI) and CN8 9 (I2C). The other five wires stay for both examples. The SPI wiring before this change used the SPISoft master on
other pins (SCK PB2, MOSI PB0, MISO PC13) and passed on the DK1 in all four SPI
modes with the slave in interrupt and in DMA mode.

Validation: `tests/stm32wba/run_spi.py` runs the driver in an instruction set
emulator with a model of the SPI registers, the GPDMA channels and the chip
select pins (68 checks: polling, interrupt, DMA, slave, a receive FIFO overrun
check and the 70000 byte chunking). In the interrupt runs the emulator runs
the SPI1 and GPDMA1 channel vectors of the enabled flags, and checks that each
wait ends on its vector and that the handler leaves its interrupt masked.
Hardware: SPIMasterSlave passed all 8 combinations on the DK1 (SPI3 master in
polling, interrupt, DMA and DMA with interrupt against the SPI2 slave in
interrupt and DMA mode), in all four SPI modes with frames of 1, 16 and 129
bytes, TX and RX. The 500000 Hz request ran at 390625 Hz (kernel clock divider).
Earlier runs with the SPISoft master also passed. SPILoopback is not tested.
These runs were made with the earlier master driver, which completed an
interrupt transfer from the handler. The synchronous master (Nov. 26, 2026)
is not run on hardware yet.

## Build dependency

The WBA65 device header is `../include/stm32wba65xx.h` in this repository.
The library and example include paths find it before the STM32CubeWBA paths.
The library build needs the `external/Fusion` checkout made by the IOsonata
installer for `att_xiot_fusion.cpp`, and the `external/STM32CubeWBA` and
`external/stm32-mw-wpan` checkouts for the Bluetooth sources (see External
middleware checkout). The shared system module sets the core clock to 100 MHz,
see Core clock.

The existing `gcc_arm_flash.ld` calls IOsonata `ResetEntry` and places
`__Vectors` in `.ivector`. Do not link the STM32CubeWBA GCC startup module
in the same image or two startup/vector definitions will conflict.

## External middleware checkout

The ST Bluetooth link layer is a closed library. Its platform files (`bleplat.c`,
`linklayer_plat.c`, `power_table.c`) are ST sources under the ST license, so
they stay in the ST repositories and are not copied into IOsonata. The library builds them from the
STM32CubeWBA checkout.

The IOsonata clone scripts in `Installer` clone both repositories at matching
versions, next to the other `external` repositories:

- `external/stm32-mw-wpan` at tag `v2.11.0` supplies the BLE host and controller libraries and headers.
- `external/STM32CubeWBA` at tag `v1.11.0` supplies the BLE platform sources and utilities.
  The standalone ST comparison client also uses Cube's HAL, CMSIS device and WPAN submodules.

To clone both SDKs for the library and the comparison client by hand:

```sh
cd ~/swdev/external
git clone --depth=1 --branch v2.11.0 https://github.com/STMicroelectronics/stm32-mw-wpan.git
git clone --depth=1 --branch v1.11.0 --filter=blob:none --sparse https://github.com/STMicroelectronics/STM32CubeWBA.git
cd STM32CubeWBA
git sparse-checkout set --skip-checks Projects/Common/WPAN Utilities Drivers/CMSIS \
  Drivers/STM32WBAxx_HAL_Driver Middlewares/ST/STM32_WPAN \
  Projects/NUCLEO-WBA65RI/Applications/BLE/BLE_p2pServer \
  Projects/NUCLEO-WBA65RI/Applications/BLE/BLE_DataThroughput_Client
git submodule update --init --depth=1 -- Drivers/CMSIS/Device/ST/STM32WBAxx \
  Drivers/STM32WBAxx_HAL_Driver Middlewares/ST/STM32_WPAN
```

The library defines `PHY_40nm_3_40_a` and `BLE_STACK_BASIC_PLUS=1` and takes the
link layer configuration from `ll_cmd_lib/config/ble_basic_plus`, so the headers
match the Basic Plus link layer library (extended advertising included).

## Bluetooth adapter status

The WBA65 library and all 15 managed BLE example projects build in Debug and
Release against CubeWBA v1.11.0 and WPAN v2.11.0. Hardware validation of this
pair is pending. The advertising and security results from October 18 used the
earlier SDK.

The Basic Plus controller now uses an application-supplied, word-aligned buffer.
The port uses ST's `BLE_LL_BUFFER_SIZE` with the options passed to `BleStack_Init`.
The default reserves one state machine per connection and one for the advertising set.

The stack headers have no `extern "C"` guard, so the adapter includes them
through `include/bt_wba_stack.h`.

How the adapter works with the 1.11.0 stack:

- The host stack hands events to `BLECB_Indication`. The adapter copies each
  event into a ring of 8 slots and handles it from the Bluetooth event queue
  (`BtEvtQue`), because no stack function may be called from inside
  `BleStack_Process`.
- `BleStackCB_Process` and `HostStack_Process` are defined in `bt_app_stm32wba.cpp`
  and run `BleStack_Process` from the event queue. Do not build the Cube
  `host_stack_if.c`.
- The 1 second timeout check uses a periodic ST controller software timer.
  The millisecond clock reads `ll_intf_get_aligned_us_now`, extends counter wrap,
  and applies the returned conversion factors. The Cube RTC timer server and
  System Clock Manager are not used. Bluetooth reserves no IOsonata LPTIM.
- `BtAppCfg_t::TxPower` is in dBm and is mapped to the closest PA level of the
  table in the STM32WBA BLE Wireless Interface document, and is always set:
  0 is 0 dBm (PA level 0x19, -0.3 dBm), as on the other ports. Without the
  call the ST stack would use its maximum level (+10 dBm with power table 0).
- The public address, identity root and encryption root are written to the
  stack at start. The default (`BtAppWbaIdentityGet`, weak) derives them from the
  chip unique number, so each chip has its own address, but the two keys are not
  secret. An application that bonds should override it.
- LE Enhanced Connection Complete, advertising reports and extended advertising
  reports are handled. A central or peripheral with `MaxMtu` above 23 starts the
  ATT MTU exchange.

Discovery retries only temporary ST command-admission failures (busy, pending
or insufficient resources). A failed asynchronous procedure or permanent command
error stops the attempt, logs the status and clears the partial cache. It does
not call the successful discovery callback; an explicit `BtAppDiscoverDevice`
call can start another attempt. Response data is accepted only in its active
discovery phase. The event router validates payload lengths before dispatching
completion, security and attribute-modified events. Vendor service and
characteristic UUIDs retain their 128-bit base in the generic fixed UUID table;
table exhaustion fails discovery. Only descriptors with the Bluetooth SIG base
can populate standard descriptor handles such as the CCCD.

GATT server registration reserves the descriptors ST adds for broadcast and
extended properties, and removes a partially registered service on failure.
LESC characteristics require Secure Connections even when optional legacy
pairing is enabled. Attribute-write callbacks receive each fragment's byte
offset without ST's continuation flag. TX-pool availability wakes blocked
Bluetooth interfaces and DFU senders without consuming notification completions.

Advertising reconfiguration first stops the active set and refuses to continue
if that stop fails. Intervals are clamped to the ST command range. Central scan
and connect honor public or static-random addressing; unsupported privacy modes
are refused. The static-random address is derived from the configured public
identity, so existing bonds made while the port ignored that selection may need
to be paired again.

The default ST bond cache is 384 64-bit words (3072 bytes). PDS initialization
checks that two images and record/collection overhead fit an erase sector.
Shorter saves remove unused chunks from the inactive bank in descending order,
so interrupted deletion leaves a contiguous prefix. A stored image larger than
the configured cache refuses Bluetooth initialization without erasing the image.
Build overrides must fit the actual NVM geometry. Host tests exercise full-size
saves, shrinking images and power loss; target flash validation of these changes
is still pending.

AES and PKA instances share a per-peripheral operation lock and keep the clock
enabled until the last enabled instance releases it. Private-only PKA import
avoids an unused public-key multiplication, and failed Bluetooth PKA operations
wipe retained input. These changes pass host ownership and AES adapter tests;
concurrent application crypto and pairing still need hardware validation.

Radio startup reads the newest index-zero HSE trim record from OTP using the
CubeWBA record layout, or applies Cube's 0x0C default when absent or invalid.
OTP reads and register masking are host tested; radio validation remains pending.

Platform layer under the stack:

`src/bt_wba_platform.cpp` supplies the functions that the stack and the link
layer library call, so a build does not need the Cube HAL, sequencer, timer
server, RTC, memory manager or flash manager:

- `HAL_NVIC_*` and the radio baseband clock: NVIC and RCC registers.
- `UTIL_SEQ_RegTask` and `UTIL_SEQ_SetTask`: the tasks run from `BtEvtQue`.
- `BLE_TIMER_Start` and `BLE_TIMER_Stop`: 8 fixed software slots driven by one
  ST controller one-shot timer (`os_timer_*`). A second controller timer drives
  the periodic timeout checks. Both objects are reserved once from the fixed
  controller pool. Expiry callbacks run from `BtEvtQue`, with queue refusal
  retried. Host tests cover deadlines, cancel/restart, pool/arm refusal and
  counter wrap. The DK1 completed both 60-second PRBS trials with LSE and
  controller timers: 72195 B/s at 1M and 99850 B/s at 2M, with zero PRBS errors
  and zero application queue drops. The 2M eight-notification target remains
  unmet (6.138 notifications per 15 ms).
- `HW_RNG_Get` and the RNG clock requests: RNG peripheral, HSI16 kernel clock,
  polled.
- `BAES_*`: the IOsonata `CryptoWbaAes` engine (AES peripheral, polled). Only
  ECB encrypt, CMAC and CCM are provided, which is what the stack calls. A call
  that arrives while the AES block is busy, a radio interrupt during a task
  level CCM for example, runs on `CryptoSoftAes` for that call. The host test
  vectors (FIPS-197, RFC 4493 and RFC 3610 packet vector 1) pass.
- PKA controller hooks (`PKACTRL_CB_Process`, mutex, semaphore, `PKA_IRQHandler`).
- The link layer system hooks of the Cube `ll_sys_if.c`: `ll_sys_config_params`
  and `ll_sys_reset` (radio low ISR mode, sleep timer clock source from RCC
  RADIOSTSEL, sleep clock accuracy, LSI1 calibration, scheduler margins,
  temperature sensor, power table), `ll_sys_bg_process_init` and the
  background process scheduling (the link layer task of the sequencer above),
  and `ll_sys_bg_temperature_measurement`. They are calls into the link layer
  library; RADIOSTSEL is the only register read. `tests/stm32wba/run_ll_sys.py`
  builds the Cube file from the STM32CubeWBA checkout and these functions
  against the same mocks and compares the calls for each sleep timer clock,
  with and without `DEBUG`. The CTE and profile statistics functions of the
  Cube file have no caller and are not provided.
- `SCM_HSE_WaitUntilReady`, `scm_*` for the radio clock. Cube's `RTDebug.c` supplies the debug signals with GPIO tracing disabled.

`app_conf.h` enables temperature-based calibration when the initial sensor
reading succeeds. `TempSTM32WBA` reads VREFINT and the internal temperature
input through IOsonata's ADC channel API, compensates for supply voltage,
and applies the factory 30 C / 130 C calibration. It borrows an idle ADC4
owner and restores its channels, resolution and unread samples. ADC and
sensor calls are main-loop polling operations, not interrupt operations.
A busy converter or failed reading is not reported as a temperature. If the
initial reading fails, the link layer retains periodic calibration. No ST
ADCCTRL or TEMPMEAS module is used. The RNG, timer, sequencer
and PKA hooks are exercised by the BLE examples. Host tests cover timer
admission/queue failures, AES fallback and PKA input cleanup. Peripheral fault
injection and concurrent application crypto with pairing remain hardware work.

Cube sources that remain in a Bluetooth build (all from the STM32CubeWBA 1.11.0
package and the WPAN middleware commit fbcadc76):

- Project Target files `bleplat.c` (it includes `ble_wrap.c`, so do not compile
  that one), `linklayer_plat.c`, `power_table.c`. Take them from the BLE only
  project (BLE_p2pServer), not from the audio projects. `ll_sys_if.c` is not
  built: `bt_wba_platform.cpp` provides its functions (see below).
- `link_layer/ll_sys/src/ll_sys_startup.c`, `ll_sys_intf.c`, `ll_sys_cs.c`,
  `ll_sys_dp_slp.c`.
- Libraries `ble/stack/lib/stm32wba_ble_stack_full.a` and
  `link_layer/ll_cmd_lib/lib/LinkLayer_BLE_Basic_Plus_V3_0.a`.

Build notes found while linking these with the adapter:

- Define `BLE_LL` for the link layer sources, or `ll_sys_ble_cntrl_init` is not
  compiled.
- The `bleplat.c` copy of `BLEPLAT_NvmStore` clashes with the adapter. Compile
  `bleplat.c` with `-DBLEPLAT_NvmStore=BleplatNvmStoreCube`.
- `bleplat.c` and `ble_wrap.c` need `-include cmsis_compiler.h` for
  `__PACKED_STRUCT`.
- Set `CFG_SCM_SUPPORTED` to 0 in `app_conf.h`.
- Link with `--gc-sections` and function sections.

The platform file also provides the `RADIO_IRQHandler` and `HASH_IRQHandler`
vectors the link layer uses (HASH is the software low priority radio
interrupt), and `BtWbaPlatformInit()`. It starts HSE32 and selects the radio
sleep timer clock before `BleStack_Init`: LSE when `g_McuOsc.LowPwrOsc.Type`
is not `OSC_TYPE_RC`, LSI1 otherwise. Without it the link layer stops on a
missing sleep clock source.

`src/bt_app_stm32wba.cpp` replaces the `AppWait` of `AppRun` once the stack is
initialized. Between radio events the link layer clears RADIOSMEN, so a sleep
stops the radio bus clock, and after the wake up the sleep timer register keeps
its value from before the sleep until the next sleep clock edge. The link layer
waits for that edge in its time reads only when the sleep is reported with
`LINKLAYER_PLAT_NotifyWFIEnter` and `LINKLAYER_PLAT_NotifyWFIExit`. `AppWait`
reports it as the Cube sleep mode entry does: interrupts masked, application
queue checked again, WFI, exit report, mask restored. Before that change the
port slept with WFE and never reported the sleep, so the link layer scheduler
could read the sleep timer from before the sleep at the start of a radio event.
`tests/stm32wba/run_app_wait.py` checks the order; the throughput effect needs
the DK1 BlePrbsRx run.

LE power control: the Basic Plus link layer (needed for extended advertising)
includes autonomous LE power control. The ST host sets its RSSI golden range
to -77 to -68 dBm on each HCI reset (`LECTRL_Reset`), and the link layer then
asks a peer that supports LE power control to lower its TX power until the
received level is in that range: 30 dB or more for a peer at short range. The
DK1 BlePrbsRx and ST throughput client runs against the nRF52840 SDC peer,
which supports LE power control, were about 10% slower with Basic Plus than
with Basic, with packets lost in bursts. After `BleStack_Init` the port writes
`CFG_BLE_RSSI_GOLDEN_RANGE_MIN`/`MAX` from `app_conf.h` (default -100 to
+20 dBm) with `ACI_HAL_WRITE_CONFIG_DATA`, so no request is made and the peer
keeps its power, as with the other IOsonata Bluetooth ports. A project that
wants the ST behavior defines the two values as -77 and -68.
`tests/stm32wba/run_golden_range.py` checks the written range.

## Bluetooth in the library

The Debug and Release configurations of `lib/ioc` include everything the ST
Bluetooth stack needs, so an application project links the library and the two
ST prebuilt archives and holds only its own sources:

- the adapter sources `bt_{app,adv,scan,gap,gatt,smp_bond,pds}_stm32wba.cpp` and
  `bt_wba_platform.cpp`. The configurations exclude the HCI versions
  `bt_{adv,gap,gatt,scan}_hci.cpp`, which define the same functions;
- `nvm_stm32.cpp` for the bond storage;
- `src/bleplat_wrap.c`, which renames the Cube `BLEPLAT_NvmStore` and includes
  `bleplat.c`, so no per file compiler option is needed;
- the Cube and WPAN platform files `linklayer_plat.c`, `power_table.c`, `RTDebug.c` and
  the WPAN `ll_sys_startup.c`, `ll_sys_intf.c`, `ll_sys_cs.c`, `ll_sys_dp_slp.c`, found
  through the `external` folder (see External middleware checkout);
- `src/bluetooth/bt_wba_pka.cpp`, which answers the P-256 key requests of the
  stack (public key and Diffie-Hellman) with the IOsonata `CryptoWbaPka` engine
  (PKA peripheral, polled). The Cube PKA controller (`pka_ctrl.c`, `hw_pka.c`,
  `hw_pka_p256.c`) is not built. The operation runs in the event queue
  context;
- the headers `include/app_conf.h`, `app_common.h`, `app_entry.h`, `scm.h`, `utilities_conf.h`,
  `common_wpan_conf.h` and `main.h`. The ST platform files include them by
  name. They are written for IOsonata (MIT) and define only what the built
  files use: the radio and PKA interrupt numbers and priorities, the link
  layer task identifiers and the power table selection. They are not
  copies of the ST BLE_p2pServer files, which are under the ST license;
- in place of the ST HAL, the headers `include/stm32wbaxx_hal.h`,
  `stm32wbaxx_hal_conf.h` and `stm32wbaxx_ll_rcc.h`, also included by name.
  They hold only the HAL and LL items `linklayer_plat.c` uses, with CMSIS
  register access: the radio bus clock macros, the radio mode, voltage
  scaling, sleep timer clock source and HSE ready reads, the unique device
  number, the ST company ID, `assert_param` and the
  `HAL_NVIC_*` and radio baseband clock prototypes that `bt_wba_platform.cpp`
  implements. A Release build gives the same code as one with the ST HAL
  headers.

The configurations define `STM32WBA65xx`, `BLE_LL`, `IOSONATA_STM32_WBA`,
`PHY_40nm_3_40_a` and `BLE_STACK_BASIC_PLUS=1`, and pass
`-include cmsis_compiler.h` to the C compiler. They do not define
`USE_HAL_DRIVER`; IOsonata does not use the ST HAL.


## Bluetooth example project

`exemples/BleAdvertiser/ioc` is the IOcomposer project for
`exemples/bluetooth/ble_advertiser.cpp`. The project holds `ble_advertiser.cpp`
and `src/board.h` only. It links `IOsonata_STM32WBA65` from `lib/ioc/Debug`
or `lib/ioc/Release` (build the same configuration first) and the two ST stack
archives `stm32wba_ble_stack_full.a` and
`LinkLayer_BLE_Basic_Plus_V3_0.a` from `external/stm32-mw-wpan`.

Both Debug and Release configurations previously compiled and linked with
arm-none-eabi (Release about 234 KB code, 83 KB RAM). Advertising and counter
updates have since passed on hardware. The DK1 I2C
pins (PB1, PB2 AF4) and the VCP pins match the ST board support package. The SPI2
pins (PB10, PA9, PC3 AF5, CS PB9) and the second I2C and SPI pins of the
MasterSlave examples come from the ST pin data for the STM32WBA65RI and UM3462 table 8.

Remaining work: hardware validation of ADC-based radio temperature measurement and explicit BLE
characteristic-read tests.
The standalone crypto engines are hardware validated. The ST BLE adapter uses
them; pairing and a bonded reconnect ran on the DK1 with BleSecurityDemo.

## First hardware test of BleAdvertiser

1. Build the library project (Debug), then BleAdvertiser (Debug), flash the
   DK1 through the ST-LINK.
2. Open the first virtual COM port at 1000000 baud. The example prints the
   `BleStack_Init` result and advertising state through SysLog.
3. A phone scanner (nRF Connect or similar) should show the advertiser with
   manufacturer data that increments on the advertising timeout.
4. The sleep clock is LSI1 by default (`g_McuOsc` is RC). To use the 32.768 kHz
   crystal, define `MCU_OSC` in `board.h` as
   `{{OSC_TYPE_XTAL, 32000000, 20}, {OSC_TYPE_XTAL, 32768, 20}, false}`. If the
   crystal does not start, `BtWbaPlatformInit` falls back to LSI1.
5. If nothing is advertised, check in this order: HSE32 ready (`RCC->CR`),
   `RCC->BDCR1` RADIOSTSEL not zero, the RNG answering, and that the RADIO and
   HASH vectors are reached.


## BleSecurityDemo pairing

Both Debug and Release select LE Secure Connections with MITM and bonding
(`BTGAP_SECTYPE_LESC_MITM`), with DisplayYesNo capability. Legacy pairing
fallback is disabled. Open the ST-LINK USART1 VCP at 1000000 baud. Compare the
six-digit number printed there with the central's number; type `y` to accept
only when they match, or `n` to reject, and answer on the central as well.
UART confirmation bytes are consumed by the demo while a decision is pending.
The existing button confirmation used by other boards is unchanged.

Build the library and example in the same configuration. Security setup now
fails if ST rejects authentication requirements or IO capability. The maintainer
confirmed BleSecurityDemo hardware validated on October 18, 2026. The branch
includes the bonded reconnect fix. Rejection and other cases not explicitly
reported remain unvalidated. Use UartBleDemo for an open connection.

### Bonded reconnect after reset

Hardware validated on October 18, 2026:

- Fresh Numeric Comparison pairing succeeded and encryption was enabled.
- PDS saved 88 bytes with CRC `89681f20`.
- After reset, PDS restored 88 bytes with the same CRC.
- Peer lookup returned status `0x00`; encryption and pairing completed with
  status `0x00`, without another Numeric Comparison prompt.
- The initial prompt appeared 197 ms after the security request
  (7497 to 7694 ms). On reconnect, encryption was enabled 45 ms after the
  request (5622 to 5667 ms).

Hardware retest reported after the review fixes on October 18, 2026:
fresh Numeric Comparison pairing, a notification, reset and bonded reconnect
passed. nRF Connect reported mode 1, level 4 on fresh pairing and both
subsequent reconnects, without another Numeric Comparison prompt.

| Central log | Connected | Mode 1, level 4 | Elapsed |
|---|---|---|---|
| First reconnect | 18:01:06.968 | 18:01:07.017 | 49 ms |
| Second reconnect | 18:01:17.402 | 18:01:17.452 | 50 ms |

The first disconnect was reported as connection timeout; the second was a
local host disconnect. Both subsequent connections restored security. The
device log contains a second boot banner. Build configuration and exact
flashed commit were not recorded in the supplied log.

## Additional UART examples

The following projects link the existing shared sources under `exemples/uart`.
Import their `ioc` directories into IOcomposer and build the matching Debug or
Release configuration of `lib/ioc` first. All three select USART1 (DevNo 1),
PA8 RX / PB12 TX, through the ST-LINK VCP at 1000000 baud, 8N1, no flow control.
`board.h` contains only the board and pin mappings.

| Project | Shared source | Purpose |
|---|---|---|
| UartRetargetDemo | uart_retarget_demo.cpp | UART stdin/stdout with printf and scanf; type a word and press Enter to receive its echo |
| UartSlipPrbsTx | uart_slip_prbs_tx.cpp | Interrupt-driven UART transmitting 92-byte PRBS payloads with SLIP framing |
| UartSlipPrbsRx | uart_slip_prbs_rx.cpp | Interrupt-driven UART receiving SLIP frames and checking the decoded PRBS stream |

UartRetargetDemo deliberately routes both Debug and Release console I/O to
UART. The SLIP projects reserve UART for binary data and do not retarget stdio
to that stream. Debug links rdimon; Release links nosys. Debug console output
depends on the existing library stdio/semihosting configuration; if unavailable,
inspect `lcnt` in TX or `pkcnt` and `errcnt` in RX with the debugger.
Release provides no SLIP diagnostic console.

For a SLIP test, use a host SLIP/PRBS peer through the VCP, or a second board
running the complementary example with crossed TX/RX and common ground on
suitable exposed UART pins. Raw UART PRBS scripts do not decode SLIP framing.
The receive test should accumulate frames with zero PRBS errors. These new
projects compile and link in Debug and Release; hardware testing remains pending.

As of October 18, 2026, the maintainer reports BleSecurityDemo, TimerDemo,
SPI and I2C hardware validated. The I2C and SPI mode matrices above list the
tested configurations. Additional UART examples remain untested.

## Onboard OLED

`exemples/LCDConsoleDisplayDemo/ioc` builds the existing console display demo in Debug
and Release. It uses SPI3 (DevNo 2), SCK PA0 and MOSI PB8 at AF6, with CS
PE1, D/C PE0 and reset PE3. No external wiring is needed. Rebuild the
matching library first; its Eclipse project includes the generic driver.
The shared `exemples/display/console_display_demo.cpp` cycles font samples,
scrolling and orientation. Fonts too large for the panel are skipped.

The driver and demo build and link with Arm GCC 13.2.1 in both configurations.
SPI display-model tests pass at `-O0` and `-Os` with ASan/UBSan. The maintainer
confirmed that the console display demo works on the board. See [SSD1315 usage](../../../../docs/display/ssd1315.md).


## Analog joystick and OLED menu

`exemples/JoystickMenuDemo/ioc` links the shared
`exemples/display/joystick_menu_demo.cpp`. It uses the onboard OLED, the
analog joystick on PA3 (ADC4 input 6) and the green LED on PD8. Up/down
navigate; select toggles the LED or opens Level/About. Level uses arrows to
adjust a bar and select to return. Each press requires a release.

`AdcSTM32WBA` implements the generic AdcDevice API for software-triggered
single rounds in polling mode. Its initial support is intentionally limited:
external inputs 1..10, single-ended, unity gain, 6/8/10/12-bit resolution,
VREF+ supplied by the caller. Continuous conversion, interrupt, DMA, FIFO,
oversampling are not implemented. Internal VREFINT and temperature inputs are
selected through `AdcChanCfg_t::PinP.PinNo` using the WBA input constants.
Rebuild the matching Debug or Release MCU library first.

The example builds and links in Debug and Release. ADC register simulation
passes at -O0 and -Os, including failure recovery. The shared menu passes
scripted input and SPI OLED RAM tests under ASan/UBSan. On October 19, 2026,
the maintainer confirmed that the joystick example works on the board. See the [project instructions](exemples/JoystickMenuDemo/README.md).

## BLE scanner on the OLED

`exemples/BleScanDisplayDemo/ioc` enables the optional display in the existing
shared `exemples/bluetooth/ble_central_scan.cpp`. It lists four recently seen
advertiser addresses/names with RSSI values and bars. A name received in a
scan response updates the same entry; entries expire after ten seconds.
The timer queues a display refresh every 250 ms through AppEvt. No display
transfer is done in the timer interrupt or scan-report callback.

The board uses the working OLED SPI3 mapping and TIM16 (Timer DevNo 2),
while Bluetooth uses controller software timers. UART reports remain on the ST-LINK USART1 VCP
at 1 Mbaud. Rebuild the matching Debug/Release MCU library first. Both the
OLED and original UART-only scan projects compile and link. Display-model
tests cover device identity, name preservation, RSSI bars, expiry, clock wrap
and event queue saturation under ASan/UBSan. On October 19, 2026, the
maintainer confirmed that the combined BLE scanner and OLED example works
on the STM32WBA65I-DK1.


## BLE connection and security status on the OLED

`exemples/BleStatusDisplayDemo/ioc` enables the optional OLED view in the
shared `exemples/bluetooth/ble_security_demo.cpp`. The device advertises as
BLEStatus and keeps the existing LE Secure Connections MITM policy and
UART numeric-comparison confirmation. It shows waiting/connected state,
two link handles and peer addresses, and each link's current security level
through BtGapConnSecGet. A failed query shows unknown. During comparison,
the six-digit number appears on both OLED and UART; y/n on the UART accepts
or rejects it. Reconnecting from a stored bond uses the existing stack path.

The project uses the working OLED pins, TIM16 (Timer DevNo 2), a 16-entry
AppEvt queue and AppRun. A 250 ms timer queues display work; OLED transfers
and security queries run in application context. UART remains at 1 Mbaud.
Both this project and the original BleSecurityDemo compile/link in Debug and
Release. SPI OLED tests exercise peer state, live security levels, numeric
comparison and UART decisions, disconnect cleanup and queue saturation
under ASan/UBSan. On October 19, 2026, the maintainer confirmed that BleStatusDisplayDemo
works on the STM32WBA65I-DK1.


## Joystick stopwatch

`exemples/StopwatchDemo/ioc` enables JOYSTICK_STOPWATCH in the existing shared
joystick menu example. It starts on the stopwatch page: select starts or
pauses, right records a lap, left resets while paused, and up/down opens
the menu. Elapsed time continues while the menu is open. The original
JoystickMenuDemo remains a three-item menu when the option is absent.

The generic Timer API on TIM16 (Timer DevNo 2), requested 1 MHz, supplies
elapsed time. Display and ADC delays do not accumulate as stopwatch error.
The screen refreshes about ten times per second and stops at 99:59:59.99.
Both projects compile/link in Debug and Release. SPI OLED model tests pass
at -O0/-Os under ASan/UBSan, covering pause/resume, lap, guarded reset,
menu navigation, elapsed digits, delayed polling, ADC failure, timestamp
wrap and the display limit. On October 19, 2026, the maintainer confirmed that StopwatchDemo works
on the STM32WBA65I-DK1.
See the [project instructions](exemples/StopwatchDemo/README.md).


## Joystick countdown timer

`exemples/CountdownTimerDemo/ioc` uses the shared
`exemples/display/countdown_timer_demo.cpp` with the working joystick ADC,
SSD1315 OLED and TIM16 timer. Select starts/pauses; while paused, right adds
10 seconds, up/down adds/subtracts one minute, and left resets to the preset.
Changing the preset reloads the remaining time. The range is 00:10 to 99:59.
At expiry the display shows DONE and the green LED turns on; select restarts
the preset. Hardware timestamps preserve elapsed time through display/ADC
work and timestamp wrap. ADC read failures do not stop expiry handling.

Debug/Release compile and link checks pass. OLED model tests cover digits,
preset bounds, debounce, pause/resume, reset, expiry/LED, input failures and
clock wrap at -O0/-Os under ASan/UBSan. On October 19, 2026, the maintainer confirmed that CountdownTimerDemo
works on the STM32WBA65I-DK1. See the [project instructions](exemples/CountdownTimerDemo/README.md).


## Joystick Pong

`exemples/PongGame/ioc` links the shared `exemples/display/pong_game.cpp`.
It uses the onboard SSD1315 OLED, the PA3 analog joystick and TIM16 through
the existing SPI, ADC, Timer and display APIs. Up/down move the left paddle;
select starts, pauses/resumes and starts a new match after game over. The
right paddle is CPU controlled, rallies can accelerate, and the first side
to 9 points wins.

The game runs at a timer-paced 25 frames/s. Joystick selection is debounced,
a select held during startup is ignored until release, and an ADC read failure
stops player input without stopping the ball. Host-model coverage checks
movement, wall/paddle collisions, pause, input failure, scoring and restart at
-O0/-Os under ASan/UBSan. Hardware gameplay remains pending. See the
[project instructions](exemples/PongGame/README.md).


## Native SAI PDM microphone capture

`pdm_stm32wba.cpp` implements the existing `coredev/pdm.h` C API using
SAI1 block A and one channel from the shared GPDMA manager. No generic PDM
configuration or function signature changes. The portable filter is in
`audio/pdm_filter.h` and `src/audio/pdm_filter.cpp`. Rebuild the matching
Debug or Release MCU library to include the PDM driver and filter.

This captures a microphone wired directly to a SAI PDM input. The onboard
STM32WBA65I-DK1 microphone feeds the WM8904 codec, whose output reaches SAI
as audio samples. This native PDM driver does not initialize that codec or
implement its I2S capture path.

Supported configuration:

- One microphone pair on SAI1_D1, mono left/right or interleaved stereo.
- PDM pins use AF3. Clock routes are CK1 on PA1, PA9, PE2 or PG7, or CK2
  on PA6 or PE5. Data routes are D1 on PA2, PA10, PC3, PD5 or PE6.
  Select pins available on the MCU package and accessible on the board.
  The pin array is clock/output first, data/input second.
- HSI16 supplies the SAI clock. The driver selects the nearest PDM clock
  obtainable with dividers 1 through 63 and stores it in
  `PdmDev_t::CfgData.Freq`. Zero requests the 1 MHz default. For example,
  requesting 1.032 MHz selects 1 MHz; PCM rate is then 15,625 samples/s
  per channel, with the HSI oscillator's accuracy.
- Signed 16-bit PCM, native byte order, with 64:1 third-order CIC
  decimation. The CIC has no passband compensation or DC-removal stage;
  this is not a calibrated sound-pressure measurement.
  Only gain fields of zero are supported; other gain values fail Init.
- With `PDM_SMPLMODE_FALLING`, the first channel is the falling-edge
  microphone; RISING swaps the two edge streams. OpMode then selects the
  first/second channel or both.
- `bIntEn` selects interrupt notification or polling service. Both use DMA
  for continuous raw capture. There is no dependency on AppRun or AppEvt.

Use aligned caller-owned memory sized with
`CFIFO_TOTAL_MEMSIZE(blocks, pcm_bytes_per_block)`. A PCM block must contain
whole 16-bit samples, and whole left/right pairs in stereo. `NbSamples`
counts 16-bit values in a returned block, including both channels in stereo.
The driver owns four additional 512-byte raw DMA blocks and fixed filter
state; it allocates no heap memory.

Init claims SAI1 and a free GPDMA channel. It fails without disturbing a
different owner, an already clocked SAI1, invalid pins/buffers/modes, DMA
exhaustion or an HSI-ready timeout. Init enables the logical device;
Start begins capture. Enable after Disable allows another Start.
Stop discards queued/partial input and PCM. SetMode validates the new mode,
stops capture and requires a new Start; an invalid request leaves the
existing mode/capture intact. PowerOff releases the DMA channel and SAI1
clock and restores the prior SAI clock selection. HSI is kept available
for other MCU users. Reconfiguration uses PowerOff followed by Init.

The DMA interrupt publishes a finished raw block and starts another.
`DEVINTRF_EVT_RX_DATA` means raw input is available, so the callback should
wake or flag the application. Call `PdmGetSamples` repeatedly in application
context until it returns null. Each call converts at most one raw block
and returns as soon as a complete PCM block is available; even a one-sample
PCM buffer can be drained without losing the rest of a raw block. An
incomplete PCM block stays private. The returned pointer remains FIFO-owned
and must be consumed/copied before the next GetSamples call.

The first two SAI PDM frames are discarded on every Start, as required by
RM0515. On a DMA/SAI error, STATECHG signals stopped capture; exhausting the
raw queue reports RX_FIFO_FULL and stops rather than overwriting input
being filtered. GetSamples returns null after either failure. The application
can Start again to discard old data and reset the filters. In polling mode,
GetSamples services completion/error flags and must be called often enough
to keep the capture FIFO from overrunning. Keep the SAI/GPDMA clocks running
during capture; stop capture before a deep sleep that gates them. Lifecycle
calls and GetSamples have one application-context owner.

Validation:

- Driver and filter compile for Debug/Release; an application calling the
  PDM API links with the real shared GPDMA implementation.
- Cortex-M33 software/register simulation passes at -O0/-Os. It uses real
  CMSIS, PDM, CIC and CFifo code with the DMA transport modeled at the
  channel-manager API. Checks cover configuration, ownership, clock
  selection, mono/stereo/edge mapping, initial-frame discard, deferred
  PCM publication, tiny buffers, polling/interrupt service, raw queue
  exhaustion, DMA/SAI errors, HSI timeout, stuck-stop reset and restart.
- An independent finite FIR reference matches 2,560 PCM samples at each
  optimization under ASan/UBSan, including saturation, modulo wrap and reset.
- Physical PDM clock, microphone capture and sustained capture timing remain
  pending hardware validation.

Run the tests with:

```sh
python3 -m venv /tmp/iosonata-pdm-tests
/tmp/iosonata-pdm-tests/bin/pip install -r tests/stm32wba/requirements-pdm.txt
/tmp/iosonata-pdm-tests/bin/python tests/stm32wba/run_pdm.py
python3 tests/audio/run_pdm_filter.py
```

The emulation uses Unicorn 2.0.1.post1. Unicorn 2.1.4 misexecutes a Thumb IT
block in this optimized firmware; the same binary passes with the pinned
version. The runner rejects that version explicitly.

References: [RM0515](https://www.st.com/resource/en/reference_manual/rm0515-stm32wba6xxx-series-advanced-armbased-32bit-mcus-stmicroelectronics.pdf),
SAI PDM section and tables 422/423;
[DS14736](https://www.st.com/resource/en/datasheet/stm32wba65ri.pdf), AF3 table;
[board audio connections](https://github.com/STMicroelectronics/stm32wba65ri-dk1-bsp/blob/main/stm32wba65i_discovery_audio.c).


## I2S audio and onboard microphone

Import `exemples/I2sMicLevelDemo/ioc` and rebuild the matching Debug or Release
IOsonata library. The project links the portable example
`exemples/audio/i2s_mic_level_demo.cpp`. It records the onboard microphone
through WM8904 and SAI1, and shows peak amplitude, sample count and clipping
on the SSD1315. The bar spans -72 to 0 dBFS; the numeric peak is in dBFS.
This is a digital level meter, not a calibrated sound-pressure
measurement. The sample count should advance and the bar should respond to
speech or a finger tap near the microphone.

The board connections are:

| Signal | STM32WBA65I-DK1 connection |
| --- | --- |
| Codec control | I2C1 SDA PB1 / SCL PB2, AF4 |
| Codec address | 0x1A, seven-bit address |
| Microphone input | WM8904 DMICDAT2 |
| SAI1 SCK_A | PA7, AF13 |
| SAI1 FS_A | PC4, AF13 |
| SAI1 SD_B receive | PC5, AF13 |
| SAI1 MCLK_A | PE2, AF13 |

The example does not drive SD_A. SAI block A supplies the clocks and block B
receives the codec output. Board headers contain only pin/configuration
mapping. `Wm8904` is a generic `Device` accepting an injected `DeviceIntrf`
for control; PCM is read through the existing `I2S`/`DeviceIntrf` interface.
The codec driver supports DMICDAT1/2 capture, 16/24-bit I2S or justified
formats, gain from -71.625 to +17.625 dB in 0.375 dB steps, enable/disable,
reset and power off. Stereo headphone playback is also supported as described
below. Analogue capture and line-output playback are not implemented.

### WBA I2S operation

`ARM/ST/STM32WBAxx/src/i2s_stm32wba.cpp` implements DevNo 0 with SAI1 A
transmit/clock and synchronized B receive. It supports master/slave operation,
normal I2S, left/right justified data, 8/16/24-bit samples, and stereo or
left/right slot selection. All AF13 routes for these signals in DS14736
are accepted; choose routes present on the MCU package. A negative PortNo
omits SDI, SDO or MCLK. At least one data direction and both clock pins are
required. Slave mode expects externally supplied SCK_A/FS_A and reports the
configured frame rate; it does not measure that external clock.

Master mode uses a fixed MCLK/frame ratio of 256 and dividers 1 through 63.
When SYSCLK already runs from HSE32 or an HSE32-derived PLL, SAI reuses that
crystal-derived SYSCLK. The driver decodes the source before AHB division,
including HSEPRE and the PLL fractional divider. Otherwise it uses HSI16.
It does not reconfigure the CPU PLL. The selected source must remain stable
while audio runs. PowerOff restores the previous SAI clock selection.
Rate selects and returns the closest supported frame rate; zero selects the
16 kHz request. With HSI16 this returns **15,625 Hz** and 4 MHz MCLK. Use the
returned rate and `I2SDev_t::MClkFreq` to configure the codec.

Application samples are little-endian packed bytes: one, two or three bytes
per sample, and left then right in stereo. Transfer lengths must contain
whole selected-channel frames. FIFO memory must be four-byte aligned and
sized with `CFIFO_TOTAL_MEMSIZE(frames, frame_bytes)`. RX and TX buffers must
not overlap. Init divides the supplied memory into complete frames.

- Without a FIFO, receive/transmit use bounded synchronous polling. Receive
  without a FIFO is supported only with both interrupt and DMA disabled.
- FIFO receive is continuous while enabled. Rx copies completed frames and
  returns immediately, including zero when no frames are ready. It never
  publishes an incomplete frame or overwrites a frame being read.
- FIFO transmit returns the bytes queued. The peripheral transmits silence
  when the queue is empty. A positive return means accepted bytes, not that
  the last sample has left the pin. Transmit without a FIFO uses polling.
- `bDmaEn` uses dynamically allocated shared GPDMA channels for FIFO paths.
  DMA uses two fixed internal buffers per direction, in 32-frame transfers;
  receive memory must hold at least 32 frames. The interrupt rearms DMA and
  packs/unpacks at most 32 frames. No heap storage is used.
- `bIntEn` enables DMA/error interrupts, or hardware FIFO interrupts when
  DMA is disabled. With interrupts off, calls to Rx/Tx service the FIFOs and
  DMA flags. Poll often enough to avoid hardware overrun; polling does not
  create an autonomous background task.
- RX_DATA reports completed FIFO data. DMA TX_READY reports queue space
  after a transmit block, and TX_FIFO_EMPTY reports the queued block ending.
  Callbacks run in the service context, normally the interrupt. Defer slow
  processing and display work to the application. Do not change lifecycle,
  rate or ownership from a callback.

Init enables I2S. Disable stops both blocks/DMA and flushes both queues;
Enable restarts them. Reference-counted enables follow DeviceIntrf. Reset
clears an error, flushes queues and restarts if logically enabled. DMA,
clock/frame errors or RX overflow stop the stream and report STATECHG or
RX_FIFO_FULL. Rx/Tx then return zero until Reset or a fresh Init. PowerOff
releases SAI1 and DMA channels and restores the previous SAI clock selection.
Use one application-context owner for transfers and lifecycle. Reconfigure
with PowerOff followed by Init. Keep SAI/GPDMA clocks running during capture.

The shared `sai_stm32wba.cpp` owns SAI1_IRQHandler and arbitrates I2S versus
native PDM. These two modes cannot run simultaneously. The DMA manager
continues to own the GPDMA interrupt vectors and allocate channels alongside
UART, I2C and SPI.

The example disables capture during the codec's 100 ms bias settling delay,
then enables DMA capture. The codec driver stages and reads back its settings
with CLK_SYS_ENA cleared; it enables SYSCLK only after configuring the capture
path. This permits initialization before the audio interface starts MCLK.
WM8904 requires MCLK for ordinary control register access once CLK_SYS_ENA is
set; only the clock control register R22 remains accessible without MCLK.
Disable/PowerOff clear CLK_SYS_ENA before other writes, including after an
MCU-only reset. MCLK must be running for live gain changes after Enable.
The RX FIFO holds 1,024 mono samples. Main-loop
processing drains it and refreshes the OLED every 100 ms. A capture error or
500 ms without samples stops capture and displays an error.

Validation:

- Debug and Release builds compile the changed library sources and link
  I2sMicLevelDemo with the real GPDMA implementation and existing library
  objects. This is an incremental library build, not a clean rebuild of
  every library source.
- Cortex-M33 I2S simulation exercises production I2S, SAI ownership,
  DeviceIntrf and CFifo with modeled registers/DMA. It checks widths,
  packing, channels, RX/TX, polling/interrupt service, rate bounds,
  FIFO overflow, reset/restart, errors, allocation cleanup and receive-only
  capture. Both -O0 and -Os pass. Native PDM regression also passes.
- Generic codec tests run at -O0/-Os under ASan/UBSan, checking register byte
  order, routing, format, gain, lifecycle and each initialization write failing.
  The model enforces the missing-MCLK register restriction, including startup,
  restart and shutdown with MCLK stopped. Lost configuration writes are caught
  by readback before SYSCLK is enabled.
- The maintainer confirmed onboard microphone capture and the OLED level
  meter on October 19, 2026, after the codec clock-ordering fix. The maintainer also confirmed headphone
  tone playback and stereo routing on October 19, 2026. Sustained DMA
  timing under additional system load has not been measured.

```sh
# Same Arm toolchain and emulator environment as the PDM tests above.
/tmp/iosonata-pdm-tests/bin/python tests/stm32wba/run_i2s.py
python3 tests/audio/run_wm8904.py
```

References: [WM8904 Rev 4.1](https://statics.cirrus.com/pubs/proDatasheet/WM8904_Rev4.1.pdf),
[DS14736 AF13 routes](https://www.st.com/resource/en/datasheet/stm32wba65ri.pdf),
[ST board audio configuration](https://github.com/STMicroelectronics/stm32wba65ri-dk1-bsp/blob/main/stm32wba65i_discovery_audio.c).

## Stereo headphone tone demo

Import `exemples/I2sToneDemo/ioc`, rebuild the matching IOsonata library, and
build the example. Connect stereo headphones to the board audio jack.
`exemples/audio/i2s_tone_demo.cpp` repeats four one-second stages:

| OLED step | Left output | Right output |
| --- | --- | --- |
| LEFT 440 Hz | 440 Hz | Silence |
| RIGHT 880 Hz | Silence | 880 Hz |
| BOTH 660 Hz | 660 Hz | 660 Hz |
| SILENCE | Silence | Silence |

The example uses I2S DevNo 0, stereo 16-bit TX DMA and a 256-frame caller-owned
FIFO. PD5 AF13 carries SD_A to the WM8904 DAC input. SD_B is unused; the
microphone/ADC path is off. Control, MCLK/SCK/FS and OLED pins match the
microphone example. The OLED shows the step being queued; the FIFO adds a
small delay before those samples reach the jack.

The tones use a fixed sine table, a phase accumulator based on the actual
returned sample rate, and a 10 ms fade at each tone boundary. Sample peaks
are 4096 (about -18 dBFS), and headphone gain starts at -24 dB. The sequence
runs continuously, with one second of silence each cycle. A short Tx return
retains the remaining samples for the next call. Display drawing and sample
generation run in main; the DMA interrupt handles the output buffers.

`Wm8904Cfg_t` adds `bHeadphoneEn` and `HeadphoneGain`. Set `MicInput` to zero
for playback only, or select DMICDAT1/2 to enable capture as well. Keep MCLK
running throughout headphone Init/Enable: the charge pump, headphone PGAs and
DC servo need the codec clocks. The tone demo starts I2S TX with silence
before initializing the codec, and keeps those clocks running. Capture-only
initialization continues to support MCLK starting afterward.

Headphone startup holds the DAC muted and output shorts engaged, starts both
DC servo channels, and polls completion for at most 300 ms. It releases the
shorts and unmutes only after both channels complete. A control error or
servo timeout shuts down the outputs and fails Init. Disable/PowerOff mute,
re-engage shorts and turn off the drivers, servo, charge pump and PGAs.
HeadphoneGain accepts milli-dB requests, rounds to 1 dB steps and clamps to
-57 through +6 dB. Live gain changes require MCLK. The existing ADC Gain
continues to use 0.375 dB steps.

The WM8904 uses MCLK directly as SYSCLK and requires at least 3 MHz. DAC
oversampling is selected from that clock: normal OSR below 6 MHz, double OSR
at 6 MHz and above. The earlier headphone configuration unconditionally set
DAC_OSR128, violating the codec's 6 MHz minimum at this board's 4 MHz MCLK.
The setting is corrected. The separate clock-associated loopback buzz remains
unresolved as described below. Init verifies the muted
DAC setting before enabling SYSCLK, and mute/unmute retain the selected OSR.
Tests cover the 3 MHz and 6 MHz boundaries, shutdown/restart, and a dropped
DAC control write.

Validation:

- Debug/Release incremental library builds and I2sToneDemo links pass; the
  existing I2sMicLevelDemo also builds and links with the updated codec.
- Cortex-M33 I2S tests cover transmit-only DMA and verify that its separately
  allocated channel sends packed samples correctly, alongside the existing
  receive/duplex, overflow and recovery cases.
- Codec ASan/UBSan tests cover playback-only and combined microphone/playback,
  gain limits, mute/short/servo ordering, servo timeout, missing MCLK, shutdown
  and each initialization write failing. Capture-only regression remains.
- The actual example's sample generator is tested at -O0/-Os under ASan/UBSan:
  stereo routing, frequency, signal bounds, fades, silence and chunk boundaries.
- The maintainer confirmed onboard headphone tone playback and stereo
  routing on October 19, 2026.

```sh
python3 tests/audio/run_wm8904.py
python3 tests/audio/run_i2s_tone.py
/tmp/iosonata-pdm-tests/bin/python tests/stm32wba/run_i2s.py
```

## Live microphone to headphones loopback

Import `exemples/I2sLoopbackDemo/ioc` and rebuild the matching library and
application. The shared `exemples/audio/i2s_loopback_demo.cpp` continuously
forwards signed 16-bit stereo frames from the onboard microphone through
WM8904/SAI1 to the headphone jack. The mono microphone appears in both slots.
The OLED shows peak dBFS, L/R sample mismatches and captured frame count.
This example is retained to exercise full-duplex I2S, with the board audio
limitation below. Use I2sToneDemo for the validated playback-only example.

The board configuration selects its 32 MHz crystal through g_McuOsc.
The 100 MHz SYSCLK divided by 25 supplies 4 MHz MCLK and a 15,625 Hz frame
rate. A crystal startup failure is reported instead of silently using HSI.
PD5 AF13 is SD_A transmit and PC5 AF13 is SD_B receive. Control and clock
pins match I2sMicLevelDemo. Board headers contain configuration and pin maps;
the application uses the generic I2S/DeviceIntrf APIs without MCU registers.

The receive FIFO holds 8,192 stereo frames through codec bias/servo startup;
the transmit FIFO holds 256 frames. Startup discards captured setup samples
and queues 128 silent frames (about 8 ms) ahead of the live stream. This is
buffer priming, not a measured end-to-end latency. Main retains partial TX
blocks until accepted, then reads the next block. Capture gain requests
+18 dB and selects the codec maximum +17.625 dB; headphone gain is -12 dB.
A DMA/SAI error, receive overflow or 500 ms without progress stops audio and
displays the error.

Audio is serviced before display work. Each 100 ms display snapshot is sent
one row at a time only after audio has been serviced and no TX data remain
pending. SSD1315 sends only changed text spans. The demo has no diagnostic
clock sweep, PCM inversion, forced silence/mute phases or OLED power cycle.

### Known board audio limitation

The maintainer confirmed a loud headphone buzz whenever the external
microphone clock runs. Holding that clock low removes the noise. The buzz
also persists with codec DMIC capture and both ADCs disabled and zero PCM
sent to the headphones. Changing the independent microphone clock between
2 MHz, 1 MHz and approximately 667 kHz made no audible difference; its off
step removed the noise. The microphone remained powered during these tests.

DAC soft mute, disabling the OLED and its charge pump, crystal-derived audio
clocks, reversing microphone PCM polarity, register-controlled codec charge
pump operation and disabling unused analog headset MICBIAS did not remove
the buzz. These results associate the noise with clock output or clocked
microphone activity; they do not establish a specific board-design fault.
Clean acoustic loopback is not validated. Further noise investigation was
stopped at the maintainer's request. Microphone level capture and playback-only
stereo tones remain hardware validated.

Validation:

- Debug/Release incremental library builds and I2sLoopbackDemo links pass.
- ASan/UBSan tests at -O0/-Os verify exact forwarding across short transfers,
  repeated TX stalls, pending-buffer ownership, startup draining/priming,
  whole-frame checks, timeout/wrap and error handling.
- A one-minute host simulation runs the actual application and OLED driver
  at 15,625 Hz with injected 20 us SPI-byte delays. It checks no TX underrun,
  bounded RX backlog, audio priority and no diagnostic OLED power-off. This
  is a scheduling test, not measured board timing or analog noise simulation.
- Cortex-M33 I2S tests cover simultaneous RX/TX DMA, rearming both completed
  channels before FIFO processing, FIFO wrap, sample packing and recovery.
- Codec tests retain capture/playback, mute, clock control, servo ordering,
  register readback and control-failure shutdown coverage.

```sh
python3 tests/audio/run_i2s_loopback.py
python3 tests/audio/run_wm8904.py
```
