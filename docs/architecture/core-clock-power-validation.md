# IOsonata 0.14 - Core Clock and Power hardware acceptance

The generic managed-project firmware sources are:

- `exemples/misc/core_clock_test.cpp` - CoreClockTest
- `exemples/misc/core_power_test.cpp` - CorePowerTest
- `exemples/timer/timer_test.cpp` - TimerTest
- `exemples/timer/timer_demo.cpp` - TimerDemo (user-facing learning example)

The three tests are shared across MCU targets. The timer and oscillator implementations
remain in the appropriate MCU drivers. Do not add target-specific test code,
private timer allocation, DWT runtime delay code, or UART flush workarounds.

## Run order on each MCU/core

1. Build CoreClockTest using the existing IOcomposer Eclipse CDT managed
   project (both Debug and Release where supported). Use the normal UART
   at 1,000,000 baud. Run without a debugger attached for sleep tests.
2. Run CoreClockTest after a power cycle. Check its final
   `CoreClockTest complete: 0 failures` line. To verify the startup rate,
   set `CORE_CLOCK_TEST_EXPECTED_STARTUP_HZ` in the application build to
   the expected CPU frequency for the chosen oscillator and dividers.
   Exercise the default and a supported non-default startup rate on
   variable-speed ports. Check `Startup clock: PASS` on each boot.
   An ordinary build checks only that the initial clock readback is nonzero.
3. Run TimerTest and check that every reported timer is exercised and the
   final line reads `TimerTest complete: 0 failures`.
4. Build CorePowerTest using the same managed-project workflow. Run it
   without an attached debugger.
5. Complete the automatic timer wakes and the configured button wakes. Check the final
   `CorePowerTest complete: 0x00000000 failures` line.
6. If System OFF and a wake button are supported, press the wake button,
   verify the reset-on-wake reason and repeat. Do not treat reset-on-wake
   as an ordinary return from System OFF.

## December 7 ESP32-C3 and ESP32-C6 hardware retests

The maintainer rebuilt CoreClockTest and CorePowerTest on
`fix_esp32_power_clock_014`. Both boards switched from 160 to 80 MHz and
restored 160 MHz. The 100 ms delay checks passed at both CPU speeds.
CoreClockTest reported zero failures on each board.

| Board | PCLK0 requested (MHz) | PCLK0 returned over three cycles | CorePowerTest | System OFF |
| --- | --- | --- | --- | --- |
| ESP32-C3 | 80, 40, 20 | 80 MHz for every request | 32 checks, zero failures | No System OFF wake button configured on this board. |
| ESP32-C6 | 40, 20, 10 | 40 MHz for every request | Two complete runs of 32 checks each, zero failures | Two button wakes restarted the test with pin-wake reset reason `0x00000100`. |

Each complete CorePowerTest run included three timer wakes and three button
wakes from Standby. CPU and peripheral clock readback, UART rate, and the
static and stack RAM samples passed after every wake. Sleep current was not
measured.

## December 2 hardware retests

| Target | Firmware under test | Result |
| --- | --- | --- |
| [EK-RA4M1](#ek-ra4m1-startup-at-24-mhz) | CoreClockTest, `2ddd7fbf` | 24 MHz startup, 12 MHz low power and 24 MHz restoration. Delay checks passed at both speeds. Zero failures. |
| [FPB-R9A02G021](#fpb-r9a02g021-startup-at-24-mhz) | `FPB-R9A02G021-CoreClockTest-24MHz.hex` | 24 MHz startup, 12 MHz low power and 24 MHz restoration. PCLKB read 12 MHz. LF RC calibration passed. Zero failures. |
| [SAM4L Xplained Pro](#sam4l-startup-at-24-mhz) | CoreClockTest, 24 MHz startup build | CPU 24/12/24 MHz. Delay checks passed at both speeds. Zero failures. |
| [SAMD11 Xplained Pro](#samd11-startup-at-24-mhz) | StartupClockTest, `baca119d` | 24 MHz startup, 12 MHz low power and 24 MHz restoration. PCLK0 stayed at 48 MHz. All six readings passed. |
| [SAMD21 Xplained Pro](#samd21-startup-at-24-mhz) | CoreClockTest, `baca119d` | 24 MHz startup, 12 MHz low power and 24 MHz restoration. Zero failures. |
| [nRF5340 Audio DK application core](#application-core-startup-at-64-mhz) | CoreClockTest, `81130585` | 64 MHz startup, 128 MHz performance mode and 64 MHz low-power mode. Zero failures. |
| [Pico RP2040 Arm and Pico 2 RP2350 Arm and RISC-V](#rp2-hardware-results) | CoreClockTest, `19172495` | All three runs completed with zero failures. The shared peripheral clock kept its configured rate with the console UART disabled. |
| [NUCLEO-G474RE](#nucleo-g474re-startup-at-80-mhz) | CoreClockTest, `65d9ddbf` | A 79,999,999 Hz request selected 80 MHz. Low power selected 40 MHz and performance mode restored 80 MHz. Zero failures. |
| [ESP32-C3](#esp32-c3-startup-at-80-mhz) | `ESP32-C3-CoreClockTest-80MHz.bin` | A 119,999,999 Hz request selected 80 MHz. PCLK0 read 80 MHz. Zero failures. |
| [ESP32-C6](#esp32-c6-startup-at-120-mhz) | `ESP32-C6-CoreClockTest-120MHz.bin` | A 119,999,999 Hz request selected 120 MHz. Low-power mode selected 80 MHz and performance mode restored 120 MHz. Zero failures. |
| [NUCLEO-L152RE](#december-2-nucleo-l152re-pa0-retest) | CorePowerTest, Release with `NUCLEO_L152RE_WAKE_PA0` | 13 Stop wakes and four System OFF wakes through PA0. |

### EK-RA4M1 startup at 24 MHz

With `g_McuOsc.CoreFreq` set to 23,999,999 Hz, CoreClockTest read 24 MHz for the
CPU and PCLK0 at startup. The CPU switched to 12 MHz in low-power mode
and returned to 24 MHz in performance mode. HF and LF shared-clock,
timer request and count-after-release checks passed.

The 100 ms delay checks passed at both CPU speeds, including the repeat
with the measured factors. Times below are in microseconds. The last two
columns give the measured rates used by `CalcDelayFactor`.

| CPU | usDelay 100 ms before / after measurement | msDelay 100 ms before / after | nsDelay 1,000 x 100 us before / after | us loop/s | ns loop/s |
| --- | ---: | ---: | ---: | ---: | ---: |
| 24 MHz | 99,996 / 99,992 | 99,996 / 99,993 | 99,856 / 100,231 | 2,999,070 | 7,995,606 |
| 12 MHz | 100,018 / 100,014 | 100,019 / 100,015 | 100,212 / 100,462 | 1,499,527 | 3,997,803 |

In all three cycles, PCLK0 through PCLK3 returned 24 MHz for requests
of 24, 12 and 6 MHz. The RA4M1 setter reads the current rate and leaves
the peripheral dividers unchanged. The invalid PCLK index and clock scan
limit checks passed. The RA4M1 port supplies no runtime RC calibration
hook for either oscillator. The UART reported `HF RC calibration:
UNSUPPORTED or failed`, `LF calibration: UNSUPPORTED` and
`CoreClockTest complete: 0 failures`.

### FPB-R9A02G021 startup at 24 MHz

The image requested 23,999,999 Hz through `g_McuOsc.CoreFreq`. At startup
the CPU read 24 MHz and PCLK0 (PCLKB) read 12 MHz. The CPU switched to
12 MHz in low-power mode and returned to 24 MHz in performance mode.
The HF and LF shared-clock checks, timer requests and counts after release
all passed.

Elapsed times are in microseconds. The 100 ms delay checks passed the
2 percent limit at both CPU speeds. The test reported six extra cycles
per delay call at each speed.

| CPU | usDelay 100 ms | msDelay 100 ms | nsDelay 1,000 x 100 us | usDelay 1,000 x 100 us | nsDelay 1,000 x 1 us | usDelay 1,000 x 1 us |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 24 MHz | 100,032 | 100,032 | 100,280 | 100,240 | 1,488 | 1,155 |
| 12 MHz | 100,064 | 100,064 | 100,562 | 100,478 | 1,813 | 1,811 |

In all three cycles, PCLKB returned 12 MHz for requests of 12, 6 and
3 MHz. The restore, invalid-index and clock scan limit checks passed.
LF RC calibration passed. The port has no HF RC calibration hook, so the
test printed `HF RC calibration: UNSUPPORTED or failed`. CoreClockTest
completed with zero failures.

### SAM4L startup at 24 MHz

With `g_McuOsc.CoreFreq` set to 23,999,999 Hz, CoreClockTest reported
24 MHz for the CPU and PCLK0 at startup. The CPU switched to 12 MHz in
low-power mode and returned to 24 MHz in performance mode. The UART
capture covers one Xplained Pro board. Its MCU variant was not reported.

The HF and LF clocks each passed the shared-clock, timer request and
count-after-release checks. In all three cycles, PCLK0 through PCLK3
returned 24 MHz for each request of 24, 12 and 6 MHz. All restore checks,
the invalid-index check and the clock scan limit check passed.

Elapsed times are in microseconds. Both the initial and measured delay
factors passed the 2 percent limit for the 100 ms checks at both speeds.

| CPU | Factors | usDelay 100 ms | msDelay 100 ms | nsDelay 1,000 x 100 us | usDelay 1,000 x 100 us | nsDelay 1,000 x 1 us | usDelay 1,000 x 1 us |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 24 MHz | Initial | 99,995 | 99,995 | 100,272 | 100,394 | 1,269 | 1,392 |
| 24 MHz | Measured | 99,978 | 99,973 | 100,272 | 100,395 | 1,269 | 1,392 |
| 12 MHz | Initial | 100,011 | 100,021 | 100,544 | 100,800 | 1,536 | 2,123 |
| 12 MHz | Measured | 99,990 | 100,000 | 100,533 | 100,789 | 1,536 | 2,123 |

| CPU | us loop/s | ns loop/s | us delay divisor | ns delay divisor |
| --- | ---: | ---: | ---: | ---: |
| 24 MHz | 2,998,704 | 7,995,606 | 8,003,457 | 3,001,648 |
| 12 MHz | 1,499,344 | 3,997,803 | 8,003,500 | 3,001,648 |

CoreClockTest completed with zero failures.

### SAMD11 startup at 24 MHz

OpenOCD identified the SAMD11D14AM and verified the programmed image.
After reset, `samd11-startup.cfg` read the CPU and PCLK0 frequencies saved
by the compact StartupClockTest. The CPU readings were 24, 12 and 24 MHz
at startup, in low-power mode and after performance-mode restoration.
PCLK0 read 48 MHz each time. The script reported PASS over SWD. This
image leaves the UART disabled.

### SAMD21 startup at 24 MHz

With `g_McuOsc.CoreFreq` set to 24 MHz, CoreClockTest reported 24 MHz at
startup, 12 MHz in low-power mode and a successful return to performance
mode. The 100 ms delay checks passed at both speeds. In all three peripheral
clock cycles, PCLK0 returned 48 MHz and PCLK1 returned 32,768 Hz for every
request. Both shared-clock checks passed, including timer requests and
counts after release. The invalid PCLK index and clock scan limit checks
also passed. CoreClockTest completed with 0 failures.

Elapsed times below are in microseconds. The two 1 us columns are the
totals for 1,000 short calls.

| CPU | usDelay 100 ms | msDelay 100 ms | nsDelay 1,000 x 100 us | usDelay 1,000 x 100 us | nsDelay 1,000 x 1 us | usDelay 1,000 x 1 us |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 24 MHz | 100,000 | 100,011 | 99,680 | 100,555 | 1,307 | 1,467 |
| 12 MHz | 100,048 | 100,058 | 99,856 | 101,109 | 1,606 | 2,272 |

The SAM D port has no runtime HF or LF RC calibration. CoreClockTest
reported both as `UNSUPPORTED or failed`.

### NUCLEO-G474RE startup at 80 MHz

With `g_McuOsc.CoreFreq` set to 79,999,999 Hz, CoreClockTest reported
80 MHz for the CPU and 40 MHz for PCLK0 at startup. Low-power mode
selected 40 MHz and performance mode restored 80 MHz. The HF and LF clocks
each passed the shared-clock, timer request and count-after-release checks.

Both sets of delay factors passed the 2 percent limit at both CPU speeds.
Elapsed times below are in microseconds.

| CPU | Factors | usDelay 100 ms | msDelay 100 ms | nsDelay 1,000 x 100 us | us loop/s measured | ns loop/s measured |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| 80 MHz | Initial | 99,972 | 99,972 | 100,004 | | |
| 80 MHz | Measured | 99,964 | 99,968 | 100,004 | 9,996,033 | 26,641,846 |
| 40 MHz | Initial | 99,976 | 99,976 | 100,112 | | |
| 40 MHz | Measured | 99,972 | 99,968 | 100,112 | 4,998,017 | 13,320,923 |

Across three cycles, PCLK0 and PCLK1 both returned 40 MHz for requests
of 40, 20 and 10 MHz. All restore checks, the invalid-index check and
the clock scan limit check passed. The UART reported
`HF RC calibration: UNSUPPORTED or failed` and
`CoreClockTest complete: 0 failures`.

The preceding CorePowerTest output showed capabilities `0x77`, reset
reason `0x02` and passes through RAM retention enable. The capture ended
before any sleep or wake result for that run.

### ESP32-C3 startup at 80 MHz

CoreClockTest reported an 80 MHz CPU and 80 MHz PCLK0 for a
`g_McuOsc.CoreFreq` request of 119,999,999 Hz. The LF and HF shared-clock
checks passed, as did the HF timer request and count after release.
Performance mode passed. CPU low-power mode was unsupported at this startup
speed. LF calibration also reported unsupported.

| Delay at 80 MHz | Elapsed (us) |
| --- | ---: |
| usDelay, 100 ms | 100,138 |
| msDelay, 100 ms | 100,007 |
| nsDelay, 1,000 x 100 us | 100,052 |
| usDelay, 1,000 x 100 us | 100,095 |
| nsDelay, 1,000 x 1 us | 1,049 |
| usDelay, 1,000 x 1 us | 1,095 |

The 100 ms delay checks passed the 2 percent limit. The test reported
zero extra cycles per delay call. Across three cycles, requests of 80, 40
and 20 MHz all returned 80 MHz for PCLK0. The core frequency, PCLK restore,
invalid index and clock scan limit checks passed. CoreClockTest completed
with zero failures.

### ESP32-C6 startup at 120 MHz

With `g_McuOsc.CoreFreq` set to 119,999,999 Hz, the CPU started at 120 MHz
and PCLK0 at 40 MHz. Both shared-clock checks passed. The HF timer request
and count after release passed. Low-power mode selected 80 MHz and performance
mode restored 120 MHz.

| Delay measurement | 120 MHz | 80 MHz |
| --- | ---: | ---: |
| usDelay, 100 ms (us) | 100,133 | 100,006 |
| msDelay, 100 ms (us) | 100,003 | 100,005 |
| nsDelay, 1,000 x 100 us (us) | 100,033 | 100,056 |
| usDelay, 1,000 x 100 us (us) | 100,070 | 100,118 |
| nsDelay, 1,000 x 1 us (us) | 1,038 | 1,030 |
| usDelay, 1,000 x 1 us (us) | 1,076 | 1,106 |
| Delay call, cycles beyond the count | 0 | 9 |

Delay checks passed the 2 percent limit at both CPU speeds. PCLK0 returned
the requested 40, 20 and 10 MHz and passed restoration in all three cycles.
LF calibration reported unsupported. The invalid PCLK index and clock scan
limit checks passed. CoreClockTest completed with zero failures.

### Startup frequency selection

The earlier generic startup check accepted any nonzero CPU frequency. A run
could therefore pass when the port ignored the board request. A board test
can now define `CORE_CLOCK_TEST_EXPECTED_STARTUP_HZ` to check the expected
CPU frequency before UART initialization. Without that definition the result
is labeled `Clock readback`.

The following checks ran on the combined startup-frequency fix. The hardware
table above identifies the exact firmware used for each board measurement.

| Port | Checks on the combined changes |
| --- | --- |
| SAMD11 and SAMD21 | Emulated SystemInit with all eight CPU dividers on the 48 MHz root and the 8 MHz fallback. Midpoints, adjacent requests, both maximum-speed values, peripheral clocks and low-power restoration passed. |
| SAM4LC and SAM4LS | Production SystemInit ran in both register models with RC80M. The CPU read 20 MHz for both maximum-speed requests, 10 MHz for a 15 MHz request and 20 MHz for 15,000,001 Hz. |
| RA4M1 | Passed 60 register-model scenarios. |
| RE01 | The register model verified 2 MHz MOCO startup above and at the 1.5 MHz midpoint, low-power entry and restoration. On the EK-RE01 1500KB, CoreClockTest completed with 0 failures. Startup, shared LF/HF clock requests, timer counting after release, the 32/16/32 MHz CPU transition and three PCLK request/restore cycles passed. PCLK0 and PCLK1 returned 32 MHz and 16 MHz respectively during those cycles. |
| R9A02G021 | Emulated the production oscillator setup on the 8 MHz MOCO for both clock-supply types. CPU and PCLKB readback, both maximum-speed requests, midpoint selection and mode restoration passed. |
| nRF5340 application | Secure and nonsecure Debug and Release startup passed 72 emulator cases in total. At 96 MHz the core selected 64 MHz. At 96,000,001 Hz it selected 128 MHz. |
| nRF5340 application, nRF54L15, LM20A, LM20B and nRF7120x | `python3 tests/nordic/run_startup_frequency.py` also passed 88 startup register selections. It exercises SystemInit on the nRF5340 and the boot PLL selector on nRF54L and nRF71. |
| LPC11Uxx, LPC17xx and LPC546xx | Register tests compared selected rates with independent exhaustive searches. Device clock limits, flash timing and fallback tests passed. |
| STM32 | F0, F3, F4, G4, H7, L4 and WBA clock register suites passed. The L152RE library, seven examples and register tests passed in Debug and Release. |
| STM32H753 | NUCLEO-H753ZI CoreClockTest hardware pass with 0 failures. LF/HF sharing, HF timer counting after release and CPU switching (400/200/400 MHz) passed. All four APBs stayed at 100 MHz through three cycles with readable UART output. Before runtime calibration, the largest error across the 100 ms delay checks at both speeds was 0.384%. Measured factors also passed. The earlier near-200 MHz startup request was verified in the register model. [Board test and timings](../../ARM/ST/STM32H7xx/STM32H753/exemples/CoreClockTest/README.md) |
| SAM4E and RP2 | Host tests passed for the PLL and CPU clock selections. |
| ESP32-C | C3 and C6 startup register suites passed. The C5 and C61 libraries and UART examples linked in Debug and Release. |

### nRF7120 DK

Build the library, CoreClockTest, CorePowerTest and TimerTest with the
Eclipse managed builder. The last two commands require pyelftools and
Unicorn 2. The startup selector test also requires the Arm GNU compiler.

```sh
python3 tests/nordic/build_managed_power_clock.py --target nrf7120x --config Debug --config Release
python3 tests/nordic/run_startup_frequency.py
python3 tests/nordic/run_nrf71_core.py
```

The nRF7120E Debug and Release images passed the register tests. Release
builds of CoreClockTest with 64, 128 and 256 MHz selected in `board.h`
also reached `main` at each requested rate in the model. The model starts
at the reset vector and calls the linked firmware to
check the PLL, LFXO load, HF/LF requests, delay factors, Standby, pin
interrupts, reset reason, GPREGRET and System OFF retention masks. The model
supplies clock events and simulates wake. Physical timing and retention
still require the following DK runs.

Use the first virtual COM port at 1,000,000 baud, 8N1, without flow control.
Run the Release images without a debugger for the System OFF test.

1. In [CoreClockTest board.h](../../ARM/Nordic/nRF71/nRF7120x/exemples/CoreClockTest/src/board.h),
   set `CORE_CLOCK_TEST_EXPECTED_STARTUP_HZ` to 256000000 and then 64000000.
   Rebuild and run the example at each rate. A lower retained PLL selection
   causes one reset. Check the requested CPU rate, PCLK0 at 16000000 Hz and
   shared HF/LF requests. A reduced CPU mode at run time is unsupported.
2. Record the `Measured` lines for both loop rates at each frequency. Use
   these four values in the two `CalcDelayFactor` calls in `system_nrf71.c`.
   Rebuild the library and example. Verify the 2 percent delay checks at
   64, 128 and 256 MHz, then restore the 256 MHz test default.
3. Run CorePowerTest. Expect capabilities `0x3F` and three timed Standby
   wakes. Press and release the active-low button on P4.00 at the Standby
   prompt and press it again at the System OFF prompt. After reset check
   wake reason `0x100`, the GPREGRET marker and both 32 KiB RAM patterns.
   The region at `0x20080000` should retain its pattern. The region at
   `0x20088000` should lose it.
4. Run TimerTest to check the GRTC and high-frequency timers. Use
   UartLoopbackTest to check interrupt-driven EasyDMA reception and echo.

Nordic's nRF7120 DK board definition assigns the button to P4.00 and the
SoC definition routes P4 to GPIOTE20. The nrfx v4.7.1 interim header omits
P4 from `GPIOTE20_AVAILABLE_GPIO_PORTS`. Verify both the GPIOTE20 interrupt
in Standby and GPIO SENSE in System OFF on the board.

### RE01 board results

The first EK-RE01 run exposed duplicated SCI4 characters and a 16-bit timer that wrapped repeatedly during the 100 ms measurement. With the SCI fix and the reference timer at 250 kHz, the next run produced the two loop-rate measurements below. Both measured-factor checks passed, while both default checks failed.

The ReleaseCFB rerun at `2ebdaaf5` verified those rates as the compiled defaults. All three timed checks passed before and after runtime calibration at both CPU speeds. The USB2 console printed the complete zero-failure summary at 1,000,000 baud. HF RC calibration reported "UNSUPPORTED or failed" and LF calibration reported "UNSUPPORTED".

| CPU | Default us loop/s | Default ns loop/s | usDelay 100 ms | msDelay 100 ms | nsDelay 1000 x 100 us |
| --- | ---: | ---: | ---: | ---: | ---: |
| 16 MHz | 1,998,220 | 5,267,920 | 99,980 us | 99,984 us | 100,512 us |
| 32 MHz | 3,997,978 | 10,596,992 | 99,984 us | 99,984 us | 100,132 us |

EK-RE01 1500KB TimerTest (`ReleaseCFB`, 32 MHz) completed with **0 failures** on hardware at `4e62e9c7`. All nine devices passed frequency set/get and restore, counting against a second timer, single and continuous triggers, disabling triggers, ownership while disabled, re-enable and reinitialization after PowerOff.

| Timer devices | Hardware | Continuous period | Callbacks per device | One-second delay per device (us, in device order) |
| --- | --- | ---: | ---: | --- |
| 0, 1 | AGT0, AGT1 | 10,009 us | 10 | 1,003,252 / 1,002,902 |
| 2 | Cascaded TMR0/1 | 4,095 us | 25 | 1,000,287 |
| 3, 4 | GPT0, GPT1 (32-bit) | 10,000 us | 10 | 1,000,312 / 1,000,320 |
| 5 through 8 | GPT2 through GPT5 (16-bit) | 2,047 us | 51 | 1,000,335 / 1,000,320 / 1,000,349 / 1,000,334 |

The first `sDelay(1)` returned true. TimerTest measured 1,003,085 us and the independent GPT0 reference measured 1,003,135 us on the same call. With the LF clock running, the delay measured 1,003,085 us. With both low-power timers held, it measured 1,000,338 us. The zero-second call passed. These are end-to-end measurements. The low-power counter comparisons also showed about 0.3% difference from the HF reference, so the one-second excess includes clock-rate error.

The earlier run had eleven visible failures. Its first delay read 317 us, and timer 2 and timers 5 through 8 each missed both the single and continuous trigger checks. The register suite covers delayed interrupt service across a 16-bit wrap and a premature AGT compare flag. The board rerun passed all eleven checks.

EK-RE01 1500KB CorePowerTest (`ReleaseCFB`, `e5ad3497`) reported capabilities `0x4f`. Across seven boots, all 21 automatic Standby timer wakes passed the CPU/peripheral clock, UART rate and static/stack RAM checks. Reduced CPU power mode, performance restoration and wake-pin configuration and rearm passed on each boot. The port reported retention registers and System OFF RAM retention as unsupported.

The operator confirmed that RES was pressed at the Standby button prompt. Each of the six subsequent boot banners reported pin reset (`0x00000002`). The capture ended at the same prompt on the seventh boot. In the subsequent run, SW3 resumed Standby on all three presses. CPU/peripheral clock, UART rate and static/stack RAM checks passed on every resume. The test printed 30 checks and zero failures before System OFF. The operator pressed SW3 at the System OFF prompt and saw no reboot banner. That run ended at the prompt.

The production port had the WS1 debug-status restriction on its System OFF entry path. With either debug bit set in normal power mode, it disabled interrupts and entered ordinary Sleep. The register model reproduces that path on the earlier revision. The corrected port requests Deep Standby with IRQ2-DS armed in all four combinations of debug-status bits in normal power mode. The earlier board run did not record the debug bits, so the cause of that missed wake remains undetermined.

**EK-RE01 1500KB System OFF pin wake passed on hardware** (`ReleaseCFB`, `a2be169d`). The first boot reported pin reset (`0x00000002`). Twice in succession, a press of SW3 after the System OFF prompt started a new boot with the pin-wake reason (`0x00000100`). All three boots completed 30 checks with zero failures, including three timer wakes and three SW3 wakes from Standby per boot. After each summary the separate IRQ2-DS arming check passed, with `SYOCDCR = 0x00` and `PWSTF = 0x01`. The capture ended at the third System OFF prompt.

### Consolidated branch checks

On the consolidated branch, all 14 tests in the three Nordic scripts listed
below passed, including the four assertions that failed on the earlier
branch. The shared ARM delay checks use the nRF5340 application-core rates
[measured at 64 and 128 MHz](#clock-and-delay-calibration) and accept
the LPC17xx helper that updates the CPU clock and delay factors from the
same frequency. All 13 shared ARM checks and the LPC clock register tests
passed.

### December 2 host and build checks on the earlier branches

| Target | Checks and results |
| --- | --- |
| SAMD11 and SAMD21 | The startup register model passed all CPU dividers, performance-mode restoration and OSC8M fallback on both targets. Both packaged images passed the emulator checks. The full D11 CoreClockTest link exceeded flash by 3,532 bytes with the tested Arm GNU 13.2.1 LTO configuration. The [D11 board run](#samd11-startup-at-24-mhz) used the compact StartupClockTest. |
| nRF5340 application | All 16 startup cases passed in each secure and nonsecure Debug and Release build. Four source assertions failed across `check_core_clock_delay_arch.py` (1), `check_nrf5340_application_delay.py` (2) and `check_nrf53_delay_calibration.py` (1). They check register-access spelling and delay-factor constants. |
| RP2040 and RP2350 | CoreClockTest linked in Debug and Release for RP2040 Arm, RP2350 Arm and RP2350 RISC-V. The hardware results above are from Release. |
| LPC1769 | Clock and startup register tests passed, including the CPU frequency ceiling and device speed limit. CoreClockTest, CorePowerTest, TimerTest and the USB examples linked in Debug and Release. Board verification of the startup-clock change remains pending. |
| STM32 | The F0, F3, F4, G4, H7, L4 and WBA clock register tests and the STM32 timer checks passed. The L1 library, examples and register tests passed in Debug and Release. |
| ESP32-C3 and ESP32-C6 | Clock and startup register tests passed on both targets. |
| RA4M1 | The host validation attempt stopped at toolchain discovery before running any tests. The earlier board results are recorded below. |

## November 30 hardware validation summary

Each row identifies the board or core that ran the firmware. Timer counts
are the devices exercised by TimerTest. Power results describe the captured
run, since a Standby pass alone does not verify System OFF wake or retention.

| Target | CoreClockTest | TimerTest | CorePowerTest |
| --- | --- | --- | --- |
| SAMD11 | Passed at 48 and 24 MHz | All 5 passed in the compact Debug test | No new run recorded |
| SAMD21 | Passed at 48 and 24 MHz | All 10 passed | No new run recorded |
| SAM4L Xplained Pro | Passed at approximately 39.6 and 19.8 MHz | All 7 passed | No new run recorded |
| Renesas RA4M1 | Passed at 48 and 24 MHz | All 10 passed | 30 checks passed. System OFF reported unsupported. |
| Renesas R9A02G021 | Passed at 48 and 24 MHz | All 9 passed with measured LOCO frequency | 30 checks passed. System OFF reported unsupported. |
| ESP32-C3 | Passed at 160 and 80 MHz | Both HF timers passed | 32 checks passed. System OFF wake was skipped because the board configuration supplied no wake button for that mode. |
| ESP32-C6 | Passed at 160 and 80 MHz | Both HF timers passed | Two runs of 32 checks passed. Both System OFF wakes restarted the test with reset reason `0x00000100`. |
| RP2040 Arm | Passed at 125 and 62.5 MHz | All 5 passed | 32 checks passed. System OFF reported unsupported. |
| RP2350 Arm | Passed at 150 and 75 MHz | All 9 passed | 32 checks passed. System OFF reported unsupported. |
| RP2350 RISC-V | Passed at 150 and 75 MHz | All 8 passed | 32 checks passed. System OFF reported unsupported. |
| nRF52832 | Passed at 64 MHz | All 8 passed | 32 checks before System OFF, then 34. Two System OFF wakes passed reset and RAM retention checks. |
| nRF52840 | Passed at 64 MHz | All 8 passed | 32 checks before System OFF. Reset-on-wake and retained RAM passed on restart. |
| nRF5340 application | [64 MHz startup](#application-core-startup-at-64-mhz) and 128/64 MHz running modes passed | All 5 passed | Standby wakes and two System OFF wakes verified, including retained and non-retained RAM. UART capture lost the final failure counts. |
| nRF5340 network | Passed at 64 MHz. Updated defaults verified separately. | All 5 passed | System power tested on the application core. |
| [IBK-nRF54L15](#ibk-nrf54l15-hardware-results) | Passed at 64 and 128 MHz in separate boots | All 11 passed at 128 MHz | Three completed runs passed 33, 36 and 36 checks. Three System OFF wakes verified. |
| [nRF54LM20A DK](#nrf54lm20a-dk-hardware-results) | Passed at 64 and 128 MHz in separate boots | All 11 passed at 128 MHz | 33 checks passed before System OFF and 36 after wake. Reset and RAM retention verified. |
| [nRF9160 DK](#nrf9160-dk-hardware-results) | Passed at 64 MHz | All 5 passed | 32 checks passed before System OFF and 34 after wake. Two System OFF wakes verified reset and RAM retention. |
| [nRF9151](#nrf9151-hardware-results) | Passed at 64 MHz | All 5 passed | 34 checks passed after System OFF wake. The initial 32-check run's failure count was lost in the UART capture. |
| [STM32F0308-DISCO](#stm32f0308-disco-hardware-results) | Passed at 48 and 24 MHz. Compiled-in factors verified at both speeds. | All 7 passed at 48 MHz. Compensated one-second errors ranged from -11 to +11 us. | Wake-pin retest on December 1 passed 17 checks on each of six boots. B1 on PA0 woke the MCU 18 times from Stop and five times from System OFF. |
| [NUCLEO-L152RE](#nucleo-l152re-hardware-results) | Passed at 32 and 16 MHz with zero failures. Compiled-in factors verified at both speeds. | All nine HF timers passed at 32 MHz. Compensated per-timer errors ranged from -16 to +14 us. | B1 (PC13) retest passed three Stop wakes and all 19 checks. The PA0 retest verified 13 Stop wakes and four System OFF wakes. |
| [NUCLEO-L432KC](#nucleo-l432kc-hardware-results) | Passed at 80 and 40 MHz with zero failures. Both first timing blocks verified the compiled-in delay factors. | All eight passed at 80 MHz. Compensated errors were -10 and +14 us on the LP timers and +1 to +15 us on the six HF timers. | 15 LPTIM1 wakes and 12 PA0 wakes from Stop 1 passed. Four System OFF wakes verified reset-on-wake and SRAM2 retention. |
| [B-L475E-IOT01A2](#b-l475e-iot01a2-hardware-results) (STM32L475VG, Cortex-M4, STM32L476 project) | Zero failures at 80 and 40 MHz. The first timing block passed with the compiled-in factors at each speed. | All 13 passed at 80 MHz. Compensated one-second errors were -9 and -5 us on LPTIM1 and LPTIM2, and -13 to +11 us on the eleven HF timers. | 12 LPTIM1 and nine USER button wakes from Stop 1 passed. Three System OFF button wakes verified reset-on-wake and SRAM2 retention. |
| [STM32WBA65I-DK1](#stm32wba65i-dk1-hardware-results) | Passed at 100 and 50 MHz. Both compiled-in delay factors passed at each speed. | All eight passed at 100 MHz. Compensated errors were -1 and +3 us on the low-power timers and -12 to +13 us on the HF timers. | The Release retest passed reset-on-wake and both RAM checks on seven System OFF wakes. All 21 Standby button wakes passed. Resumable timer wake is unsupported. |
| [NUCLEO-G474RE](#nucleo-g474re-hardware-results) | Passed at 170 and 85 MHz with zero failures. Compiled-in delay factors verified at both speeds. | All 13 timers passed at 170 MHz. Compensated one-second errors were -181 us on LPTIM1 and -8 to +13 us on the 12 HF timers. | Capabilities `0x77`. B1 (WKUP2) woke the MCU from Standby in every cycle and from System OFF 25 times in two captures, all with reset reason `0x100`, retained RAM checked. Zero failures in every completed run. |
| NUCLEO-H753ZI | Passed at 400 and 200 MHz with CPU restoration and all four APB checks. | [All 15 timers passed](#nucleo-h753zi-timertest-hardware-results). Compensated one-second errors were -67 us on LPTIM1 and -13 to +15 us on the 14 HF timers. | [Timer and B1 wakes passed](#nucleo-h753zi-corepowertest-hardware-results). Five consecutive B1 wakes from System OFF verified reset-on-wake and 128 bytes of backup SRAM. |
| [LPCXpresso54628](#lpcxpresso54628-hardware-results) | Passed at 220 and 110 MHz with zero failures. Shared LF and HF requests and all three peripheral clocks passed. | Passed on all five HF timers at 220 MHz, including the one-second delay with the LF clock running. | 32 checks passed per CorePowerTest run. A separate RTC alarm test passed three System OFF wakes. |

The SAMD11 verification run measured one-second errors from -5 to +557 us
across the five timers. On SAMD21, the RTC ran 12,635 us long while the
nine HF timers were within 17 us. Both boards passed the 2 percent limit.
On RA4M1, the two low-power timers were within 72 us and the eight HF
timers within 14 us. On ESP32-C3 the two HF timers ran 6 and 15 us short.
On ESP32-C6 they ran 15 and 8 us short. These are per-device results with
the timer setup compensation applied.

Earlier Nordic results for the nRF5340 application and network cores,
nRF54L15, nRF54LM20A, nRF9160 and nRF91x1 are in
[Additional Nordic hardware runs](#additional-nordic-hardware-runs).
The [RP2 results](#rp2-hardware-results) include the individual core
configurations and the deferred sleep-current measurement.

## nRF52832 hardware results

On November 30, 2026, CoreClockTest passed at 64 MHz with PCLK0 at 16 MHz.
With the committed divisors of 8,000,583 for `usDelay` and 3,003,505 for
`nsDelay` (`34694907`), the 100 ms `usDelay` and `msDelay` calls took
100,000 and 99,999 us respectively. One thousand 100 us `nsDelay` calls
took 99,991 us. Runtime recalibration gave the same three timings. The
shared LF and HF clock checks passed. Reduced CPU power mode is unsupported.

TimerTest passed all eight devices with the setup times in `214234a9`.
The last column gives the signed error measured on each timer in the
subsequent one-second delay verification.

| DevNo | Peripheral | Committed nsSetup (ns) | Verified error (us) |
| ---: | --- | ---: | ---: |
| 0 | RTC0 | 99,781 | +19 |
| 1 | RTC1 | 95,874 | +13 |
| 2 | RTC2 | 99,438 | +31 |
| 3 | TIMER0 | 76,657 | +6 |
| 4 | TIMER1 | 80,562 | -24 |
| 5 | TIMER2 | 85,500 | -22 |
| 6 | TIMER3 | 81,282 | -8 |
| 7 | TIMER4 | 84,250 | -6 |

The first `sDelay(1)` after reset ran 1,282 us long. With the LF clock
running, it ran 22 us long. With all three RTCs held, it ran 23 us short.

CorePowerTest completed 32 checks before the first System OFF and 34 checks
on the following run, both with zero failures. Each completed run passed
three Standby timer wakes and three button wakes. CPU and peripheral clocks,
UART rate, and static and stack RAM passed after every resume. Two consecutive
button wakes from System OFF produced reset reason `0x00000100`. Both
restarts passed the reset-on-wake and RAM retention checks.

## nRF52840 DK hardware results

Verified on November 30, 2026, at 64 MHz with PCLK0 at 16 MHz.
CoreClockTest passed with the committed delay divisors of 8,000,629 for
`usDelay` and 3,004,177 for `nsDelay` (commit `b26fc16d`). Before runtime
calibration, the 100 ms `usDelay` and `msDelay` calls each took 99,999 us.
One thousand 100 us `nsDelay` calls took 99,991 us. Shared LF and HF clock
checks passed. Reduced CPU power mode is unsupported.

TimerTest passed all eight devices with the setup times in commit `d2085e6f`.
The last column gives the signed error for a one-second delay in the
subsequent verification run.

| DevNo | Peripheral | Committed nsSetup (ns) | Verified error (us) |
| ---: | --- | ---: | ---: |
| 0 | RTC0 | 141,032 | -21 |
| 1 | RTC1 | 132,125 | +15 |
| 2 | RTC2 | 121,249 | -1 |
| 3 | TIMER0 | 75,375 | +5 |
| 4 | TIMER1 | 80,126 | -24 |
| 5 | TIMER2 | 83,844 | -23 |
| 6 | TIMER3 | 79,343 | +24 |
| 7 | TIMER4 | 82,844 | -6 |

The first `sDelay(1)` after reset ran 1,872 us long. With the LF clock
already running it ran 17 us long. With all three RTCs held it ran 25 us
short. All three passed the 2 percent tolerance.

CorePowerTest passed 32 checks before entering System OFF. All three
Standby timer wakes and all three button wakes passed, including the CPU
and peripheral clock, UART rate, and static and stack RAM checks after each
resume. The button woke the board from System OFF. On restart the reset
reason was `0x00000100`, and both the reset-on-wake and RAM retention
checks passed.

## nRF5340 Audio DK hardware results

### Application-core startup at 64 MHz

On December 2, 2026, the Audio DK (PCA10121) ran the Release CoreClockTest
from `81130585` with `g_McuOsc.CoreFreq = 64000000`. The first UART line
reporting clock rates showed a 64 MHz CPU and 16 MHz PCLK0. Both shared
clock checks passed, including timer counting after release. The test
selected 128 MHz performance mode, switched to 64 MHz low-power mode and
restored 128 MHz. It finished with zero failures.

The following 100 ms measurements used the compiled delay factors.

| CPU (MHz) | usDelay (us) | msDelay (us) | 1,000 nsDelay calls of 100 us (us) |
| ---: | ---: | ---: | ---: |
| 128 | 100,000 | 100,000 | 99,872 |
| 64 | 99,999 | 99,999 | 99,698 |

At 1,000,000 baud, the J-Link VCOM connection dropped part of the output
during the repeated usDelay measurements, calibration and PCLK cycles.
The startup rates and final failure count came through.

### Clock and delay calibration

Both cores ran with PCLK0 at 16 MHz. The table gives the delays measured
with the committed defaults before runtime calibration. Each column totals
a requested 100 ms.

| Core | CPU (MHz) | usDelay (us) | msDelay (us) | 1,000 nsDelay calls of 100 us (us) |
| --- | ---: | ---: | ---: | ---: |
| Application | 128 | 100,000 | 100,000 | 99,966 |
| Application | 64 | 99,999 | 100,000 | 99,918 |
| Network | 64 | 100,000 | 100,001 | 99,947 |

The application core passed CoreClockTest with the loop rates in
`ce9eed4b`. At 64 MHz the microsecond and nanosecond loops ran at
3,368,024 and 21,224,415 iterations/s. At 128 MHz the rates were
7,529,008 and 42,568,222 iterations/s. Reduced CPU speed and restoration
both passed.

The network-core calibration run finished with zero failures. Both
verification captures gave the timings above with the committed divisors
of 17,001,607 and 3,009,210 (`586eb13f`). Both captures lost the final
failure count. The network core reported reduced CPU speed as unsupported.

### Timer setup compensation

TimerTest finished with zero failures on each core. The table gives
the compiled setup compensation and the signed error of each one-second
delay in the verification runs. The application core ran at 128 MHz
(`22cd55af`) and the network core at 64 MHz (`01995506`).

| DevNo | Device | App nsSetup (ns) | App error (us) | Net nsSetup (ns) | Net error (us) |
| ---: | --- | ---: | ---: | ---: | ---: |
| 0 | RTC0 | 0 | -355 | 0 | -304 |
| 1 | RTC1 | 0 | -340 | 0 | -292 |
| 2 | TIMER0 | 72,095 | +19 | 173,531 | +20 |
| 3 | TIMER1 | 77,407 | +21 | 178,063 | -10 |
| 4 | TIMER2 | 82,016 | -9 | 182,093 | -8 |

Over 200,000 us on the HF reference, the application RTCs counted 200,074
and 200,104 us. Both network RTCs counted 200,073 us. Their early wake
times are consistent with that clock-rate difference, so both ports keep
RTC setup compensation at zero.

### Application-core power

CorePowerTest reported capabilities `0x0000007f`. Before each of two
System OFF entries, three timer wakes and three button wakes from Standby
passed, with CPU/peripheral clocks and UART rate verified after resume.
Both System OFF wakes restarted with reset reason `0x00000100`. Retained
RAM passed on both restarts. In the non-retained region, zero of 8,192
words retained their test values on either restart. The first summary
showed 35 checks. UART truncation obscured both final failure counts.

## IBK-nRF54L15 hardware results

CoreClockTest passed at both boot frequencies on November 30, 2026. PCLK0
was 16 MHz in both runs. Runtime reduced CPU power mode was reported as
unsupported. The table gives the compiled loop rates and the three 100 ms
checks before runtime calibration. The 128 MHz rates are from `1502ab7d`.

| CPU (MHz) | usDelay loops/s | nsDelay loops/s | usDelay (us) | msDelay (us) | 1,000 nsDelay calls of 100 us (us) |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 64 | 10,665,773 | 21,307,071 | 100,001 | 99,997 | 99,975 |
| 128 | 21,332,398 | 42,641,827 | 100,000 | 99,998 | 99,981 |

TimerTest passed all 11 devices at 128 MHz. The signed errors below are
from the verification run with the setup times in `15533863`.

| DevNo | Device | Committed nsSetup (ns) | One-second error (us) |
| ---: | --- | ---: | ---: |
| 0 | GRTC channel 0 | 0 | -139 |
| 1 | GRTC channel 1 | 0 | -139 |
| 2 | GRTC channel 2 | 0 | -140 |
| 3 | GRTC channel 3 | 0 | -138 |
| 4 | TIMER00 | 57,271 | +2 |
| 5 | TIMER10 | 63,216 | -1 |
| 6 | TIMER20 | 57,206 | -4 |
| 7 | TIMER21 | 58,722 | -3 |
| 8 | TIMER22 | 60,531 | -2 |
| 9 | TIMER23 | 62,893 | -1 |
| 10 | TIMER24 | 63,336 | -1 |

Each GRTC channel counted 36 us ahead of the HF reference over 200 ms.
The early wake times are consistent with that clock-rate difference, so
the GRTC setup compensation stays at zero. The first `sDelay(1)` ran 108 us
short. With the LF clock running it ran 134 us short, and with all four
low-power timers held it ran 30 us long.

CorePowerTest reported zero failures in three completed runs of 33, 36
and 36 checks. Each run passed three Standby timer wakes and three button
wakes. CPU and peripheral clocks, UART rate, and static and stack RAM
passed after each resume. Three consecutive System OFF button wakes
produced reset reason `0x00000100`. Every restart passed RAM retention,
and zero of 8,192 words in the non-retained region kept their test values.
The fourth run passed its three timer wakes before the capture ended at
the button prompt.

## nRF54LM20A DK hardware results

CoreClockTest passed at 128 MHz with PCLK0 at 16 MHz. With the delay
factors from `c677cfb63`, a 100 ms request took 100,000 us with
`usDelay` and 99,999 us with `msDelay`. A thousand 100 us calls to
`nsDelay` took 99,979 us. The test reported reduced CPU power mode
unsupported. A separate 64 MHz boot measured 10,665,770 us loops/s and
21,312,266 ns loops/s. With these measured factors, the same checks
took 100,000, 99,997 and 99,974 us respectively. With the compiled-in factors from
`0ea21d5f`, the 64 MHz verification run measured 100,000 us for `usDelay`,
99,996 us for `msDelay` and 99,974 us for the repeated `nsDelay` calls
before calibration. CoreClockTest completed with zero failures.

Both TimerTest runs passed on all 11 timers. With the setup times from
`625ccbb86`, the one-second delay error on HF timers 4 through 10 fell
from +59 to +64 us before compensation to -3 to 0 us. Low-power timers
0 through 3 were within 2 us with zero compensation. The first call ran
33 us long, the call with the LF clock running 4 us long, and the call
with all low-power timers held 23 us long.

CorePowerTest reported capabilities `0x0000003f`. Three timer wakes and
three button wakes from Standby passed. The resume checks covered CPU and
peripheral clocks, UART rate, and static and stack RAM. The UART capture
shows zero failures in 33 checks before System OFF and in 36 checks after
wake. Three restarts reported reset reason `0x00000100`. Retained RAM
passed, and zero of 8,192 words remained unchanged in the non-retained
region.

## nRF9160 DK hardware results

At 64 MHz CPU and 16 MHz PCLK0, the initial 100 ms `usDelay` took
118,170 us. CoreClockTest passed with the startup divisors from
`077d5af4` (us 13,000,998 and ns 3,006,388). Before calibration,
`usDelay` and `msDelay` each took 100,001 us, and 1,000 calls to
`nsDelay` at 100 us each took 99,993 us. LF and HF clock requests
passed, as did all three PCLK cycles. Reduced CPU power mode was
reported unsupported.

TimerTest passed on both RTCs and all three HF timers. With the setup
times from `b8ca5604`, the one-second errors on devices 0 through 4
were +12, -7, +8, +11 and +14 us. Before compensation they were +164,
+181, +137, +139 and +143 us. The verification run measured +2,856 us
on the first call, -36 us with the LF clock running and +11 us with
both low-power timers held.

CorePowerTest reported capabilities `0x0000003f`. The first run passed
32 checks. After System OFF button wake, the second run passed 34 checks.
Each completed run passed three timer wakes and three button wakes from
Standby, including CPU and peripheral clock, UART rate, and static and
stack RAM checks after each resume. Both System OFF wakes reported reset
reason `0x00000100` and passed reset-on-wake and RAM retention. The third
run was waiting for a Standby button press when the capture ended.

## nRF9151 hardware results

At 64 MHz CPU and 16 MHz PCLK0, the initial 100 ms `usDelay` took
118,170 us. The measured divisors matched the nRF9160 values. With the
shared nRF91 defaults from `64c648af`, both `usDelay` and `msDelay`
took 100,001 us before calibration. A thousand 100 us `nsDelay` calls
took 99,993 us. CoreClockTest completed with zero failures.

TimerTest passed on both RTCs and all three HF timers. With the setup
times from `2649758c`, the one-second delay errors on devices 0 through
4 were +8, -15, +8, +11 and +15 us. The first call ran 3,147 us long.
With the LF clock running, the delay was 47 us short. With both RTCs
held, the delay was 11 us long.

CorePowerTest reported capabilities `0x0000003f` and reduced CPU power
mode unsupported. The initial run completed 32 checks. Its failure count
was lost in the UART capture. After System OFF button wake, the next run
passed all 34 checks, including reset-on-wake and RAM retention. Three
timer wakes and three button wakes from Standby passed, with CPU and
peripheral clocks, UART rate, and static and stack RAM checked on resume.
Both System OFF restarts reported reset reason `0x00000100`. The capture
ends during the third run at the Standby button prompt.

## STM32F0308-DISCO hardware results

The STM32F030R8 Cortex-M0 started at 48 MHz with PCLK0 at 48 MHz.
Shared LF and HF clock checks passed. Low-power mode selected 24 MHz and
performance mode restored 48 MHz. CoreClockTest reported four failures:
the startup-factor and measured-factor timing checks at each CPU speed.

At 48 MHz the first 100 ms sample reported 2180 us for `usDelay`, 818 us
for `msDelay` and 1108 us for 1000 calls to `nsDelay(100000)`. TIM6 ran
at 48 MHz and wrapped every 1.365 ms while interrupts were masked. Its
update flag records only one pending wrap. The 24 MHz measurements also
lost wraps. The board configuration now requests 250 kHz for TIM6, giving
a 262.144 ms counter period at both CPU speeds.

With TIM6 at 250 kHz, the two checks using the old defaults failed. Both
checks using the measured factors passed. Each timing column below gives
the elapsed microseconds for a 100 ms sample.

| CPU | Factors in use | usDelay | msDelay | 1000 x nsDelay(100000) |
| --- | --- | ---: | ---: | ---: |
| 48 MHz | Old defaults | 90924 | 90932 | 89856 |
| 48 MHz | Measured | 100004 | 100004 | 99856 |
| 48 MHz | Compiled-in, verification run | 100000 | 100008 | 99856 |
| 24 MHz | Old defaults | 81852 | 81860 | 90000 |
| 24 MHz | Measured | 99992 | 100000 | 99832 |
| 24 MHz | Compiled-in, verification run | 99992 | 100000 | 99832 |

The STM32F030x8 library now uses the measured usDelay and nsDelay rates:
2665553 and 5967882 loops/s at 24 MHz, and 4799209 and 11954892 loops/s
at 48 MHz. With these defaults from `d88639e5`, the first 100 ms timing
block passed at each speed before runtime calibration. Both runtime
calibration checks passed, the CPU returned to 48 MHz, and all three
peripheral clock cycles passed. CoreClockTest completed with zero failures.

TimerTest at 48 MHz reported zero low-power and seven HF timers. All seven
passed the count, frequency, single and continuous trigger, Disable/Enable
and PowerOff checks. The first `sDelay(1)` call returned in 62 us. Devices
0 to 6 (TIM6, TIM14, TIM16, TIM17, TIM15, TIM3, TIM1) returned in 67, 67,
55, 43, 44, 45 and 45 us. The call with the LF clock running took 62 us.
These nine checks account for all nine failures.

The F030 accepts timer interrupt priorities 0 to 3. The library requested
priority 5 for `sDelay`, so every TimerInit attempt failed before a trigger
was armed. The F030x8 managed library now sets `IRQ_PRIO_LOW=3` in Debug
and Release. With priority 3, TimerTest completed with zero failures at
48 MHz. Before compensation, the first `sDelay(1)` took 1000184 us
(+184 us). With the LF clock running the call took 1000173 us (+173 us).

| Device | Timer | Error before compensation (us) | Compiled setup (ns) | Error after compensation (us) |
| ---: | --- | ---: | ---: | ---: |
| 0 | TIM6 | +186 | 186604 | +11 |
| 1 | TIM14 | +181 | 181834 | -5 |
| 2 | TIM16 | +178 | 178480 | -9 |
| 3 | TIM17 | +187 | 187020 | +4 |
| 4 | TIM15 | +209 | 209750 | -4 |
| 5 | TIM3 | +234 | 234750 | -11 |
| 6 | TIM1 | +254 | 254688 | +10 |

With the setup times from `da8046a8`, all seven timers passed at 48 MHz.
The first `sDelay(1)` took 1000000 us and the call with the LF clock running
took 999990 us (-10 us). TimerTest completed with zero failures.

The initial CorePowerTest run reported capabilities `0x47`, reset reason
`0x01` and one failure in four checks. Reset reason stability, reduced CPU
power mode and performance restoration passed. Wake pin allocation failed:
the test requested priority 6 on a part with priorities 0 to 3. The run
reported retention registers, System OFF RAM retention and resumable timer
wake unsupported. It did not enter System OFF. The board now requests EXTI
priority 3. On the F030x8 a rising pin interrupt on PA0 or PC13 also arms
the corresponding WKUP input for System OFF.

With `2682c5f9`, wake pin configuration and rearm passed. At the first
Standby button prompt, pressing B2 RESET restarted the firmware with
reset reason `0x02` (reset pin). The capture ended at the same prompt,
before a B1 USER wake, System OFF entry or a final failure count.

The B1 USER (PA0) run started with reset reason `0x02`. All eight
completed runs reported 17 checks and zero failures. Each run passed
three button wakes from Stop, including CPU and peripheral clock, UART
rate, and static and stack RAM checks after each resume. Seven subsequent
boots reported `0x00000100` (`SYSTEM_RESET_WAKE_PIN`) after System OFF.
The capture ends at the eighth System OFF prompt. Capabilities were
`0x47` throughout. The port reported resumable timer wake, retention
registers and System OFF RAM retention unsupported.

### December 1 wake-pin retest

The STM32F0308-DISCO started with reset reason `0x00000001` (power on).
All six completed CorePowerTest runs reported 17 checks and zero failures.
Wake pin configuration and rearm passed on every boot. B1 USER on PA0
woke the MCU from Stop three times per run, for 18 wakes. After every
resume, the CPU and peripheral clocks, UART rate, and static and stack
RAM checks passed.

Five System OFF entries were followed by a new boot with reset reason
`0x00000100` (`SYSTEM_RESET_WAKE_PIN`). The capture ended at the sixth
System OFF prompt. Capabilities remained `0x47`. The port reported
resumable timer wake, retention registers and System OFF RAM retention
as unsupported.

## NUCLEO-L152RE hardware results

The STM32L152RET6 Cortex-M3 started at 32 MHz, switched to 16 MHz and
restored 32 MHz. Shared LF and HF clocks, the timer clock request and count
after release, and all three cycles on APB1 and APB2 passed. The first CoreClockTest run
reported two failures, one for the original delay factors at each CPU speed.
Both timing blocks passed after runtime calibration.

Elapsed times below are in microseconds for a requested 100 ms.

| CPU | Factors in use | usDelay | msDelay | 1000 x nsDelay(100000) |
| --- | --- | ---: | ---: | ---: |
| 32 MHz | Original defaults | 90920 | 90924 | 166856 |
| 32 MHz | Runtime calibration | 99988 | 99992 | 100136 |
| 32 MHz | Compiled-in, verification run | 99988 | 99988 | 100136 |
| 16 MHz | Original defaults | 90932 | 90936 | 166836 |
| 16 MHz | Runtime calibration | 100000 | 100004 | 99964 |
| 16 MHz | Compiled-in, verification run | 100000 | 100004 | 99964 |

The library uses the measured `usDelay` and `nsDelay` rates of 3199296 and
6393433 loops/s at 32 MHz, and 1599640 and 3189087 loops/s at 16 MHz.
With the factors from `5b9d1b66`, the first timing block passed at each speed
before runtime calibration. The repeated calibration returned the same four
rates, and CoreClockTest completed with zero failures.

TimerTest ran at 32 MHz on all nine HF timers and reported zero failures.
The first `sDelay(1)` took 1000182 us (+182 us). With the LF clock running,
the call took 1000138 us (+138 us). Both calls used an HF timer. The port
exposes no low-power timer devices.

| DevNo | Timer | One-second error before compensation (us) | Compiled setup (ns) | One-second error after compensation (us) |
| ---: | --- | ---: | ---: | ---: |
| 0 | TIM6 | +157 | 157750 | +5 |
| 1 | TIM7 | +172 | 172125 | -11 |
| 2 | TIM10 | +121 | 121562 | -1 |
| 3 | TIM11 | +132 | 132188 | +10 |
| 4 | TIM9 | +149 | 149031 | -4 |
| 5 | TIM2 | +168 | 168157 | -16 |
| 6 | TIM3 | +182 | 182719 | -1 |
| 7 | TIM4 | +197 | 197312 | +14 |
| 8 | TIM5 | +211 | 211875 | -2 |

With the setup times from `101d0699`, TimerTest again completed with zero
failures. The first `sDelay(1)` took 999999 us (-1 us). With the LF clock
running it took 999955 us (-45 us). The largest absolute per-timer error
fell from 211 us (TIM5) to 16 us (TIM2).

CorePowerTest on the NUCLEO-L152RE reported capabilities `0x67` and reset
reason `0x01` (power-on). The B1 (PC13) run completed 19 checks with zero
failures. Reset reason stability, backup-register write/read and invalid
index, reduced CPU power and performance restoration, and wake pin
configuration and rearm all passed. B1 woke the MCU from Stop three times.
CPU and peripheral clocks, UART rate, and static and stack RAM passed after
each resume.

The test reported resumable timer wake and System OFF RAM retention as
unsupported. The B1 configuration skipped System OFF.

With the external button on PA0 (WKUP1), the first boot reported reset
reason `0x02` (reset pin) and completed 19 checks with zero failures. Each
of the next three boots completed 20 checks with zero failures. Across
these four completed runs, PA0 woke the MCU from Stop 12 times. The CPU
and peripheral clocks, UART rate, and static and stack RAM passed after
each resume.

Four System OFF wakes restarted the firmware with reset reason `0x100`
(wake pin). All four boots passed the reset-on-wake check, which requires
the marker written to backup register 1 before System OFF. The capture
ended at the first Stop prompt of the fourth wake boot, before its final
check and failure totals.

### December 1 NUCLEO-L152RE B1 retest

CorePowerTest started with capabilities `0x67` and reset reason `0x02`
(reset pin). With the default B1 input on PC13, all 19 checks passed.
Wake pin configuration and rearm passed. B1 woke the MCU from Stop three
times. CPU and peripheral clocks, UART rate, and static and stack RAM passed
after each resume. Backup-register write/read and invalid-index checks also
passed.

The B1 build skipped System OFF. Resumable timer wake and System OFF RAM
retention were reported as unsupported.

### December 2 NUCLEO-L152RE PA0 retest

The Release build with `NUCLEO_L152RE_WAKE_PA0` passed 19 checks on the
initial boot and 20 on each of the next three completed boots, with zero
failures. All four System OFF wakes through PA0 (WKUP1) reported reset
reason `0x00000100` and passed the reset-on-wake check.

The capture shows 13 successful Stop wakes. The CPU and peripheral clocks,
UART rate, and static and stack RAM checks passed after each. The capture
ends at the second Stop prompt on the fifth boot.

## NUCLEO-L432KC hardware results

CoreClockTest ran on the STM32L432KC Cortex-M4 at 80 MHz and at 40 MHz
in reduced power mode. The initial run reported two failures, one in the
first delay timing block at each speed. Both runtime-calibrated blocks,
CPU restoration and all three APB test cycles passed.

| CPU (MHz) | Initial 100 ms usDelay (us) | Calibrated 100 ms usDelay (us) | us loop/s | ns loop/s |
| ---: | ---: | ---: | ---: | ---: |
| 80 | 72732 | 99956 | 9994965 | 26641846 |
| 40 | 72736 | 99976 | 4998230 | 13320923 |

These loop rates match the independent STM32L475VG measurements. The
STM32L432 Release retest with the factors from `7713b651` finished with
zero failures. The first timing block at each speed passed before runtime
calibration. Elapsed times below are in microseconds.

| CPU (MHz) | usDelay(100000) | msDelay(100) | 1000 x nsDelay(100000) | 1000 x usDelay(100) |
| ---: | ---: | ---: | ---: | ---: |
| 80 | 99956 | 99956 | 100016 | 100120 |
| 40 | 99972 | 99976 | 100132 | 100232 |

Runtime calibration reproduced both pairs of loop rates. CPU restoration
and all three test cycles on both APB domains passed.

### TimerTest at 80 MHz on NUCLEO-L432KC

Both runs on the STM32L432KC finished with zero failures. The table gives
the compiled-in setup times and the measured errors relative to one second.

| DevNo | Timer | Setup (ns) | Before compensation (us) | After compensation (us) |
| ---: | --- | ---: | ---: | ---: |
| 0 | LPTIM1 | 570450 | +570 | -10 |
| 1 | LPTIM2 | 564075 | +564 | +14 |
| 2 | TIM6 | 62750 | +62 | +1 |
| 3 | TIM7 | 72900 | +72 | +11 |
| 4 | TIM16 | 65425 | +65 | +4 |
| 5 | TIM15 | 76050 | +76 | +15 |
| 6 | TIM2 | 95200 | +95 | +2 |
| 7 | TIM1 | 103600 | +103 | +12 |

The first `sDelay(1)` took 1,000,555 us before compensation (+555 us)
and 1,000,006 us afterwards (+6 us). With the LF clock already running,
the error went from +582 to +11 us. With both low-power timers held, the
HF fallback went from +91 to +30 us. Both runs passed `sDelay(0)`.

### CorePowerTest on NUCLEO-L432KC

The STM32L432 project uses LPTIM1 for automatic wake from Stop 1.
For button wake, briefly connect A0 (PA0, WKUP1, CN4 pin 12) to GND at
each button prompt. The input uses the internal pull-up. The same contact
wakes the MCU from System OFF. The test checks a 4 KiB pattern in SRAM2
at `0x10000000` on the next boot.

The board reported capabilities `0x7f`. The initial boot (reset reason
`0x08`) completed 34 checks with zero failures. All four System OFF wakes
reported reset reason `0x100` and passed both reset-on-wake and the SRAM2
pattern check. The first three wake boots each completed 36 checks with zero
failures. The fourth wake boot reached its first button prompt after three
automatic timer wakes, where the capture ends.

Across the five boots, 15 LPTIM1 wakes and 12 PA0 wakes from Stop 1 passed.
CPU and peripheral clocks, UART rate, and static and stack RAM passed after
each of those 27 resumes. Some button prompts repeated before the next
confirmed wake. Some UART text around the reduced CPU power mode check was
garbled, but all four completed boot summaries were readable.

## B-L475E-IOT01A2 hardware results

CoreClockTest ran on the STM32L475VG Cortex-M4 using the STM32L476 Release
library. The first run reported two failures, one startup delay check at
each CPU speed. Runtime calibration passed at both speeds. CPU restoration,
shared LF and HF requests, and all three APB test cycles passed.

| CPU (MHz) | Initial 100 ms usDelay (us) | Calibrated 100 ms usDelay (us) | us loop/s | ns loop/s |
| ---: | ---: | ---: | ---: | ---: |
| 80 | 72732 | 99956 | 9994965 | 26641846 |
| 40 | 72736 | 99976 | 4998230 | 13320923 |

The Release verification run with the compiled-in factors from `f2115ba6`
finished with zero failures. The first timing block at each speed passed
before runtime calibration. All values below are elapsed microseconds.

| CPU (MHz) | usDelay(100000) | msDelay(100) | 1000 x nsDelay(100000) | 1000 x usDelay(100) |
| ---: | ---: | ---: | ---: | ---: |
| 80 | 99956 | 99956 | 100016 | 100116 |
| 40 | 99972 | 99976 | 100132 | 100236 |

Runtime calibration reproduced both pairs of loop rates. CPU restoration
passed. Both APB domains reported 40 MHz for requests of 40, 20 and 10 MHz
in all three test cycles.

### TimerTest at 80 MHz

Both runs on the STM32L475VG used the STM32L476 Release library and
finished with zero failures. The table gives the compiled-in setup times
and the signed errors for a one-second delay on each timer.

| DevNo | Timer | Setup (ns) | Before compensation (us) | After compensation (us) |
| ---: | --- | ---: | ---: | ---: |
| 0 | LPTIM1 | 571900 | +571 | -9 |
| 1 | LPTIM2 | 576750 | +576 | -5 |
| 2 | TIM6 | 67975 | +67 | +7 |
| 3 | TIM7 | 78600 | +78 | -13 |
| 4 | TIM16 | 72375 | +72 | +11 |
| 5 | TIM17 | 82975 | +82 | -9 |
| 6 | TIM15 | 102975 | +102 | +10 |
| 7 | TIM2 | 115825 | +115 | -7 |
| 8 | TIM3 | 118750 | +118 | -4 |
| 9 | TIM4 | 129150 | +129 | +7 |
| 10 | TIM5 | 140375 | +140 | -13 |
| 11 | TIM1 | 148575 | +148 | -5 |
| 12 | TIM8 | 162100 | +162 | +9 |

The first `sDelay(1)` took 1,000,559 us before compensation (+559 us)
and 999,980 us after compensation (-20 us). With the LF clock already
running, the error fell from +579 to -11 us. With both low-power timers
held, the HF fallback error fell from +97 to +5 us. Both runs passed
`sDelay(0)`.

### CorePowerTest

The STM32L475VG reported capabilities `0x7f`. The initial boot (reset
reason `0x02`) completed 34 checks with zero failures. The blue USER button
on PC13 (WKUP2) then woke the board from System OFF three times. Each boot
reported reset reason `0x100` and passed both reset-on-wake and the 4 KiB
SRAM2 retention check at `0x10000000`.

The first two System OFF wake boots each completed 36 checks with zero
failures. On the third wake boot, the capture ends at the first button
prompt after three automatic timer wakes. Across all four boots, 12 LPTIM1
wakes and nine button wakes from Stop 1 passed. The CPU and peripheral
clocks, UART rate, and static and stack RAM checks passed on every resume.

## STM32WBA65I-DK1 hardware results

CoreClockTest on the STM32WBA65 Cortex-M33 finished with zero failures.
The first timing block at each CPU speed used the compiled-in factors.
TIM16 ran at 250 kHz for the elapsed-time measurements.

| CPU mode | usDelay(100000), us | msDelay(100), us | 1000 x nsDelay(100000), us | us loop/s | ns loop/s |
| --- | ---: | ---: | ---: | ---: | ---: |
| Performance, 100 MHz | 99964 | 99964 | 100040 | 16659882 | 33325196 |
| Low power, 50 MHz | 99972 | 99976 | 100124 | 8330445 | 16662598 |

Runtime calibration also passed at both speeds. The CPU returned to 100 MHz.
The LF and HF shared-clock and timer-request checks passed. In all three
PCLK cycles, domains 0, 1 and 2 reported 100 MHz for requests of 100, 50
and 25 MHz. The test reported HF and LF RC calibration as unsupported or failed.

### TimerTest at 100 MHz

Both runs finished with zero failures. The first `sDelay(1)` took
1,007,480 us before compensation and 1,006,777 us after compensation
(+7,480 and +6,777 us). Each subsequent per-timer measurement used the
device indicated below.

| DevNo | Timer | Error before compensation (us) | Compiled setup (ns) | Error after compensation (us) |
| ---: | --- | ---: | ---: | ---: |
| 0 | LPTIM1 | +701 | 701540 | -1 |
| 1 | LPTIM2 | +674 | 674490 | +3 |
| 2 | TIM16 | +24 | 24160 | -7 |
| 3 | TIM17 | +28 | 28610 | -2 |
| 4 | TIM2 | +34 | 34960 | +4 |
| 5 | TIM3 | +39 | 39710 | +9 |
| 6 | TIM4 | +44 | 44450 | +13 |
| 7 | TIM1 | +49 | 49090 | -12 |

With the LF clock already running, the one-second error fell from +679 to
+6 us. With both low-power timers held, the HF fallback error fell from
+33 to +2 us.

### CorePowerTest on PC13

The initial boot reported capabilities `0x77` and reset reason `0x02`.
Three Standby button wakes passed on PC13, including clock, UART rate and
static/stack RAM checks after each resume. Resumable timer wake reported
unsupported. The summary showed 22 checks and zero failures before System OFF.
Pressing the button after the System OFF prompt produced no new UART banner.

With the diagnostic UART disabled before System OFF, the initial boot
(reset reason `0x08`) passed all 22 checks. Four PC13 wakes then reported
reset reason `0x100`. Reset-on-wake and retained SRAM2 passed on every
wake. All 8192 words in the 32 KB SRAM1 drop region still matched on each
wake. The three completed wake boots each reported one failure in 25
checks. The fourth capture ended during the Standby cycles.

The drop region at `0x20068000` is in SRAM1 page 7. The original port
selected the page 1 bit for every SRAM1 address. The revised port selects
`PWR_CR1.R1RSB567` for pages 5 through 7.

With the page-selection fix (`9cfe65bb`), the initial boot (reset reason
`0x02`) passed 22 checks. Each of four PC13 System OFF wakes reported
`0x100`, passed SRAM2 retention, and found all 8192 SRAM1 words unchanged.
Each wake boot reported one failure in 25 checks. All 15 resumable Standby
button wakes passed across the five boots. The UART capture does not show
the power and debug register values at System OFF entry. The cause of
SRAM1 retaining the pattern remains open.

The retention trace build passed both RAM checks on all four PC13 System
OFF wakes. Each boot reported reset reason `0x100`, preserved the SRAM2
pattern, and found 0 of 8192 SRAM1 words unchanged. The initial boot
reported zero failures in 22 checks. The first three wake boots each
reported zero failures in 25 checks. The fourth capture ended before the
summary.

| When sampled | Registers | Interpretation |
| --- | --- | --- |
| Before WFI | `PWR_CR1=0x24`, `SCB_SCR=0x04` | Standby and deep sleep selected. SRAM2 retention enabled, SRAM1 pages 5 through 7 retention disabled. |
| Before WFI | `DBGMCU_SCR=0x000c0000`, `DHCSR=0x03000000` | Both DBG_STANDBY and C_DEBUGEN clear. |
| Before WFI and after reset | `PWR_WUCR1=0x02` at entry, `PWR_SR=0x04` and `PWR_WUSR=0x02` on boot | WKUP2 enabled at entry. Standby and WKUP2 flags set after wake. |

The values were identical on all four wakes. The trace build writes the
entry values to backup registers before WFI. The failing Release runs have
no corresponding register capture.

In the normal Release retest, the initial boot (reset reason `0x02`)
reported zero failures in 22 checks. All seven PC13 System OFF wakes
reported reset reason `0x100` and passed reset-on-wake. SRAM2 retained its
pattern, and 0 of 8192 words in the SRAM1 test region matched the pattern
on every wake. The first six wake boots each reported zero failures in 25
checks. The seventh capture ended at the first Standby prompt after both
RAM checks passed. Across the seven completed boots, all 21 Standby button
wakes passed the CPU/peripheral clock, UART rate and static/stack RAM checks.

## NUCLEO-G474RE hardware results

The STM32G474RE Cortex-M4 started at 170 MHz with PCLK0 at 85 MHz.
The shared LF and HF clock checks passed, including timer operation after
release. Low-power mode selected 85 MHz and performance mode restored
170 MHz. Both peripheral clocks returned the requested 85, 42.5 and
21.25 MHz across three cycles and passed restoration.

The initial CoreClockTest run reported four failures. The table shows the elapsed
microseconds reported for a 100 ms request. TIM6 wrapped repeatedly while
interrupts were masked, so these readings lost elapsed time.

| CPU | Delay factors | usDelay | msDelay | 1000 x nsDelay(100000) |
| --- | --- | ---: | ---: | ---: |
| 170 MHz | Compiled-in | 640 | 255 | 565 |
| 170 MHz | Runtime measured | 490 | 490 | 495 |
| 85 MHz | Compiled-in | 1028 | 1029 | 604 |
| 85 MHz | Runtime measured | 1282 | 511 | 603 |

With TIM6 at 250 kHz, its 16-bit counter spans 262.144 ms. The next run
reported two failures, both in the first timing block. The runtime
calibration passed at both speeds. Elapsed times below are in microseconds
for a 100 ms request.

| CPU | Delay factors | usDelay | msDelay | 1000 x nsDelay(100000) |
| --- | --- | ---: | ---: | ---: |
| 170 MHz | Old defaults | 72728 | 72728 | 100024 |
| 170 MHz | Runtime measured | 99952 | 99948 | 99956 |
| 170 MHz | Compiled-in, verification run | 99952 | 99952 | 99956 |
| 85 MHz | Old defaults | 72732 | 72732 | 100064 |
| 85 MHz | Runtime measured | 99972 | 99972 | 100064 |
| 85 MHz | Compiled-in, verification run | 99972 | 99972 | 100064 |

The verification run used the rates below, compiled into the STM32G474
library at `24f42767`. The first timing block passed at each speed before
runtime calibration. The largest error in those six 100 ms measurements
was +64 us. Both runtime checks also passed, and CoreClockTest finished
with zero failures. HF RC calibration reported `UNSUPPORTED or failed`.

| CPU | usDelay loops/s | nsDelay loops/s |
| --- | ---: | ---: |
| 85 MHz | 10621430 | 28320313 |
| 170 MHz | 21238968 | 56610108 |

### TimerTest at 170 MHz

The first `sDelay(1)` took 1,005,883 us (+5,883 us) and passed. All 13
timers passed the count, trigger and lifecycle checks. TimerTest reported
15 failures: ten individual one-second delays, three attempts to hold the
timers needed for a measurement, and two final one-second delays.

| DevNo | Timer | Error from one second (us), initial run | Error after clock fix (us) | Measured setup (ns) | Compensated error (us) |
| ---: | --- | ---: | ---: | ---: | ---: |
| 0 | LPTIM1 | -121085 | +882 | 882647 | -181 |
| 1 | TIM6 | -121817 | +9 | 9541 | +9 |
| 2 | TIM7 | -121845 | +12 | 12682 | +12 |
| 3 | TIM16 | -121820 | +7 | 7047 | +6 |
| 4 | TIM17 | -121847 | +10 | 10236 | +10 |
| 5 | TIM15 | -121844 | +13 | 13824 | +13 |
| 6 | TIM2 | -121835 | +22 | 22400 | -8 |
| 7 | TIM3 | -121800 | +24 | 24718 | -6 |
| 8 | TIM4 | -121833 | +24 | 24035 | -7 |
| 9 | TIM5 | -121800 | +27 | 27342 | -3 |
| 10 | TIM1 | No measurement | +29 | 29047 | -2 |
| 11 | TIM8 | No measurement | +33 | 33718 | +3 |
| 12 | TIM20 | No measurement | +36 | 36906 | +6 |

With the LF clock running, the delay was 121,066 us short. With LPTIM1 held,
the HF fallback was 121,840 us short. On the G4, a second LF clock request
returned the first user's startup wait, so `sDelay` subtracted time spent
before the call. A request for the running oscillator now reports zero wait.
The G474 test also reserves eleven held-timer slots so it can reach TIM20
while the reference timer is in use.

With those fixes (`4a881e26`), TimerTest completed with zero failures
and measured all 13 timers before compensation. The first `sDelay(1)`
took 1,006,084 us (+6,084 us). In the separate end-of-run checks, the delay
was 913 us long with the LF clock running and 17 us long with LPTIM1 held.

With the setup times from `27b1d3fd` compiled in, all 13 timers passed
and TimerTest reported zero failures. The first `sDelay(1)` took 1,004,887 us
(+4,887 us). The final LF-clock-running check took 999,723 us (-277 us), and
the HF fallback with LPTIM1 held took 1,000,017 us (+17 us).

### CorePowerTest on B1

The board configuration keeps System OFF as Standby with SRAM2 retained:
`WAKE_BUT_SYSTEM_OFF` is set, B1 (PC13, WKUP2) wakes on a rising level with
the pull-down kept by PWR PDCRC and APC, and 4096 bytes at `0x20014000`
(the start of SRAM2) carry the retention marker. The test reported
capabilities `0x77`.

The first run reported one failure. The board file did not define a RAM
retention region and the test counted that as a failure instead of
unsupported. The next run reported another failure, an empty retain range
that `SystemRamRetain` accepted. Both are fixed (`62d597dc1`, `991b2d25f`).

The following run passed every check, but B1 did not wake the MCU from
System OFF. The pin interrupt worked, since Standby wake from Stop passed in
every cycle, but only the F030x8 and L152xE pin drivers armed the power off
wake. On the G4 `SystemWakePin` was never called, so `SystemPowerOff` set no
EWUP bit. The pin driver now arms the wake of a WKUP pin on the L4, L4+, G4
and H7 as well (`dfb9179d1`).

With that fix, two captures ran the test across System OFF:

| Capture | Boots | System OFF wakes | Result |
| --- | ---: | ---: | --- |
| First | 6 | 5 | Zero failures in each completed boot |
| Second | 21 | 20 | Zero failures in each completed boot |

The first boot (reset reason `0x08`, power-on) completed 21 checks. Every
later boot reported reset reason `0x100` (wake pin) and completed 23 checks,
including "System OFF reset-on-wake" and "RAM retention after System OFF".
Each boot also passed three Standby cycles on B1, with CPU and peripheral
clocks, UART rate and static and stack RAM checked after every resume. Both
captures end at a Standby prompt, where the capture was stopped. Resumable
timer wake is reported as unsupported.

## LPCXpresso54628 hardware results

CoreClockTest Release on the LPC54628 Cortex-M4F started at 220 MHz with
PCLK0 at 220 MHz. Low-power mode ran at 110 MHz. The table compares the
first 100 ms timing block with the block after runtime calibration.

| CPU | Startup usDelay / msDelay (us) | Calibrated usDelay / msDelay (us) | Measured us loop/s | Measured ns loop/s |
| --- | --- | --- | ---: | ---: |
| 220 MHz | 72731 / 72731 | 99934 / 99933 | 27480698 | 73272706 |
| 110 MHz | 72733 / 72733 | 99951 / 99951 | 13742447 | 36636353 |

The baseline reported three failures. The startup delays exceeded the
2 percent tolerance at both speeds. The shared LF clock check also failed.
The LPC546xx shared LF enable function returned false unconditionally. The shared HF clock, HF timer, CPU restoration and all three PCLK
cycles passed.

The Release verification run with the factors from `27c448d0` passed the
2 percent delay check at both speeds before runtime calibration. The first
100 ms timing block at each speed measured:

| CPU | usDelay (us) | msDelay (us) | 1000 x 100 us nsDelay (us) |
| --- | ---: | ---: | ---: |
| 220 MHz | 99934 | 99934 | 99959 |
| 110 MHz | 99951 | 99951 | 99987 |

Runtime calibration reproduced both pairs of loop rates. The test reported
one failure, the shared LF clock request.

CoreClockTest Release at `1969cc63` completed with **0 failures**. The
shared LF and HF requests passed, and the HF timer continued counting
after release. Both the compiled-in and measured delay factors passed at
220 and 110 MHz. Before runtime calibration, the 100 ms `usDelay` measured
99,934 us at 220 MHz and 99,951 us at 110 MHz. The CPU returned to 220 MHz.
Across all three request and restore cycles, the reported rates were
220 MHz for clock 0 (AHB), 12 MHz for clock 1 (FRO) and 220 MHz for clock 2
(main clock). HF RC calibration printed `UNSUPPORTED or failed`.

TimerTest Release ran at 220 MHz with five high-frequency timers and zero
low-power timers. The first `sDelay(1)` took 1,000,009 us (+9 us).
All five devices passed their individual checks with zero setup compensation.

| DevNo | Timer | Timer clock | Baseline error (us) | Measured setup (ns) |
| ---: | --- | ---: | ---: | ---: |
| 0 | CTIMER3 | 12 MHz | +8 | 8500 |
| 1 | CTIMER4 | 12 MHz | +9 | 9417 |
| 2 | CTIMER0 | 220 MHz | +11 | 11583 |
| 3 | CTIMER1 | 220 MHz | +12 | 12583 |
| 4 | CTIMER2 | 220 MHz | +17 | 17250 |

The baseline reported one failure when the separate LF clock request returned
false. The shared TimerTest checks the LF request independently of the number
of low-power timers.

With the shared LF clock and the setup values above, TimerTest Release at
`1969cc63` completed with **0 failures**. The one-second delay measured
1,000,009 us on the first call and with the LF clock already running. With
devices 0 through 4 tested individually, the errors were +8, +9, +24, +34
and +7 us, respectively. All five passed frequency selection and restoration,
count comparison against a reference timer, single and continuous triggers, and
reinitialization after PowerOff.

CorePowerTest reported **32 checks and 0 failures** in each of the two
summaries. Each run completed three automatic Standby wakes using CTIMER3
and three button wakes using SW4 (P0.4). After each resume, the CPU and
peripheral clock rates, UART rate, and static and stack RAM checks passed.
The LPC54628 uses ordinary Sleep for this test. SW4 cannot wake the MCU
from Deep power-down.

[RtcPowerOffTest](../../ARM/NXP/LPC546xx/LPC54628/exemples/RtcPowerOffTest) verified **three consecutive RTC alarm wakes from System OFF**.
SW4 started each test. The application armed alarm 0 five seconds ahead,
saved the expected match and a test marker in RTC backup registers 5 and 6,
then called `SystemPowerOff()`. On each restart, the marker survived and
RTC `COUNT` equaled both `MATCH` and the saved value (946684817, 946684826
and 946684835, respectively). Before RTC initialization, `CTRL` was `0x94`
on every wake, with the counter enabled, Deep power-down alarm wake enabled
and the 1 Hz alarm flag set. `SystemResetReason()`
reported `0x01` (`SYSTEM_RESET_POWERON`) each time. The retained alarm
evidence identifies the wake source.

## RP2 hardware results

CoreClockTest, TimerTest and CorePowerTest passed on all three core 0 targets.
CoreClockTest verified CPU speed restoration and switched PCLK0 to the
frequency shown below before restoring its startup frequency. The delay
errors are the largest absolute differences reported for the individual
one-second timer delays in the verification run.

On December 2, 2026, the Pico RP2040 ran the Release CoreClockTest from
`19172495` with zero failures. Across three cycles, requests for 62.5 and
31.25 MHz returned the configured 125 MHz peripheral clock. With the console
UART disabled, a 12 MHz request also returned 125 MHz, and readback and
restoration passed. The compiled and measured delay factors passed at both
125 and 62.5 MHz.

On the Pico 2 RP2350 Arm core, the same Release CoreClockTest finished with
zero failures. Requests for 75 and 37.5 MHz returned 150 MHz in all three
cycles. With the console UART disabled, the 3 MHz request also returned
150 MHz. Readback and restoration passed. The compiled and measured delay
factors passed at 150 and 75 MHz.

The Pico 2 RP2350 RISC-V Release CoreClockTest also completed with zero
failures. PCLK0 stayed at 150 MHz through three cycles of 75 and 37.5 MHz
requests and the 3 MHz request with the console UART disabled. Clock
restoration passed. The 100 ms delay checks passed at both CPU speeds.
The measured delay call overhead was 13 cycles at 150 MHz and 9 at 75 MHz.

The PCLK0 selections in the table describe the earlier firmware.

| Board and core | CPU speeds (MHz) | PCLK0 selection (MHz) | Timer devices tested | Largest per-timer delay error | First `sDelay(1)` error |
| --- | --- | ---: | --- | ---: | ---: |
| Pico RP2040 Arm | 125, 62.5 | 12 | 4 alarms and SysTick | 0 us at printed precision | +869 us |
| Pico 2 RP2350 Arm | 150, 75 | 3 | 8 alarms and SysTick | 1 us | +107 us |
| Pico 2 RP2350 RISC-V | 150, 75 | 3 | 4 low-power and 4 high-frequency alarms | 4 us | +88 us |

CorePowerTest passed 32 checks per target, including three Standby timer
wakes and three button wakes. CPU and peripheral clocks, UART rate, and
static and stack RAM passed after every resume. All three ports report
System OFF and System OFF RAM retention as unsupported. Sleep current
measurement is deferred.

CoreClockTest supplied these Arm delay calibration points. The rates are
stored in `SystemCoreClockUpdate()` and used when the CPU frequency changes.

| Target | CPU (MHz) | Microsecond loop (iterations/s) | Nanosecond loop (iterations/s) |
| --- | ---: | ---: | ---: |
| RP2040 Arm | 62.5 | 7,811,696 | 20,805,569 |
| RP2040 Arm | 125 | 15,609,176 | 41,628,891 |
| RP2350 Arm | 75 | 12,499,552 | 24,976,413 |
| RP2350 Arm | 150 | 24,997,396 | 49,978,796 |

## CoreClockTest coverage

- Startup CPU frequency, CPU reduced-speed mode and performance restoration.
- Shared LF and HF clock enable and disable. For each available timer class,
  use one timer and check that it keeps counting after the test releases its
  clock requests.
- `usDelay` and `msDelay` of 100 ms and 1000 `nsDelay` of 100 us at the
  highest and the lowest CPU frequency, timed by the HF timer with the
  interrupts off, each within 2 percent (98,000 to 102,000 us). `nsDelay`
  is for short delays, so it is timed in calls of 100 us; the time of 1000
  `nsDelay` of 1 us is printed, it shows the time of a call besides its
  loop. A port without a low power mode is checked at its one frequency.
- Numbered peripheral clock requests, actual rate, readback, restoration
  and invalid indices.
- One calibration request for each configured RC oscillator where supported.
- With `CORE_CLOCK_TEST_DELAY_CALIBRATION`, during porting: at both
  frequencies the delay factors are measured, with DWT where available or
  from the HF timer times. The delays are timed again with the measured
  factors, within 2 percent, before the factors, the divisors and the two
  `CalcDelayFactor` points are printed. The factors of the code are back
  after each measurement. The port puts the printed values in its code,
  and a second run without calibration checks them. A flash-limited MCU can
  leave calibration off.

Timer trigger modes, callbacks, rollover and device power-off belong in the
timer tests. On SAM D, run `python3 tests/samd/run_timer.py` for those drivers.

### CoreClockTest measurements used by the ports

The table gives the measured microsecond and nanosecond loop divisors,
in cycles per loop multiplied by one million. Ports that interpolate
store the equivalent loop rates in iterations per second.
These measurements came from CoreClockTest. TimerTest measures sDelay
separately.

Five-NOP `usDelay` loop, measured so far. SAMD11 Xplained Pro, November
29, 2026: three CoreClockTest runs with the converted rates, the same times
in each, gave usDelay 99,973 us at 48 MHz and 99,941 us at 24 MHz, msDelay
99,973 and 99,952 us. The rates in the code come from those times, as
`DelayCalibrationFromTimer` calculates them: 5,998,491 and 2,998,687 loops
per second, divisors 8,002,012 and 8,003,502. 1000 `nsDelay` of 100 us
took 100,171 and 100,213 us, 1000 of 1 us 1,152 and 1,307 us. 0 failures.
Four runs with those rates in the code, the same times in each: usDelay
100,000 us at 48 and 24 MHz, msDelay 100,000 and 100,011 us, 1000 `nsDelay`
of 100 us 100,171 and 100,218 us, 1000 of 1 us 1,152 and 1,301 us. 0
failures.

SAMD21 Xplained Pro, November 29, 2026: four CoreClockTest runs with the
converted rates gave usDelay 99,963 us at 48 MHz and 99,920 to 99,925 us at
24 MHz, msDelay 99,968 and 99,931 us. The rates in the code come from the
48 MHz time and the mean 24 MHz time, 99,923.75 us: 5,998,603 and
2,998,624 loops per second, divisors 8,001,863 and 8,003,671. 1000
`nsDelay` of 100 us took 100,176 and 100,219 us, 1000 of 1 us 1,147 and
1,301 us. 0 failures. Four runs with those rates in the code, the same
times in each: usDelay 100,000 us at 48 and 24 MHz, msDelay 100,000 and
100,005 us, 1000 `nsDelay` of 100 us 100,176 and 100,218 us, 1000 of 1 us
1,152 and 1,301 us. 0 failures.

SAM4L Xplained Pro, November 29, 2026, RC clock at 39,596,160 and
19,798,080 Hz on this boot: CoreClockTest with the converted rates gave
usDelay 88,878 and 88,859 us, 11 percent short: the five-NOP loop takes 8
cycles, not 9. DWT measured 4,948,883 and 2,474,078 loops per second,
8.0010 and 8.0022 cycles per loop; the code uses them. The second timing
with the measured factors failed as well, 88,882 us: `SystemCoreClockGet()`
set the factors of the code again when the HF timer requested its clock.
It now sets them only when the CPU clock changed. Three runs with the new
rates and that change, the RC clock between 39,591,808 and 39,601,152 Hz:
usDelay 99,994 to 100,003 us and msDelay 99,996 to 100,006 us at both CPU
speeds, the timing with the measured factors PASS, 0 failures. The measured
cycles per loop were 8.0009 to 8.0010 and 8.0018 to 8.0025, the code has
8.0010 and 8.0022.

RA4M1, November 29, 2026: three CoreClockTest runs with the converted rates,
the same times in each: usDelay 99,992 us at 48 MHz and 99,984 us at 24 MHz.
DWT measured 5,999,198 and 2,999,198 loops per second, 8.0011 and 8.0021
cycles per loop, and with them both delays took 100,000 us; the code uses
them. 1000 `nsDelay` of 100 us took 100,139 and 100,276 us with the
factors of the code. 0 failures. Three runs with those rates in the code,
the same times in each: usDelay and msDelay 100,000 us at 48 and 24 MHz,
the DWT rates within 1 ppm of the code, 0 failures.

nRF52832, November 29, 2026, at 64 MHz: two CoreClockTest runs with the
converted divisor 8,001,042 gave usDelay 99,993 us. DWT measured 8,000,493
cycles per million loops, and with it usDelay took 100,000 us; the code uses
it. 1000 `nsDelay` of 100 us took 100,038 us. 0 failures. Two runs with
that divisor in the code: usDelay 100,000 us, msDelay 100,001 us, the DWT
divisor 8,000,503, 0 failures.

nRF52840 DK, November 29, 2026, at 64 MHz: two CoreClockTest runs with the
converted divisor 8,001,174 gave usDelay 99,992 us. DWT measured 8,000,535,
and with it usDelay took 100,000 us. 1000 `nsDelay` of
100 us took 100,131 us. 0 failures. Two runs with that divisor in the
code: usDelay 100,000 us, msDelay 99,999 us, the DWT divisor 8,000,549,
0 failures.

nRF5340 Audio DK network core, November 29, 2026, at 64 MHz: CoreClockTest
with the converted divisor 18,003,229 gave usDelay 94,437 us, 1 failure:
the five-NOP loop takes 17 cycles, not 18. The divisor from that time, as
`DelayCalibrationFromTimer` calculates it, is 17,001,715; the delay timed
with the measured factors took 99,999 us. 1000 `nsDelay` of 100 us took
100,228 us. Part of the console output was lost in that run. Four runs
with that divisor in the code: usDelay 99,999 us, msDelay 100,000 us, the
measured rate 3,764,350 loops per second against 3,764,326 in the code, 0
failures; console output was lost again in each.

nRF5340 Audio DK application core, November 29, 2026: CoreClockTest with
the converted rates gave usDelay 113,326 us at 128 MHz and 111,753 us at 64
MHz, 2 failures: the five-NOP loop takes 17 and 19 cycles, the ten-NOP loop
took 20 and 22. DWT measured 7,529,084 and 3,368,067 loops per second, and
with them both delays took 100,001 us; the code uses them. 1000 `nsDelay`
of 100 us took 100,224 and 100,434 us. Part of the console output was lost.
Two runs with those rates in the code: usDelay and msDelay 100,001 us at
both speeds, the DWT rates 7,529,008 and 3,368,024, 0 failures.

nRF54L15, November 29, 2026, at 128 MHz (the low power mode was not
available in that build): CoreClockTest with the converted rates gave
usDelay 199,978 us, 1 failure. The five-NOP loop takes 6 cycles, the
ten-NOP loop took 8: the NOPs pair, 5 of them save 2 cycles. DWT measured
21,332,829 loops per second, and with it the delay took 100,001 us; the
code uses it, and the 64 MHz point with the same 6.0001 cycles per loop.
1000 `nsDelay` of 100 us took 100,050 us. The nRF54LM20 rate was estimated from its ten-NOP rate using the same
two-cycle adjustment. Two runs
with that rate in the code: usDelay 100,002 us, msDelay 100,001 us, the
DWT rate 21,332,398, 0 failures. The nRF54L has no run time CPU speed
change: the 64 MHz point needs a build at 64 MHz.

nRF54L15, November 29, 2026, at 64 MHz, `g_McuOsc.CoreFreq` 64000000:
two CoreClockTest runs, 0 failures. With the estimated rate usDelay took
100,006 us and 1000 `nsDelay` of 100 us 100,116 us. DWT measured
10,665,773 us loops and 21,307,071 ns loops per second, and with them the
delays took 100,000 and 99,974 us: the code uses these rates. The first
boot after 128 MHz images took a HardFault: the retained 128 MHz was
lowered on the running CPU. `SystemInit()` now writes the lower frequency
and resets.

The us divisors below were measured on the ten-NOP `usDelay` loop. The
loop now has five NOPs: the code uses these divisors less 5 cycles per
loop until each MCU is measured again with CoreClockTest. The usDelay and
msDelay times of the second table are for the ten-NOP loop.

| Target | CPU (Hz) | us divisor | ns divisor |
| --- | ---: | ---: | ---: |
| nRF52840 DK | 64,000,000 | 13,001,174 | 3,000,210 |
| nRF5340 application | 64,000,000 | 22,003,531 | 3,000,390 |
| nRF5340 application | 128,000,000 | 20,001,600 | 3,000,180 |
| nRF5340 network | 64,000,000 | 23,003,229 | 3,000,329 |
| nRF9160 DK and nRF91x1 DK | 64,000,000 | 16,001,920 | 3,000,270 |
| SAMD11D14AM | 24,000,000 | 13,008,200 | 3,002,010 |
| SAMD11D14AM | 48,000,000 | 13,004,165 | 3,000,990 |
| SAM4LC8C | 19,804,096 | 14,005,468 | 3,000,780 |
| SAM4LC8C | 39,608,192 | 14,002,244 | 3,000,390 |

CoreClockTest also measured a 100 ms delay on each board with runtime
calibration disabled. All seven targets reported zero failures. Times below
are in microseconds.

| Target | CPU (Hz) | usDelay | msDelay | nsDelay |
| --- | ---: | ---: | ---: | ---: |
| nRF52840 DK | 64,000,000 | 99,998 | 100,000 | 99,999 |
| nRF5340 application | 128,000,000 | 99,998 | 100,000 | 100,000 |
| nRF5340 application | 64,000,000 | 99,996 | 100,000 | 99,999 |
| nRF5340 network | 64,000,000 | 99,996 | 100,001 | 100,000 |
| nRF9160 DK | 64,000,000 | 99,997 | 100,000 | 100,000 |
| nRF91x1 DK | 64,000,000 | 99,997 | 100,000 | 100,000 |
| SAMD11D14AM | 48,000,000 | 99,995 | 100,011 | 100,000 |
| SAMD11D14AM | 24,000,000 | 99,995 | 100,016 | 99,994 |
| SAM4LC8C | 39,614,848 | 99,996 | 100,000 | 100,000 |
| SAM4LC8C | 19,807,424 | 99,984 | 99,990 | 99,997 |

SAM4L Xplained Pro again after e8cfe4baa, where `CalcDelayFactor` keeps the
measured cycles per loop outside its two points. The RC clock gave 39,586,432
and 19,793,216 Hz on this boot. The low rate is under the 19,804,096 Hz
point, so the factors there come from the scaled point: usDelay 99,985 us,
msDelay 99,991 us and nsDelay 99,997 us. At 39,586,432 Hz they were 99,997,
99,997 and 100,000 us. The divisors measured on this boot, 14,001,828 and
14,003,369 for usDelay and 3,000,390 and 3,000,690 for nsDelay, are within
0.02 percent of the ones in the code. 0 failures.

SAM4L Xplained Pro, November 30, 2026, two CoreClockTest runs at 770656b73,
0 failures, the RC clock at 39,604,608 and 39,593,600 Hz. The 100 ms delays
with the factors of the code and with the measured ones were within 0.01
percent at both speeds: usDelay 99,997 to 100,003 us, msDelay 99,992 to
100,000 us, nsDelay 99,861 to 100,000 us (single calls, the low speed was
19,802,304 and 19,796,800 Hz). The usDelay divisors measured, 8,000,955 and
8,001,110 at the high speed and 8,002,482 and 8,002,160 at the low one, match
the 8.0010 and 8.0022 of the code. The nsDelay divisors came out 3,005,140 and
3,006,281 at the high speed and 3,013,515 and 3,013,489 at the low one, 0.15
and 0.4 percent over the 3.0004 and 3.0008 of the code. That is the call
overhead: the measure times 1000 calls of 100 us, and the lines of the test show
it, 1000 nsDelay of 1 us taking 1,222 to 1,225 us at the high speed and 1,383
to 1,390 us at the low one, about 8 cycles a call at both. 8 cycles over the
3,960 and 1,980 of a call of 100 us is the 0.15 and 0.4 percent. The factors
of the code are not changed. "HF RC calibration" and "LF RC calibration" are
UNSUPPORTED, as before.

SAMD11 Xplained Pro after e8cfe4baa, calibration off: the same times as the
run above, 99,995, 100,011 and 100,000 us at 48 MHz and 99,995, 100,016 and
99,994 us at 24 MHz, as both rates are measured points. 0 failures.

R9A02, November 30, 2026, two CoreClockTest runs at 48 and 24 MHz after
479b98080 and 3ff544cd0, 0 failures. The RISC-V delays wait on mcycle with
factors from the CPU clock, so "Delay calibration: UNSUPPORTED" is expected.
Every result is the same number of cycles at both clocks:

| Timed | 48 MHz | 24 MHz | Beyond the count |
| --- | --- | --- | --- |
| usDelay of 100 ms | 100,013 to 100,016 us | 100,030 to 100,032 us | 624 to 768 cycles |
| msDelay of 100 ms | 100,016 us | 100,030 to 100,032 us | 720 to 768 cycles |
| 1000 nsDelay of 100 us | 100,368 to 100,371 us | 100,738 to 100,739 us | 17.7 cycles a call |
| 1000 nsDelay of 1 us | 1,347 to 1,350 us | 1,696 us | 16.7 cycles a call |
| 1000 usDelay of 100 us | 100,392 us | 100,779 to 100,781 us | 18.7 cycles a call |
| 1000 usDelay of 1 us | 1,306 to 1,307 us | 1,613 to 1,614 us | 14.7 cycles a call |

The 100 ms calls run about 700 cycles beyond at both clocks: the two reads
of the HF timer around the call, not the delay. The 1000 calls include the
loop of the test. The count of each call is exact at both clocks; what is
left is a fixed number of cycles.

Two runs after 600c5a177, Release build, `RISCV_DELAY_OVERHEAD_CYCLES` 12:
"Delay call 48000000 Hz: 6 cycles beyond the count" and the same at
24 MHz, 0 failures. The 1000-call lines were 100,016, 1,120, 99,994 and
952 us at 48 MHz and 100,032, 1,237, 99,990 and 904 us at 24 MHz: on
average about 1 cycle a call beyond the count. With the delay at 6 - 12 =
-6 cycles, the loop of the test is about 5 cycles a call (MV, ADDI and a
taken BNEZ in the Release code), not the 4 the first estimate took, which
gave 12. The R9A02 value is now 6. The 1000-call lines then include the
loop of the test, about 5 cycles a call, and the phase of the poll, the
same for all 1000 calls of one count.

Two runs after a3b39c32b, Release build, `RISCV_DELAY_OVERHEAD_CYCLES` 6,
0 failures. "Delay call" still 6 cycles at 48 and 24 MHz. The 1000-call
lines moved by 6 cycles a call, within 3 us of the expected values:

| 1000 calls | 48 MHz | 24 MHz | Beyond the count, a call |
| --- | --- | --- | --- |
| nsDelay of 100 us | 100,139 us | 100,280 us | 6.7 cycles |
| nsDelay of 1 us | 1,245 us | 1,488 us | 11.7 to 11.8 cycles |
| usDelay of 100 us | 100,120 us | 100,240 us | 5.8 cycles |
| usDelay of 1 us | 1,077 us | 1,157 us | 3.7 to 3.8 cycles |

Each line includes the loop of the test, about 5 cycles a call; the spread
between them is the phase of the poll.

## TimerTest coverage

`exemples/timer/timer_test.cpp`, the TimerTest project of each target, tests
the timers and the Timer API on hardware. It uses the generic interfaces
only, board.h gives the UART pins. For every DevNo, the low power timers
first:

- Init at the highest rate, `TimerSetFrequency` to half of it gives the
  closest rate and `TimerGetFrequency` returns it, the highest rate again.
- Init of the same DevNo by another `TimerDev_t` is refused while the timer
  runs and while it is disabled.
- The count over 200 ms is within 2 percent of a reference timer, the first
  high frequency timer or another one when that is under test. At the
  highest rate a 16-bit counter wraps many times in the window.
- A single trigger of 10 ms fires once. A continuous trigger of 10 ms fires
  10 times, plus or minus one, in 105 ms, and no more once disabled.
- Enable after Disable counts again. After `TimerPowerOff`, Enable fails and
  another `TimerDev_t` can take the DevNo.
- `sDelay(1)` on the timer, timed by the reference timer from the call to the
  return, is within 2 percent. The timers `sDelay` tries before this one are
  held, so it takes this one, and the clock of the timer is held running,
  for a high frequency timer the low frequency clock as well. The
  time over 1 s is the setup time of the timer. The line prints the setup
  time to put in the table of the timer driver: the `nsSetup` the timer has
  plus the difference measured. Run TimerTest again with the new values: the
  difference is then the error left.

`sDelay(1)`, timed by the first high frequency timer, is within 2 percent:
as the first call after reset, with the low frequency clock held running by
the test, and with every low power timer held, so sDelay takes a high
frequency timer. Each line prints the time and its difference from 1 s.

SAMD11D14AM uses compact TimerTest output to fit its 16 KB flash. Its
Debug semihosting build exercised all five timers.

Hardware runs, Nov. 27, 2026, reported by the maintainer: validated on the
SAMD11 (CoreClockTest, there is no TimerTest project), SAMD21, SAM4L,
nRF52840 and nRF52832. On SAM D and SAM4L the TimerTest Disable and Enable
check found the TC and TCC counts lost across Disable and Enable, fixed in
3020ba575 and 8158ceee0 before these runs. The SAMD11 also passed separate
TC1, TC2 and TCC0 resume checks and the one- and two-second sDelay checks.

SAM4L Xplained Pro TimerTest, November 30, 2026, 770656b73, 39,582,208 Hz, 0
failures, 1 low power timer (the AST at 1024 Hz) and 6 TC channels with the
setup times of timer_sam4l.cpp:

| sDelay(1) | Time | From 1 s |
| --- | --- | --- |
| First call, TC channel | 1,000,621 us | +621 us |
| AST (timer 0) | 1,000,436 us | +436 us |
| TC channels 1 to 6 | 999,993 to 1,000,003 us | -7 to +3 us |
| LF clock held running | 999,735 us | -265 us |
| Low power timer held, TC channel | 1,000,036 us | +36 us |

The AST is good to one tick of 977 us, so +436 us is inside the table value
of 3,709,671 ns. The TC channels are within 7 us: the table is unchanged. The
AST counted 199,219 us in 200,058 us of the TC (one tick of 977 us at 1024
Hz, 512 Hz asked). The TC channels counted 200,054 to 200,058 us against
each other.

nRF52832 TimerTest, 0 failures, 3 RTC and 5 TIMER:

| sDelay(1) | Time | From 1 s |
| --- | --- | --- |
| First call, LFXO stopped | 1,002,612 us | +2,612 us |
| LF clock held running | 1,000,030 us | +30 us |
| Every RTC held, a TIMER used | 1,000,071 us | +71 us |

The first call was 1,262,331 us before the clock start time was subtracted.
The RTC counts over 200 ms were 200,012 to 200,043 us against TIMER0 at
199,999 us. The 10 ms continuous trigger fired 10 times in 105 ms on every
timer, with a period of 10,009 us on the RTC (the closest 32,768 Hz tick)
and 10,000 us on the TIMER.

### NUCLEO-H753ZI TimerTest hardware results

TimerTest completed with zero failures at 400 MHz on all 14 high frequency
timers. The driver reported zero low power timers. Each timer switched from
200 MHz to 100 MHz and back, and its count agreed with the reference timer
to within 1 us over 202 ms. All ownership, trigger, Disable/Enable and
PowerOff/reinitialization checks passed.

Before applying the setup times below, the first `sDelay(1)` took
1,000,008 us. With the LF clock already running it took 1,000,006 us.
`sDelay(0)` also passed.

| Timer device | Peripheral | Error before (us) | Setup time (ns) | Error after (us) |
| ---: | --- | ---: | ---: | ---: |
| 0 | TIM6 | +4 | 4700 | +4 |
| 1 | TIM7 | +7 | 7680 | +7 |
| 2 | TIM13 | +5 | 5760 | +5 |
| 3 | TIM14 | +8 | 8220 | +8 |
| 4 | TIM16 | +11 | 11390 | +11 |
| 5 | TIM17 | +13 | 13970 | +14 |
| 6 | TIM12 | +16 | 16650 | -14 |
| 7 | TIM15 | +19 | 19840 | -12 |
| 8 | TIM2 | +22 | 22780 | -8 |
| 9 | TIM3 | +26 | 26980 | -6 |
| 10 | TIM4 | +27 | 27600 | -3 |
| 11 | TIM5 | +30 | 30820 | 0 |
| 12 | TIM1 | +33 | 33350 | +4 |
| 13 | TIM8 | +34 | 34760 | +4 |

A second 400 MHz run passed all 14 timers with zero failures. The one-second
delays again ran 4 to 34 us long. Timer 13 reported a setup time of 34,020 ns.
That value includes the measured overrun of at least 34,000 ns, so the timer
had at most 20 ns of setup compensation. The 34,760 ns entry added in
`ba92bd26` was applied for the subsequent run.

With the setup table active, all 14 timers passed again with zero failures.
The last column shows the UART-reported error for each one-second delay.
The first call was 8 us long and the call with the LF clock running was
6 us long. At the 32,768 Hz rate requested by `sDelay`, one timer tick is
about 30.5 us. The STM32 driver rounds the trigger to the nearest tick.
Setup times for devices 0 through 5 are below half a tick, so their trigger
period stayed the same. Devices 6 through 13 shortened their trigger by one
tick. All compensated measurements were within half a tick of one second.

With LPTIM1 added as device 0 and the 14 high frequency timers numbered 1
through 14, TimerTest completed with zero failures. LPTIM1 counted 200,104 us
against 200,940 us on the reference timer. Its single trigger passed, and its
10,009 us periodic trigger fired 10 times in 106,451 us.

Before LPTIM1 setup compensation, the one-second delay on device 0 took
1,004,572 us. TimerTest reported 4,572,350 ns for the setup table. With the
LF clock held running, the separate one-second check took 1,005,038 us.
With LPTIM1 held, the high frequency fallback took 1,000,010 us. The 14 high
frequency timers had one-second errors from -12 to +15 us. The capture starts
during the device 0 tests and omits the first-call measurement.

With the 4,572,350 ns setup value from `7bb1e682`, the board passed all
15 timers with zero failures. The LPTIM1 one-second delay took 999,933 us
(-67 us). With the LF clock already running it took 1,000,051 us (+51 us).
Holding LPTIM1 forced the HF fallback, which took 1,000,012 us (+12 us).
The 14 HF timers had one-second errors from -13 to +15 us. The capture starts
during the device 0 checks, so the exact first-call time is unavailable.

### Additional Nordic hardware runs

Each run below finished with zero TimerTest failures. The last three columns
give the signed error in microseconds for a one-second delay. A positive
value means the delay ran long.

| Board and core | Commit | LF / HF timers | First call (us) | LF clock running (us) | All LF timers held (us) |
| --- | --- | --- | ---: | ---: | ---: |
| nRF5340 Audio DK, application | `4e5f27ac4` | 2 / 3 | +2,045 | -337 | +96 |
| nRF5340 Audio DK, network | `4e5f27ac4` | 2 / 3 | -276 | -283 | +192 |
| IBK-nRF54L15 | `4e5f27ac4` | 4 / 7 | -110 | -131 | +400 |
| nRF54LM20A DK | `4e5f27ac4` | 4 / 7 | +35 | +10 | +894 |
| nRF9160 DK | `3a69e3751` | 2 / 3 | +3,572 | +184 | +150 |
| nRF91x1 DK | `3a69e3751` | 2 / 3 | +4,206 | +186 | +150 |

FPB-R9A02G021 TimerTest, November 30, 2026, 48 MHz, 0 failures, 1 low
power timer (the machine timer on the LOCO) and 8 TAU channels:

| sDelay(1) | Time | From 1 s |
| --- | --- | --- |
| First call, machine timer | 988,653 us | -11,347 us |
| Machine timer, measured | 988,659 us | -11,341 us |
| TAU channels 0 to 7, measured | 1,000,251 to 1,000,564 us | +251 to +564 us |
| LF clock held running, machine timer | 988,943 us | -11,057 us |
| Low power timer held, TAU channel 1 | 1,000,552 us | +552 us |

The machine timer counted 202,392 us in 200,039 us of TAU channel 0: the
LOCO runs 1.18 percent fast against the HOCO, and the 1 s delays on it end
1.1 percent early. That is a rate error: it is not put in the setup table.
The TAU setup times, 251 to 565 us, are in the table of timer_r9a02.cpp;
TAU channel 1 gave 565 and 552 us in two parts of the test.

Second run with the table, 453d32d94, 0 failures: sDelay(1) on TAU channels 0
to 7 was within 35 us of 1 s, from -35 to +27 us, the low power timer held
line +13 us. The machine timer was unchanged: 988,764 us on the timer, 988,686
us with the LF clock held, the count 202,331 us against 200,039 us (1.15
percent). `SystemLowFreqClockCalibrate` trims it, see the R9A02 README.

Third to fifth runs, with the calibration: a trim code moves the LOCO about
3.5 percent (trim 0: -12,000 ppm, trim 1: -47,322 ppm, trim 8: -280,290 ppm), so
the trim cannot bring it within 0.2 percent. The calibration now measures the
rate at the trim it keeps and the machine timer converts its ticks with it
(`R9a02LocoFreqGet`), 33,143 Hz in the emulation of a LOCO 1.2 percent fast.
Board result of that change: see the next run.

Sixth run, `c5858e41b`, 0 failures: the calibration measured 33,178 Hz (trim 0,
-12,361 ppm; trim 1, -46,614 ppm) and the machine timer ran at that rate. Its
count was 199,951 us against 200,039 us (-0.04 percent, from 1.2 percent), and
sDelay(1) on it 1,001,100 us (+0.11 percent, from -1.1 percent). With the LF
clock held running, 1,001,376 us. The LOCO error read -12,000 to -12,361 ppm
over four runs: the LOCO drifts a few hundred ppm between measures, so the
rate is good to about 0.1 percent. The residual is not put in the setup table.

Seventh run, 0 failures: the calibration measured 33,149 Hz (trim 0, -11,485
ppm; trim 1, -46,362 ppm). The machine timer counted 200,127 us against
200,039 us (+0.04 percent) and sDelay(1) on it took 1,000,068 us (+68 us,
setup time 68,750 ns); with the LF clock held running, 1,000,433 us. The rate
was 0.09 percent lower than in the sixth run and the delay 1,030 us nearer 1
s: the rate of one calibration is good to about 0.1 percent, as the four
earlier errors of -12,000 to -12,361 ppm showed. TAU channels 1 to 8 were
within 29 us of 1 s, from -29 to +26 us, the low power timer held line +28 us.

On the IBK-nRF54L15, a separate 64 MHz CoreClockTest run verified the
compiled-in delay factors with calibration disabled. For 100 ms, usDelay
measured 99,994 us, msDelay 99,993 us and nsDelay 100,000 us. The run
finished with zero failures. Commit `3a69e3751` includes those factors.

The nRF54LM20B and SAM4E16E still lack board runs.

## TimerDemo

TimerDemo is a user-facing educational example for learning the generic
Timer API; it is not part of hardware acceptance. Its code is not a
substitute for automated, pass/fail checks in CoreClockTest.

## CorePowerTest coverage

- Reset reason stability and reset-on-wake verification, where available.
- Retention-register access and invalid-index rejection.
- Supported reduced running-power mode, with frequency restoration.
- Repeated interrupt-resumable Standby with **automatic timer wake**;
  CPU/peripheral frequencies, UART rate, and static/stack RAM checked
  following each wake.
- Wake pin configuration, invalid index, disable and rearm.
- System OFF button-wake reset loop on supported boards.

### NUCLEO-H753ZI CorePowerTest hardware results

CorePowerTest completed 19 checks with zero failures. It reported capability
mask `0x77` and a stable reset reason of `0x09`. Retention-register access,
invalid-index rejection, reduced CPU power mode and performance restoration
passed. B1 on PC13 woke the board from resumable Standby three times. CPU and
peripheral clocks, UART rate, and static and stack RAM passed after every wake.

With B1 System OFF wake enabled on PC13 (WKUP4), the initial boot reported
reset reason `0x08` and passed 19 checks. Seven consecutive B1 wakes from
System OFF each produced reset reason `0x100` and passed the reset-on-wake
check. The first six wake boots each completed all 20 checks with zero failures.
The capture ends during the seventh wake boot at its first Standby prompt.
Across the seven completed boots, all 21 Standby wakes preserved CPU and
peripheral clocks, UART rate, and the static and stack RAM samples.

The button-wake image reported zero low power timers. The port now exposes
LPTIM1 as DevNo 0 and advertises resumable timer wake. The existing TIM devices
move up one index. CorePowerTest requests a one-second LPTIM1 trigger for each
of three automatic Stop wakes before the B1 checks. The H753 register tests
passed three one-second triggers on LSE and three on LSI in Debug and Release.

On NUCLEO-H753ZI with LPTIM1 enabled, CorePowerTest reported capability mask
`0x7f`. The initial boot (reset reason `0x08`) passed 32 checks. B1 woke the
board from System OFF, and the next boot (reset reason `0x100`) passed 33
checks including reset-on-wake. Each boot completed three automatic one-second
LPTIM1 wakes and three B1 wakes from resumable Standby. CPU and peripheral
clocks, UART rate, and static and stack RAM passed after all 12 resumes.
Both boots finished with zero failures. That image skipped the backup SRAM test.

The H753 CorePowerTest now reserves 128 bytes at `0x38800000` in a
`NOLOAD` section. It writes 32 words using the next boot count. After a B1
wake from System OFF, it compares the sample with the count saved in backup
register 0 before writing the next pattern. Both linked managed builds passed
this comparison in the emulator and detected a stale sample and a single
corrupted bit in the last word.

On the NUCLEO-H753ZI, five consecutive B1 wakes from System OFF each reported
reset reason `0x100` and passed the 128-byte backup SRAM comparison. Each wake
boot also passed three LPTIM1 wakes and three B1 wakes from resumable Standby,
including clock, UART rate and static/stack RAM checks after every resume.
The first visible summary reported 34 checks and each of the five wake boots
reported 36, for 214 checks with zero failures.

## Acceptance rules

- **PASS:** All supported checks report PASS; both test programs reach
  their zero-failures summary. Supported System OFF wakes produce the
  expected reset-on-wake result.
- **UNSUPPORTED:** Reported only for a capability genuinely absent,
  a missing board wake resource, or an allocation scenario the test
  cannot safely establish. Do not reinterpret a supported failure
  as UNSUPPORTED.
- **FAIL/BLOCKED:** A failure, hang, missing terminal summary, incorrect
  wake state, or compilation error must be recorded before signoff.
- Hardware runs establish behavior only for the tested target/core,
  configuration, and build. Do not generalize one MCU's calibrated
  delay factors or clock support to another MCU.
