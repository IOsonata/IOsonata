# CoreClockTest — generic MCU test

> **Release 0.14 migration:** This Eclipse managed project now compiles the shared
> `exemples/misc/core_clock_test.cpp` test. The legacy demo instructions below
> are historical reference only; they do **not** describe the current test flow.
> Check `src/board.h` for this board's UART, oscillator, timer and wake-pin setup.
> Use the generic test output and capability reporting to determine supported
> functionality; build and hardware validation remain target-specific.

## EK-RE01 1500KB hardware run

For the R7F0E015D2CFB on this kit, build the MCU library and then CoreClockTest
in IOcomposer using ReleaseCFB for both. USB1 connects to the onboard J-Link
for SWD programming. USB2 provides the FTDI serial console on SCI4 (P812 TX,
P813 RX). Open USB2 at 1,000,000 baud, 8N1, with flow control off. Flash
CoreClockTest.elf and reset the board with the terminal open. The example
configures the internal 32 MHz oscillator and prints its startup CPU and PCLK0
frequencies. TimerTest and CorePowerTest use the same console in ReleaseCFB.

## Historical demo notes (pre-migration)

# RE01_1500KB CoreClockTest

Import `ioc` as an existing Eclipse managed project and build the matching
IOsonata library in the same Debug or Release configuration. Console pins and
oscillator selections are in `src/board.h`, copied from this target's
CorePowerTest project. Default console speed is 1,000,000 baud unless board.h
specifies another rate. No debugger is required for UART logging.

Internal sources only; external crystal frequency is not assumed.

This project runs three clock-selection cycles. UART is drained and powered
off before each change, then initialized again to update its baud divider.
Clock selection completes before the timer is initialized because some ports
retain timer module ownership after TimerDisable. It then checks the first
high-frequency timer at 1 MHz requested rate, with a 10 ms trigger over 250 ms.
The returned timer rate may differ from 1 MHz. Delay and interrupt checks use
the actual rate/period. They do not independently measure oscillator accuracy.
No watchdog is enabled. No sleep is requested by this configuration; use
CorePowerTest for target wake validation. Reset restores startup clocks.

An omitted selector prints SKIP. A configured selector that fails prints FAIL;
unsupported selections are not silently counted as successful tests. Runtime
clock ownership, board wiring and hardware operation still require board
validation. See the cross-target power/clock demo matrix for build results.
