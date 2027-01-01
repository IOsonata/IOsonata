# nRF7120 DK watchdog

[WdtDemo](ioc/) runs the [shared watchdog example](../../../../../../exemples/misc/wdt_demo.cpp).
It deliberately lets WDT30 reset the board. Startup leaves both watchdogs
alone. Only the application calls `Start()`.

## Board check

1. Import `nRF7120x/lib/ioc` and `nRF7120x/exemples/WdtDemo/ioc` into
   IOcomposer. Build both in Release.
2. Open the first virtual COM port at 1000000 baud, 8N1. The
   [board configuration](src/board.h) selects UARTE20 on P1.00 (TX)
   and P1.01 (RX). Flash WdtDemo and let it run.
3. Check for `WdtDemo` and `Watchdog timeout 2000 ms`. The application
   reloads channel 0 ten times at 500 ms intervals, then prints
   `No more reloads, reset in 2000 ms` and waits.
4. Expect the banner to repeat about two seconds after the last reload.
   The counter runs during sleep and pauses when a debugger halts the CPU.

## Selecting a watchdog

The [Nordic driver](../../../../src/wdt_nrfx.cpp) uses the secure application
core registers. Use a separate `Wdt` object or `WdtDev_t` for each instance.

| DevNo | Peripheral | Timeout interrupt | Reset flag |
|---|---|---|---|
| 0 | WDT30 | WDT30_IRQHandler | DOG0 |
| 1 | WDT31 | WDT31_IRQHandler | DOG1 |

Each watchdog has its own timeout, interrupt handler and up to eight
reload channels. `NbChan = 0` selects one channel. Every enabled channel
must be reloaded for the counter to restart. Set `msWindow = 0`.

`Init` does not start the counter. If an earlier image already started it,
`Init` reports the running timeout and channel count without changing the
counter configuration. Channels are numbered from zero in order of enabled
reload registers. The timeout callback runs just before reset. Keep it short.
`SystemResetReason()` reports `SYSTEM_RESET_WDT` for either watchdog.

## Register tests

Debug and Release builds passed for nRF7120E and nRF7120 with Eclipse
Embedded CDT 2026-09, xPack Arm GCC 15.2.1 and Nordic nrfx v4.7.1. The
managed projects select `NRF7120E_XXAA`. The nRF7120 builds used
`NRF7120_XXAA` in both the library and application.

After building WdtDemo in both configurations, run
`python3 tests/nordic/run_nrf71_wdt.py` with Unicorn 2 and pyelftools.
The test executes the linked firmware, captures SysLog records before
UART transmission and injects timeout events. The reset flag checks in
`tests/nordic/run_nrf71_core.py` use CorePowerTest. The physical reset
and its timing still require the DK check above.
