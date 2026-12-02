# CPU running power modes

At startup the MCU port selects the CPU frequency from `g_McuOsc.CoreFreq`.
Zero requests the fastest supported frequency. A low-power running mode
changes the MCU power and clock settings while execution continues.
See the [MCU port rules](system-clock-timer-lifecycle.md#rules-for-an-mcu-port)
for startup frequency selection and clock reporting.

## Generic System Core interface

```cpp
SystemPowerModeSet(SYSTEM_POWER_MODE_LOW_POWER);
// Application continues executing.
SystemPowerModeSet(SYSTEM_POWER_MODE_PERFORMANCE);
```

`SystemPowerModeGet()` reports the currently selected CPU running mode.
Neither function enters `SystemSleep()` or `SystemPowerOff()`.
The mode setter may return false if a transition is not supported, is invoked
from an interrupt context, or cannot preserve the core's required clocks.
Unsupported low-power requests must not silently change state.

The MCU port documents which clocks change in each mode. The caller decides
when to change mode and prepares any operation that depends on those clocks.
For example, if SysTick uses the CPU clock for a scheduler tick, the caller
coordinates the change with the scheduler. The owner of SysTick programs
the reload value for the new CPU frequency to preserve the tick period.
If the UART input clock changes, the application waits for pending transfers
and sets the baud rate again through the UART driver. A UART driven by an
unchanged peripheral clock keeps its baud rate.

`SystemPowerModeSet()` programs the MCU clock and power registers. Whether
a device is enabled is a decision for its owner. The mode setter must not
read SysTick or call a timer driver to decide whether it can change mode.

Each MCU port supplies its own delay factors for the selected startup frequency.
When CPU frequency changes, `SystemCoreClockUpdate()` updates delay factors.
DWT-based measurement is allowed without a Timer or RTC dependency.

## Nordic nRF5340

The application core starts at 128 MHz (Div1) when `g_McuOsc.CoreFreq` is
zero, unsigned -1, or above 96 MHz. Positive requests up to and including
96 MHz select 64 MHz (Div2).
After startup, LOW_POWER selects 64 MHz and PERFORMANCE selects 128 MHz.
The network core runs at 64 MHz.

The nRF5340 application-core HCLK divider is independent of peripheral
PCLK16M/PCLK32M/PCLK64M sources, so this initial implementation does not
alter those domains or peripheral ownership. Production silicon can switch
HFCLKCTRL during operation. Mode switching is rejected in an ISR or with
interrupts masked. After selecting the divider, the implementation waits for
hardware settling and updates the observed CPU frequency and delay factors.

The default 128 MHz factors are those supplied by the MCU port. When running
at 64 MHz, the CPU-local DWT path may measure the assembly loop factors.
Returning to 128 MHz restores the port's default factor values.

Other Nordic cores currently advertise performance mode only; a low-power
running request returns false until that core has a verified hardware
implementation. This does not imply lack of sleep or peripheral-level
clock gating.

## Acceptance checks

- Verify application-core startup at 128 MHz with the default descriptor and at 64 MHz with `CoreFreq = 64000000` in Debug and Release
- Verify entering LOW_POWER returns 64 MHz and PERF returns 128 MHz
- Verify the delay factors at each frequency and when returning to default
- Verify UART communication and independent PCLK-based peripheral timing
- Verify repeated transitions while Bluetooth and asynchronous drivers run
- Confirm IRQ latency during optional CPU-local DWT calibration is acceptable

Eclipse CDT managed Debug/Release builds and hardware execution are required
before release sign-off. Host/source checks alone are insufficient.
