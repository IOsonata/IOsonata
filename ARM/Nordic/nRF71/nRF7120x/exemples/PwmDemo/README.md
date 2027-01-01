# nRF7120 DK PWM

[PwmDemo](ioc/) runs the [shared PWM example](../../../../../../exemples/pwm/pwm_demo.cpp)
on the DK's last two green LEDs. The [board header](src/board.h) selects the
pins. Both outputs are active high.

| Output | DK pin | Initial duty |
|---|---|---|
| PWM20 channel 0 | P4.10 | 50% |
| PWM20 channel 1 | P4.11 | 25% |

## Board check

1. Import `nRF7120x/lib/ioc` and `nRF7120x/exemples/PwmDemo/ioc` into
   IOcomposer. Build both in Release and flash PwmDemo.
2. On reset, check for a 1 kHz signal on both pins. For the first second,
   P4.10 should be high for 500 us per period and P4.11 for 250 us.
3. The example stops and restarts PWM. One LED should brighten as the other
   dims. Duty changes by one percentage point every 5 ms and wraps after
   100%. No serial terminal is needed.

## Driver

The [Nordic PWM driver](../../../../src/pwm_nrfx.cpp) maps `DevNo` 0, 1 and 2
to PWM20, PWM21 and PWM22. Each instance has four channels with a common
frequency and independent duty and polarity. PWM can drive P1, P3 and P4.
Use pins available on the board and keep them free of other peripherals.

`Start()` runs continuously. `Start(ms)` rounds to the nearest whole period,
with a minimum of one. It returns false above 131070 periods, the limit of
the two sequences and the 16-bit loop counter. With interrupts enabled,
the first sequence generates `PWM_EVT_STARTED`. Later sequences in the same
run do not repeat the start notification. The nRF52 PEI functions are
unavailable on nRF71.

## Register tests

The nRF7120E and nRF7120 Debug and Release builds passed with Eclipse
Embedded CDT 2026-09, xPack Arm GCC 15.2.1 and Nordic nrfx v4.7.1. The
checked-in projects select `NRF7120E_XXAA`. The nRF7120 builds used
`NRF7120_XXAA` in both the library and application.

Build Debug and Release, then run `python3 tests/nordic/run_nrf71_pwm.py`
from the repository root with Unicorn 2 and pyelftools. The test runs the
linked application through a complete sweep, checks both EasyDMA buffers
and exercises all three instances with simulated events. Pulse widths and
the LED behavior still require a board check.
