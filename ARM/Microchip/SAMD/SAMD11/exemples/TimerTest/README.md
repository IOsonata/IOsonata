# SAM D11 TimerTest

`exemples/misc/timer_test.cpp` on the SAMD11 Xplained Pro. Build the
IOsonata_SAMD11D14AM library and TimerTest with the same configuration.

The test of all the timers does not fit the 16 KB flash. `src/board.h` sets:

- `TIMER_TEST_DEVNO`: the timer tested, 0 the RTC, 1 TC1, 2 TC2, 3 TCC0,
  4 SysTick. The sDelay checks are left out.
- `TIMER_TEST_SEMIHOST`: the Debug build prints to the debugger console
  through semihosting, without the UART driver. Enable semihosting in the
  debug probe software, for example `arm semihosting enable` in OpenOCD.

The Debug project compiles the shared sdelay.cpp with failure reporting. If
sDelayTimer returns false, the console names the first operation that failed.
The elapsed-time check is reported separately. Both lines are printed after
the reference timer is read.

Only the Debug build fits. The Release build prints to the UART and needs
about 18.2 KB.

The `setup time` printed on the `sDelayTimer` line is the value of the timer
for `s_SamdTimerSetup` in `ARM/Microchip/SAMD/src/timer_samd.cpp`.

## Size

Original Debug build before failure reporting, Arm GCC 15.2.1, `-Os`, LTO, flash used (text and initialized
data) of the 16384 bytes:

| TIMER_TEST_DEVNO | Timer | Flash |
| ---: | --- | ---: |
| 0 | RTC | 15852 |
| 1 | TC1 | 15856 |
| 2 | TC2 | 15872 |
| 3 | TCC0 | 15860 |
| 4 | SysTick | 15816 |

With failure reporting, GCC 14.3 used 16292 bytes of flash for the RTC and
16260 to 16316 bytes across the five Debug builds.
