# SAMD11 TimerTest

Build the SAMD11D14AM library and TimerTest in Debug. Enable semihosting
in the debugger (OpenOCD command `arm semihosting enable`).

One run exercises RTC (0), TC1 (1), TC2 (2), TCC0 (3) and SysTick (4).
Each timer prints its measured setup time for the SAMD11 driver. The test
also measures sDelay on the first call, with the LF clock running and with
the low-power timer held.

To fit the 16 KB flash, the Debug console prints the timer number, timing
measurements and final failure count. A failed check prints its line number
in `exemples/timer/timer_test.cpp`. The Debug build with Arm GCC 14.3 and
LTO uses 16040 bytes of flash. The Release configuration uses the UART and
has a larger footprint.
