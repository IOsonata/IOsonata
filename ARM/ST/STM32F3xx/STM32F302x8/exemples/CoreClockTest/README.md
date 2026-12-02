# CoreClockTest - STM32F302x8

Compiles the shared `exemples/misc/core_clock_test.cpp` for the STM32F302x8.
Import `ioc` as an existing Eclipse managed project and build the matching
IOsonata library in the same configuration. The console is USART2 on PA3 (RX)
and PA2 (TX), AF7, 1,000,000 baud. On the NUCLEO-F302R8 these pins go to the
ST-LINK virtual COM port. See `src/board.h`.

Status: builds, and the clock register sequence is checked by the host model
in `tests/stm32f3/run_clock.py`. Not run on hardware. The nanosecond and
microsecond delay loops use the divisors of the F4 port until this test is run
on a board and the factors are measured, see
`ARM/ST/STM32F3xx/src/system_stm32f3xx.c`.

Default clock: the HSI PLL at 64 MHz, the fastest the HSI/2 input reaches.
An application that sets `g_McuOsc` to the 8 MHz HSE of the NUCLEO-F302R8
reaches 72 MHz. Flash wait states and the APB1 divider follow the core clock.
