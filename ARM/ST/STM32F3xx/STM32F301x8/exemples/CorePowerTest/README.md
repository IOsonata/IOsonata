# CorePowerTest - STM32F301x8

Compiles the shared `exemples/misc/core_power_test.cpp` for the STM32F301x8.
Import `ioc` as an existing Eclipse managed project and build the matching
IOsonata library in the same configuration. Console on USART2, PA3 (RX) and
PA2 (TX), AF7, 1,000,000 baud. See `src/board.h`.

The STM32F301x8 has no ST devkit. This project uses the pin map of the
NUCLEO-F302R8, whose pins are the same, and was built only.

Wake pin: PA0 (WKUP1), rising edge, wakes the MCU from Stop and from Standby
(system off). PA0 is Arduino A0 (CN8 pin 1) on the NUCLEO-F302R8: tie it to
3.3 V to wake. B1 is on PC13 (WKUP2) and is active low, so it is not used.
The F3 parts have no RAM retention in Standby. The backup registers (16) are
kept.

Status: builds, and the power mode sequence is checked by the host model in
`tests/stm32/run_power.py`. Not run on hardware.
