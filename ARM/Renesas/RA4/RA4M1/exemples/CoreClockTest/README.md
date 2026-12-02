# EK-RA4M1 CoreClockTest

Build the RA4M1 library and CoreClockTest with matching IOcomposer
configurations. The default build starts on the 48 MHz HOCO. The UART
uses P411 for TX and P410 for RX at 1,000,000 baud, 8N1.

To reproduce the 24 MHz startup test, add this definition to the
application's `src/board.h` and rebuild the application with the updated
library.

```c
#define CORE_CLOCK_TEST_EXPECTED_STARTUP_HZ 24000000U
#define MCUOSC {{OSC_TYPE_RC, 48000000U, 0U, 0U}, \
	{OSC_TYPE_RC, 32768U, 0U, 0U}, false, 0U, 24000000U}
```

Open the serial terminal before resetting the board. The first clock line
should read `CPU 24000000 Hz, PCLK0 24000000 Hz`. Low-power mode should
select 12 MHz and performance mode should restore 24 MHz. CoreClockTest
also exercises the HF and LF clock requests, timer counting after release,
delay timing and peripheral clock readback.
