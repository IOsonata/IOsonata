# CoreClockTest on B-L475E-IOT01A2

The board uses an STM32L475VG Cortex-M4. Build the STM32L476 managed
library and CoreClockTest in the same configuration. For hardware
calibration use Release. The ST-LINK virtual COM port is USART1, PB6 TX
and PB7 RX, at 1000000 baud, 8N1.

The default performance clock is 80 MHz. Low-power running mode selects
40 MHz and keeps both APB clocks at 40 MHz. CoreClockTest requests TIM6
at 250 kHz so a 100 ms delay fits in the counter with interrupts masked.
Capture the first timing block and the measured factors at both CPU speeds.
After applying the measurements, rebuild the library and test and verify
the first timing block again.
