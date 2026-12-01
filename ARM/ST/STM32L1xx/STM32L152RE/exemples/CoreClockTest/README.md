# NUCLEO-L152RE CoreClockTest

Build the STM32L152RE library and this Eclipse managed project in Release.
Open the ST-LINK virtual COM port at 1,000,000 baud, 8N1, then reset the
board. The console uses USART2 on PA2 (TX) and PA3 (RX).

The STM32L152RET6 Cortex-M3 starts at 32 MHz. At 32 MHz and again at the
16 MHz reduced speed, the first timing block tests the compiled-in delay
factors. The second block tests the factors measured at runtime. TIM6 runs
at 250 kHz so a 100 ms sample fits in its 16-bit counter.

Both blocks passed at both speeds, the CPU returned to 32 MHz, and all
three cycles on APB1 and APB2 passed. CoreClockTest reported zero failures.
[Board measurements](../../../../../../docs/architecture/core-clock-power-validation.md#nucleo-l152re-hardware-results)
