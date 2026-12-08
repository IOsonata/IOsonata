# ESP32-C6 Blinky

Import `ioc` in IOcomposer and build `Blinky` against the matching Debug
or Release `IOsonata_ESP32C6` library. The project uses the shared
[blinky.c](../../../../../../exemples/misc/blinky.c) example.

Connect GPIO6 through a 470 ohm resistor to the anode of an external LED
and connect the cathode to GND. The LED blinks for 250 ms on and 250 ms off.
To use another output, change `LED_PINS_MAP` in [board.h](src/board.h).

For the onboard addressable RGB LED on GPIO8, use [LedDemo](../LedDemo/).
