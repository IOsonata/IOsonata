# ESP32-C6 CorePowerTest

Build the ESP32C6 library and CorePowerTest in the same configuration.
Open the DevKitC-1 USB-UART bridge at 1,000,000 baud.

The default wake button is an external momentary switch between GPIO3
(header label 3) and GND. Release it before starting. After the three
automatic timer wakes, press and release the switch at each standby
button prompt. At the System OFF prompt, press the same switch to
restart the MCU. The test starts again and prints the reset reason.

To use the onboard BOOT button for standby, set `WAKE_BUT_PIN` to 9
and `WAKE_BUT_SYSTEM_OFF` to 0 in `src/board.h`, then rebuild
CorePowerTest. GPIO9 supports standby wake. Use GPIO3 for System OFF
wake testing.
