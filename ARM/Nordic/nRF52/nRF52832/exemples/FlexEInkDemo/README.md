# FlexEInkDemo on BLYST-NANO-DK

Single Adafruit 2.9-inch flexible monochrome panel (product 4262, UC8151D M06) on the eInk Breakout Friend. The nRF52832 uses SPI0 at 4 MHz and holds the 4,736-byte framebuffer in RAM.

| Breakout | BLYST-NANO-DK |
| --- | --- |
| VIN | 3.3 V supply |
| GND | GND |
| SCK | P0.18 |
| MOSI | P0.20 |
| ECS | P0.24 |
| D/C | P0.23 |
| RST | P0.22 |
| BUSY | P0.25 |

These assignments reuse the kit's SPI LCD wiring. Connect BUSY to the position previously used for the TFT backlight. Leave MISO disconnected, keep the breakout SRAM deselected by tying SRCS to the breakout's 3V3 pin, and leave ENA at its default enabled level.

Flash the [BLYST-NANO-DK Release HEX](../PrecompiledHex/FlexEInkDemo_BLYST_NANO_DK.hex) as a standalone application at address zero. To build it in IOcomposer, build **IOsonata_nRF52832 / Release**, then **FlexEInkDemo_BLYST_NANO_DK / Release**. Debug links the Debug library.

After reset the panel displays page 1 with alternating bars. Press and release **BUT1 (P0.02)** to increment the page and reverse the bars. The image persists while the panel sleeps. The example reports its result on the display.
