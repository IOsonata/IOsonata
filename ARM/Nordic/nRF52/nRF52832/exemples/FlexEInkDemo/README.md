# FlexEInkDemo on BLYST-NANO-DK

Single Adafruit 2.9-inch flexible monochrome panel (product 4262, UC8151D M06) on the eInk Breakout Friend. The nRF52832 uses SPI0 at 4 MHz and holds the 4,736-byte framebuffer in RAM.

| Breakout | BLYST-NANO-DK |
| --- | --- |
| VIN | 3.3 V supply |
| GND | GND |
| SCK | P0.19 |
| MOSI | P0.18 |
| ECS | P0.17 |
| D/C | P0.16 |
| RST | P0.15 |
| BUSY | P0.14 |

Leave MISO disconnected, keep the breakout SRAM deselected by tying SRCS to the breakout's 3V3 pin, and leave ENA at its default enabled level.

Flash the [BLYST-NANO-DK Release HEX](../PrecompiledHex/FlexEInkDemo_BLYST_NANO_DK.hex) as a standalone application at address zero. To build it in IOcomposer, build **IOsonata_nRF52832 / Release**, then **FlexEInkDemo_BLYST_NANO_DK / Release**. Debug links the Debug library.

BUSY is an active-low input with no internal pull. On startup the driver resets the panel, sends power-off, waits for BUSY to go high, then enters deep sleep. Three reset pulses wake the panel before power-on. A BUSY timeout on command `0x02` identifies the initial power-off wait. A timeout on `0x04` identifies the power-on wait.

After reset the panel displays page 1 with alternating bars. Press and release **BUT1 (P0.02)** to increment the page and reverse the bars. The image persists while the panel sleeps.

## SysLog UART trace

Open UART0 at 1,000,000 baud, 8N1, with flow control disabled, then reset. TX is P0.07 and RX is P0.08. The trace prints the pin map, BUSY during and after each reset pulse, SPI command bytes and parameter values. Frame writes report the byte count returned by SPI and the expected count. For each wait it logs the first BUSY sample, level changes, every 100th sample and the final poll count. Page preparation reports how many framebuffer bytes contain black pixels. On failure it reports either an SPI write failure or a BUSY timeout, the controller command, and the sampled BUSY level. After display refresh (0x12), the driver requires BUSY to go low and then high. On a refresh timeout, the trace reports whether BUSY ever went low.

LED1 lights at startup and goes out after a completed page. Repeating groups of one, two, three or four flashes indicate SPI initialization, panel initialization or wake, update or sleep, or UART/SysLog initialization failure, respectively.
