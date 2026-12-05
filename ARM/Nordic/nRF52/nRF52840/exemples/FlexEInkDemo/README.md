# FlexEInkDemo on the nRF52840 DK (PCA10056)

This example drives the Adafruit 2.9-inch flexible black-and-white display (product 4262) through the eInk Breakout Friend. Adafruit specifies the UC8151D M06 profile for this panel. The ribbon marking WFT0290CZ10 occurs on more than one panel variant. [Adafruit panel](https://www.adafruit.com/product/4262) · [Adafruit profile selection](https://learn.adafruit.com/adafruit-2-9-eink-display-breakouts-and-featherwings/arduino-usage)

## Wiring

| Breakout pin | nRF52840 DK | Function |
| --- | --- | --- |
| VIN | 3.3 V supply | Breakout power |
| GND | GND | Common ground |
| SCK | P1.02 | SPI clock |
| MOSI | P1.07 | SPI data to display |
| ECS | P1.10 | Display chip select |
| D/C | P1.06 | Data or command |
| RST | P1.11 | Panel reset |
| BUSY | P1.12 | Panel status, low while busy |

BUSY and RST are both required. Leave ENA at its default enabled level. Keep SRCS high to deselect the onboard SRAM (connect SRCS to the breakout's 3V3 output). MISO is unused by the panel and can stay disconnected. [Breakout pin descriptions](https://learn.adafruit.com/adafruit-eink-display-breakouts/pinouts)

## Run

In IOcomposer, build **IOsonata_nRF52840 / Release**, then build and flash **FlexEInkDemo / Release**. Debug uses the matching Debug archive. The first page appears automatically, with text and alternating black and white bars. Press and release **BUTTON1 (P0.11)** for the next page. The page number increments and the bars reverse. The controller sleeps between pages and the image stays visible.

The driver takes a writable 4,736-byte buffer through `DisplayCfg_t::pFrameBuffer`. Configure the native dimensions as 128 x 296, one bit per pixel, and select landscape for 296 x 128. Drawing edits MCU RAM. Call `Enable()` after sleep, then `Update()` once for the completed page. A false return indicates a transfer or BUSY timeout. The driver uses the panel's full-refresh waveform stored in OTP. The demo uses SPI mode 0 at 4 MHz.

Host tests cover drawing, rotations, previous/current frame transfers, sleep and wake, SPI errors and a stuck BUSY input. Physical panel operation awaits a bench test.

## SysLog UART trace

Open UART0 at 1,000,000 baud, 8N1, with flow control disabled, then reset. TX is P0.06 and RX is P0.08. The trace prints the pin map, BUSY during and after each reset pulse, SPI command bytes and parameter values. Frame writes report the byte count returned by SPI and the expected count. For each wait it logs the first BUSY sample, level changes, every 100th sample and the final poll count. Page preparation reports how many framebuffer bytes contain black pixels. On failure it reports either an SPI write failure or a BUSY timeout, the controller command, and the sampled BUSY level. After display refresh (0x12), the driver requires BUSY to go low and then high. On a refresh timeout, the trace reports whether BUSY ever went low.

LED1 lights at startup and goes out after a completed page. Repeating groups of one, two, three or four flashes indicate SPI initialization, panel initialization or wake, update or sleep, or UART/SysLog initialization failure, respectively.
