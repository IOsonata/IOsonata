# LVGL benchmark and stress test on an SPI LCD

Each project drives one of the Adafruit breakouts used in the nRF52 examples. The default is the **320 x 480 HX8357**. For the **240 x 320 ST7789**, add `#define LVGL_PANEL_ST7789` before the include of `lvgl_spi_board.h` in the example's `board.h` and rebuild the example. Other ST7789 panel sizes can have different display offsets.

## Build and run

1. Build the target's IOsonata **Release** library in IOcomposer. For the EK-RE01 1500KB, build **ReleaseCFB**. Use the external LVGL checkout used to build the library.
2. Import the example project linked in the table. Select **Benchmark** to run all 16 upstream scenes and show the results on the LCD, or **Stress** to run the upstream LVGL stress demo. Both configurations link the prebuilt MCU archive and use an application-owned 128 KiB pool and an 8 KiB RGB565 draw buffer.
3. Wire the panel, build the selected configuration, and flash its ELF using the usual board programmer. The demo starts in portrait. On boards with a rotate input, press and release the button to change orientation.

## Panel connections

Connect the breakout's CLK to SCK, SDI/DIN to MOSI, TFT CS to CS and D/C to DC. SDO can connect to MISO if present. The demo only writes to the LCD. Connect ground and power the breakout as specified for that panel and board. Use the breakout's SPI interface setting. The application sends a software reset and uses the breakout's backlight enable or pull-up. For a breakout requiring external RESET or backlight wiring, use the connections specified by its manufacturer.

| Board or MCU pin map | IOcomposer project | SPI | SCK | MISO | MOSI | CS | DC | Rotate input |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| nRF5340 DK (PCA10095) | [nRF5340_App](../ARM/Nordic/nRF53/nRF5340_App/exemples/LvglDisplay/ioc) | SPIM4 | P1.15 | P1.14 | P1.13 | P1.12 | P1.11 | P0.23 |
| IBK-nRF54L15 | [nRF54L15](../ARM/Nordic/nRF54/nRF54L15/exemples/LvglDisplay/ioc) | SPIM22 | P1.11 | P1.07 | P1.06 | P1.10 | P1.12 | P1.08 |
| nRF54LM20 DK | [nRF54LM20A](../ARM/Nordic/nRF54/nRF54LM20A/exemples/LvglDisplay/ioc) | SPIM22 | P3.03 | P3.01 | P3.00 | P3.02 | P1.04 | P1.26 |
| nRF54LM20 DK | [nRF54LM20B](../ARM/Nordic/nRF54/nRF54LM20B/exemples/LvglDisplay/ioc) | SPIM22 | P3.03 | P3.01 | P3.00 | P3.02 | P1.04 | P1.26 |
| nRF7120 DK | [nRF7120x](../ARM/Nordic/nRF71/nRF7120x/exemples/LvglDisplay/ioc) | Software | P4.02 | P4.03 | P4.04 | P4.05 | P4.08 | P4.00 |
| nRF9160 DK | [nRF9160](../ARM/Nordic/nRF91/nRF9160/exemples/LvglDisplay/ioc) | SPIM3 | P0.13 | P0.12 | P0.11 | P0.10 | P0.14 | P0.06 |
| nRF9161 DK | [nRF91x1](../ARM/Nordic/nRF91/nRF91x1/exemples/LvglDisplay/ioc) | SPIM3 | P0.13 | P0.12 | P0.11 | P0.10 | P0.14 | P0.08 |
| Raspberry Pi Pico | [RP2040](../ARM/RPI/RP20/RP2040/exemples/LvglDisplay/ioc) | Software | GP18 | GP16 | GP19 | GP17 | GP20 | GP15 |
| Raspberry Pi Pico 2 | [RP235xA Arm](../ARM/RPI/RP23/RP235xA/exemples/LvglDisplay/ioc) | Software | GP18 | GP16 | GP19 | GP17 | GP20 | GP15 |
| RP2350B / RP2354B | [RP235xB Arm](../ARM/RPI/RP23/RP235xB/exemples/LvglDisplay/ioc) | Software | GP18 | GP16 | GP19 | GP17 | GP20 | GP15 |
| EK-RE01 1500KB (CFB), PMOD1 | [RE01_1500KB](../ARM/Renesas/RE01/RE01_1500KB/exemples/LvglDisplay/ioc) | SPI1 | P607 | P608 | P609 | P610 | P606 | P410 |
| NUCLEO-H753ZI | [STM32H753](../ARM/ST/STM32H7xx/STM32H753/exemples/LvglDisplay/ioc) | SPI1 | PA5 | PA6 | PB5 | PD14 | PD15 | — |
| STM32L496 SPI1 pin map | [STM32L496](../ARM/ST/STM32L4xx/STM32L496/exemples/LvglDisplay/ioc) | SPI1 | PA5 | PA6 | PA7 | PA4 | PB0 | — |
| STM32L4S9 SPI3 pin map | [STM32L4S9](../ARM/ST/STM32L4xx/STM32L4S9/exemples/LvglDisplay/ioc) | SPI3 | PB3 | PB4 | PC12 | PA15 | PD3 | — |
| STM32WBA65I-DK1 | [STM32WBA65](../ARM/ST/STM32WBAxx/STM32WBA65/exemples/LvglDisplay/ioc) | SPI2 | PB10 | PA9 | PC3 | PB9 | PB1 | — |
| ESP32-C2 SPI2 | [ESP32C2](../RISCV/Espressif/ESP32C/ESP32C2/exemples/LvglDisplay/ioc) | SPI2 | GPIO6 | GPIO7 | GPIO2 | GPIO3 | GPIO4 | — |
| ESP32-C3 SPI2 | [ESP32C3](../RISCV/Espressif/ESP32C/ESP32C3/exemples/LvglDisplay/ioc) | SPI2 | GPIO6 | GPIO7 | GPIO2 | GPIO3 | GPIO4 | — |
| ESP32-C5 SPI2 | [ESP32C5](../RISCV/Espressif/ESP32C/ESP32C5/exemples/LvglDisplay/ioc) | SPI2 | GPIO6 | GPIO7 | GPIO2 | GPIO3 | GPIO4 | — |
| ESP32-C6 SPI2 | [ESP32C6](../RISCV/Espressif/ESP32C/ESP32C6/exemples/LvglDisplay/ioc) | SPI2 | GPIO6 | GPIO7 | GPIO2 | GPIO3 | GPIO4 | — |
| ESP32-C61 SPI2 | [ESP32C61](../RISCV/Espressif/ESP32C/ESP32C61/exemples/LvglDisplay/ioc) | SPI2 | GPIO6 | GPIO7 | GPIO2 | GPIO3 | GPIO4 | — |
| Raspberry Pi Pico 2 | [RP235xA RISC-V](../RISCV/RPI/RP23/RP235xA/exemples/LvglDisplay/ioc) | Software | GP18 | GP16 | GP19 | GP17 | GP20 | GP15 |
| RP2350B / RP2354B | [RP235xB RISC-V](../RISCV/RPI/RP23/RP235xB/exemples/LvglDisplay/ioc) | Software | GP18 | GP16 | GP19 | GP17 | GP20 | GP15 |

The hardware SPI projects request 8 MHz. The Pico, Pico 2 and nRF7120 projects use IOsonata's GPIO-based SPI implementation and request 500 kHz. GPIO overhead reduces the effective wire rate. Frame rates measured on those three boards include software SPI transfer time.

- On Pico and Pico 2, the optional rotate button connects GP15 to ground. On the nRF7120 DK, the D/C output also drives LED0.
- On the nRF9160 DK and nRF9161 DK, use Arduino A0 for D/C. Match the breakout logic levels to the DK header supply.
- On EK-RE01, use the PMOD1 SPI pins with the kit's MIP LCD removed. SW3 rotates the Adafruit panel.
- On STM32WBA65I-DK1, PB1 is used as D/C. The STM32L496, STM32L4S9 and ESP32 entries specify MCU pins. Check your carrier's header labels or edit the pin map for your board.

## Verification

Both configurations were cross-built and linked for all 20 targets using LVGL 10.0.0dev at `894e241bb36c4387551177feeb26649eb0def49d`. The alternate ST7789 driver also cross-linked for each target. Physical panel output and frame rates on these boards await hardware testing.
