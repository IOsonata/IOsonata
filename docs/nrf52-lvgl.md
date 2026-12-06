# LVGL on nRF52832 and nRF52840

Build the MCU library in IOcomposer first, then build the example in the matching
Debug or Release configuration. Both libraries use the same external LVGL checkout
as the LPC54628. The examples link the prebuilt archive and compile their selected
upstream demo or animation. The migration was built with LVGL 10.0.0dev at
`894e241bb36c4387551177feeb26649eb0def49d`.

| MCU | Example | Display and content | LVGL pool | RGB565 draw buffer |
| --- | --- | --- | ---: | ---: |
| nRF52832 | LvglDemo | HX8357, upstream repeating animation | 32 KiB | 4 KiB |
| nRF52832 | LvglDualDisplayDemo | Two ST77xx panels, upstream stress demo | 40 KiB | 4 KiB |
| nRF52840 | LvglDemo | HX8357, full upstream benchmark including the widgets scene | 192 KiB | 8 KiB |
| nRF52840 | LvglDualDisplayDemo | Two ST77xx panels, upstream stress demo | 96 KiB | 20 KiB |

The application passes its static pool to `LvglInit` and supplies a separate
partial draw buffer. The upstream benchmark recommends a pool of at least
128 KiB. The nRF52832 has 64 KiB of SRAM in total.

Use the SPI, display and button pin assignments in the example's board header.
Either button rotates the single display by 90 degrees. With two panels, each
press switches between a stacked 320 x 480 display and a side-by-side 480 x 320
display. Holding a button changes orientation once.

The library contains the LVGL core and IOsonata initialization. Applications
that use LVGL include the external LVGL root and the MCU library's include
directory so they share its configuration.
