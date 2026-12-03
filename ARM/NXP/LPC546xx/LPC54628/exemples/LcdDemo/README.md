# LPCXpresso54628 LCD test pattern

Build the matching IOsonata_LPC54628 library and import `ioc`. The project
links the shared `exemples/display/fb_display_demo.cpp`, which builds
everything from the macros of `src/board.h`: the SDRAM first (`SDRAM_`, the
board values of SdramTest), then the 4.3 inch 480 x 272 TFT panel on
`LcdLpc546xx` (`ARM/NXP/LPC546xx/src/lcd_lpc546xx.cpp`, `DISPLAY_DRIVER`),
a display controller set up from `DisplayCfg_t`: the pins (`TFT_PINS`: no
DCX, the backlight on P3_31, no reset, then LCD_PWR on P2_11, the clock, sync
and data pins), the size and the panel timings (`DISPLAY_TIMING`, those of
the NXP SDK lcdc examples: HSYNC 2, front porch 8, back porch 43; VSYNC 10,
front porch 4, back porch 12; HSYNC and VSYNC active low), 9 MHz asked (9.17
MHz, 220 MHz / 24), RGB565 on VD3 to VD7, VD10 to VD15, VD19 to VD23. The
frame buffer is at the start of the SDRAM (0xA0000000), 261 KB. Output on the
LPC-Link2 VCOM, Flexcomm 0, 1000000 baud 8N1 in Release; the Debug build
uses semihosting.

The demo shows, about 4 seconds each, and prints each step:

1. Eight vertical color bars, from left to right: red, green, blue, white,
   yellow, cyan, magenta, black.
2. A white frame on the edge pixels of the screen and a green cross in its
   middle.
3. Text lines in the 5 x 7 system font until the screen scrolls.
4. Landscape, portrait, landscape inverted, portrait inverted: a red bar and
   the name of the orientation at the top left of each.
5. Touch, in landscape then in portrait, about 10 seconds each: a dot under
   each contact (one color per contact), the contacts printed with their
   coordinates, "released" when the finger is lifted.

Wrong colors in step 1 mean a wrong RGB order: add `DISPL_TIMING_BGR` to
the flags of `DISPLAY_TIMING`. A frame cut or moved in step 2 means a timing
to change. "SDRAM init failed" stops the demo before the panel is set up.

The touch controller is on Flexcomm 2 (P3_23 SDA, P3_24 SCL, 100 kHz),
reset P2_27, interrupt P4_0 (the `TOUCH_` macros). The board ships with a
RK043FN66HS-CTG (GT911) or a RK043FN02H-CT (FT5406) panel: the demo tries the
GT911 at 0x5D, then the FT5406 at 0x38, and prints the one found. A dot away
from the finger in step 5 means a wrong axis setting: `TOUCH_GT911_FLAGS` or
`TOUCH_FT5406_FLAGS` (`TOUCH_FLAG_XY_SWAP`, `TOUCH_FLAG_X_INV`,
`TOUCH_FLAG_Y_INV`). See [touch panels](../../../../../../docs/display/touch.md).

Status: Debug and Release build and link. The drivers pass the host tests
`tests/lpc/lpc546xx/lcd_test.cpp` and `tests/display/touch_test.cpp`. No
hardware result yet.

## Other projects for the onboard TFT

Import the project's `ioc` directory and the LPC54628 library project into
IOcomposer. Build both in Debug or both in Release. Each project produces a
separate image. The five projects below use the same panel and SDRAM pin map
as LcdDemo and display their output directly on the TFT.

| Project | What to look for on the board |
| --- | --- |
| [GfxDisplayDemo](../GfxDisplayDemo) | Lines, nested rectangles, checkerboard and a moving rectangle. |
| [LCDConsoleDisplayDemo](../LCDConsoleDisplayDemo) | Scrolling samples from the FreeMono, FreeSans and FreeSerif families at several sizes, followed by the system font and a change of orientation. |
| [DisplaySysLogDemo](../DisplaySysLogDemo) | A system font sample, then IOsonata SysLog prints an increasing count every two seconds. |
| [ClockDisplayDemo](../ClockDisplayDemo) | A seven-segment clock starting at noon. Tap and release SW5 to add a minute. Hold SW5 to advance the hour once per second. |
| [MicWaveformDemo](../MicWaveformDemo/README.md) | A live waveform from the onboard PDM microphone. Speak or clap near the microphone to see the peaks. |

## LVGL examples

The LPC54628 managed library project builds LVGL from the existing
`external/lvgl` checkout beside the IOsonata repository. Import
[`lib/ioc`](../../lib/ioc) and the example's `ioc` directory into IOcomposer.
Build `IOsonata_LPC54628` first, then the example, using the same configuration
for both. Flash the example's `.hex` file and reset the board.

| Project | What to look for on the board |
| --- | --- |
| [LvglUptime](../LvglUptime/ioc) | The time since startup advances once per second. A bar fills over each minute. Touch is optional. |
| [LvglColorMixer](../LvglColorMixer/ioc) | Drag the red, green, and blue sliders. The color swatch and its hexadecimal RGB value follow the sliders. |
| [LvglStopwatch](../LvglStopwatch/ioc) | Tap Start, Pause, and Start again to resume. Reset clears the elapsed time, including while running. |

All three use the onboard RGB565 panel. LVGL draws 12 lines at a time in
internal SRAM and the display driver copies them to the framebuffer in SDRAM.
Each example supplies its own aligned 48 KiB buffer in SRAM1 to
`LvglInit(buffer, sizeof(buffer))`. Keep that storage valid while LVGL is
running. LVGL allocates its objects from that buffer. Changing the pool size
or moving it to another memory bank requires rebuilding only the application. The two touch examples detect either panel
controller listed above and show a message on the TFT if detection fails.

The library and all three examples were built in Debug and Release with LVGL
v9.6.0 and upstream development revision `de96805205`. Host tests exercised
the three screens and both touch drivers. Verification on the LPCXpresso54628
panel is pending.

### LVGL benchmark

[LvglBenchmark](../LvglBenchmark/ioc) runs upstream `lv_demo_benchmark()`,
the same demo selected by the Nordic LvglDemo project. It builds the benchmark,
its widgets scene, and their assets from the existing `external/lvgl` checkout.

Build `IOsonata_LPC54628` once in **Release**. Build `LvglBenchmark` in **Release**
against that same library,
then flash `LvglBenchmark.hex` and reset. The run starts automatically. The TFT
cycles through 16 scenes, including moving images, text, arcs and the widgets
slideshow. After about a minute it shows the average FPS, CPU usage, render
time and flush time. The LPC-Link2 virtual COM port prints the 16 scene rows
and the average at 1000000 baud, 8N1, with flow control off. Press SW5 during a scene or on the results screen to
rotate the display by 90 degrees. Each press advances one orientation.
Holding the button keeps the current orientation while the benchmark runs.
For a comparison, reset with SW5 released and let all 16 scenes finish in
landscape. Record the results, then hold SW5 through reset until the first
scene appears in portrait. Release SW5 and let that run finish. This gives
each orientation a full run from startup. A subsequent press rotates as usual.
The [benchmark results](../LvglBenchmark/README.md) include the published
STM32 figures for all 16 scenes and instructions for capturing the LPC results.

The benchmark uses a 28-line RGB565 draw buffer in SRAM and a 512 KiB LVGL
pool in SDRAM. After SDRAM initialization, the application checks how many
bytes remain beyond the framebuffer and passes LVGL the next aligned address
and the pool size. The board configuration selects the size. The benchmark
sets the refresh and animation timers to 16 ms. Touch polling is disabled.

Verified with LVGL v9.6.0 and development revision `de96805205`. Both
firmware images passed the LPC boot vector checksum. The v9.6.0 image uses
506596 bytes and the development image uses 504620 bytes of the 520192 bytes
available in flash. Both host runs sampled all 16 scenes and displayed the summary. The rotation test simulated button bounce
and long presses during scenes and on the summary screen, and checked each
flush against the rotated dimensions. Board measurements are pending.
