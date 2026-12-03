# LPC54628 LVGL benchmark

## Published hardware results

For the comparison, run the **Release** configuration with LVGL v9.6.0 on
the LPCXpresso54628. Reset with SW5 released and leave it in landscape
(480 x 272). Open the LPC-Link2 virtual COM port at 1000000 baud, 8N1,
with flow control off. When the last scene finishes, the board prints all 16 rows and the
all-scene average as CSV. The columns are scene, CPU percent, FPS, render
time (ms) and flush time (ms). LPC54628 hardware results are pending.

Table 1 of Stelmakh et al. gives these results for two ports on the
STM32F746G-DISCO at 216 MHz and 480 x 272. The names below follow the
IOsonata results screen. Compare each scene's FPS and render time in whole
milliseconds. The paper reports render time separately from frame rate.
[Published measurements, Table 1](https://doi.org/10.47839/ijc.24.4.4339)

| Scene | STM32 reference FPS | Render (ms) | STM32 STMCMP FPS | Render (ms) |
| --- | ---: | ---: | ---: | ---: |
| Empty screen | 43 | 10 | 62 | 5 |
| Moving wallpaper | 35 | 21 | 61 | 8 |
| Single rectangle | 51 | 1 | 61 | 0 |
| Multiple rectangles | 52 | 10 | 61 | 3 |
| Multiple RGB images | 53 | 4 | 61 | 0 |
| Multiple ARGB images | 49 | 10 | 61 | 3 |
| Rotated ARGB images | 9 | 94 | 24 | 39 |
| Multiple labels | 51 | 6 | 61 | 2 |
| Screen sized text | 8 | 111 | 17 | 55 |
| Multiple arcs | 52 | 3 | 61 | 1 |
| Containers | 51 | 12 | 61 | 4 |
| Containers with overlay | 21 | 38 | 59 | 16 |
| Containers with opa | 45 | 19 | 61 | 5 |
| Containers with opa_layer | 31 | 30 | 61 | 10 |
| Containers with scrolling | 20 | 41 | 50 | 18 |
| Widgets demo | 9 | 53 | 28 | 24 |
| Published average | 36 | 28 | 53 | 12 |

The LPC benchmark sets the LVGL refresh period to 16 ms and wakes the timer
handler every 4 ms. That lets LVGL v9.6.0 report up to 62 FPS on light scenes.
The paper states that both STM32 ports used the same LVGL version and
configuration. It gives neither the version number nor the refresh period
used for the measurements. Treat these figures as a cross-board comparison.

LVGL separately measured 19 FPS on the LPCXpresso54628 with its music
certification workload. Comparing against that figure requires running the
music workload on IOsonata.
[LVGL board certification](https://lvgl.io/blog/showcase-nxp-lpc54628)

## Board measurement

After changing the external LVGL checkout or pulling project changes, refresh
`IOsonata_LPC54628` and `LvglBenchmark` in IOcomposer (F5). Select **Project > Clean** and rebuild
the library and example in **Release**. A make error naming
`img_benchmark_cogwheel_alpha16.c` points to a legacy asset in the generated
build rules. A clean build regenerates those rules.

Flash the Benchmark application. Reset with SW5
released for landscape. For portrait, hold SW5 through reset until the first
scene appears, then release it. Leave the orientation fixed throughout each run.

Save the UART output for each orientation. As an alternative, after the results
screen appears, halt the board in IOcomposer. In the GDB
console, enter `source` followed by the full filename of [results.gdb](results.gdb)
from this project. It prints the upstream per-scene CPU usage, FPS, render time
and flush time. Render and flush times use whole milliseconds, as on the TFT.

## Host measurement with LVGL v9.6.0

The table shows microseconds of host CPU time per rendered refresh. It uses
the LVGL software renderer and the LPC546xx LCD driver with the register model
from the LCD tests. The framebuffer is in host memory. The LPC54628 SDRAM
controller and LCD scanout require measurement on the board.

The host was an Intel Xeon Platinum 8573C. Each run started in a fresh process
with 480 x 272 or 272 x 480 logical pixels, RGB565, the same 26880-byte draw
buffer, size optimization and a simulated tick advancing 10 ms per call to
the LVGL timer handler. Five runs per orientation alternated the starting
order. Render time spans LVGL render-start to render-ready with synchronous
BitBlt time subtracted. Flush time measures BitBlt. Each cell is the median
of the five per-run means. The last row weights every rendered refresh equally.

| Scene | Landscape render (us) | Portrait render (us) | Landscape flush (us) | Portrait flush (us) |
| --- | ---: | ---: | ---: | ---: |
| Empty screen | 105.2 | 92.5 | 61.1 | 71.4 |
| Moving wallpaper | 150.6 | 123.3 | 64.5 | 68.0 |
| Single rectangle | 13.3 | 13.4 | 6.1 | 6.5 |
| Multiple rectangles | 63.8 | 72.3 | 32.0 | 38.6 |
| Multiple RGB images | 27.0 | 27.6 | 11.5 | 12.3 |
| Multiple ARGB images | 65.0 | 56.9 | 14.3 | 11.8 |
| Rotated ARGB images | 234.9 | 254.5 | 13.3 | 14.5 |
| Multiple labels | 78.1 | 74.6 | 13.8 | 15.4 |
| Screen sized text | 1071.3 | 1072.9 | 63.4 | 78.9 |
| Multiple arcs | 33.0 | 33.8 | 3.1 | 3.4 |
| Containers | 106.4 | 135.8 | 18.2 | 23.5 |
| Containers with overlay | 355.1 | 479.7 | 64.5 | 73.5 |
| Containers with opa | 129.8 | 174.1 | 16.2 | 24.6 |
| Containers with opa_layer | 220.0 | 303.6 | 20.8 | 27.0 |
| Containers with scrolling | 333.6 | 395.8 | 72.3 | 72.1 |
| Widgets demo | 557.1 | 580.5 | 42.6 | 60.1 |
| All rendered refreshes | 348.0 | 357.4 | 39.2 | 46.6 |
