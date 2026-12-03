# LPC54628 LVGL orientation comparison

## Board measurement

Build and flash the matching Benchmark library and application. Reset with SW5
released for landscape. For portrait, hold SW5 through reset until the first
scene appears, then release it. Leave the orientation fixed throughout each run.

After each results screen appears, halt the board in IOcomposer. In the GDB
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
