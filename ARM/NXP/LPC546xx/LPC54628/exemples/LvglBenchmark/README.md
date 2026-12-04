# LPC54628 LVGL benchmark

## Landscape hardware results with the 96-line SRAM draw buffer

Both LPC54628 runs used landscape (480 x 272). With the 96-line SRAM draw
buffer, the board averaged 49 FPS across all scenes, up from 43 FPS (+14%)
with the original 28-line buffer. CPU usage fell from 64% to 59%, render
time from 25 to 15 ms, and flush time from 3 to 1 ms. The UART log does
not identify the exact LVGL revision or firmware commit.

| Scene | CPU (%) | FPS | Render (ms) | Flush (ms) | FPS change from baseline |
| --- | ---: | ---: | ---: | ---: | ---: |
| Empty screen | 66 | 62 | 6 | 3 | +15 |
| Moving wallpaper | 79 | 60 | 11 | 3 | +25 |
| Single rectangle | 13 | 61 | 0 | 0 | 0 |
| Multiple rectangles | 66 | 60 | 7 | 3 | 0 |
| Multiple RGB images | 23 | 61 | 1 | 0 | 0 |
| Multiple ARGB images | 26 | 61 | 3 | 0 | 0 |
| Rotated ARGB images | 88 | 36 | 25 | 0 | +3 |
| Multiple labels | 67 | 60 | 8 | 2 | +1 |
| Screen sized text | 98 | 13 | 68 | 3 | +7 |
| Multiple arcs | 24 | 61 | 1 | 0 | 0 |
| Containers | 23 | 61 | 7 | 2 | +1 |
| Containers with overlay | 91 | 33 | 25 | 3 | +11 |
| Containers with opa | 38 | 61 | 10 | 2 | +3 |
| Containers with opa_layer | 52 | 47 | 21 | 2 | +6 |
| Containers with scrolling | 97 | 34 | 23 | 3 | +13 |
| Widgets demo | 99 | 25 | 32 | 2 | +12 |
| All scenes avg. | 59 | 49 | 15 | 1 | +6 |

Ten of the 16 scenes reached at least 60 FPS. Moving wallpaper gained the
most frames per second, from 35 to 60. Screen-sized text rose from 6 to
13 FPS and remains the slowest scene, with 68 ms render and 3 ms flush.
Widgets rose from 13 to 25 FPS, with 32 ms render and 2 ms flush.

The 49 FPS average places this run 13 FPS above the published STM32F746
reference and 4 FPS below STMCMP. The boards and software configurations
differ. The original landscape results and published figures follow.

## Landscape hardware baseline

The LPCXpresso54628 ran all 16 scenes in landscape (480 x 272) using LVGL
`main`. The UART reported 43 FPS, 64% CPU, 25 ms render and 3 ms flush across
all scenes with the original 28-line draw buffer and pixel-by-pixel flush.
The exact LVGL commit was not recorded.

The last four columns reproduce the FPS and render times from Table 1 of
Stelmakh et al. for the reference and STMCMP ports on the STM32F746G-DISCO
at 216 MHz and 480 x 272. All times are in whole milliseconds.
[Published measurements, Table 1](https://doi.org/10.47839/ijc.24.4.4339)

| Scene | LPC CPU (%) | LPC FPS | LPC render (ms) | LPC flush (ms) | STM32 reference FPS | Reference render (ms) | STMCMP FPS | STMCMP render (ms) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Empty screen | 99 | 47 | 12 | 7 | 43 | 10 | 62 | 5 |
| Moving wallpaper | 99 | 35 | 19 | 7 | 35 | 21 | 61 | 8 |
| Single rectangle | 18 | 61 | 0 | 0 | 51 | 1 | 61 | 0 |
| Multiple rectangles | 59 | 60 | 7 | 2 | 52 | 10 | 61 | 3 |
| Multiple RGB images | 23 | 61 | 2 | 0 | 53 | 4 | 61 | 0 |
| Multiple ARGB images | 26 | 61 | 3 | 0 | 49 | 10 | 61 | 3 |
| Rotated ARGB images | 93 | 33 | 27 | 1 | 9 | 94 | 24 | 39 |
| Multiple labels | 68 | 59 | 8 | 1 | 51 | 6 | 61 | 2 |
| Screen sized text | 98 | 6 | 146 | 7 | 8 | 111 | 17 | 55 |
| Multiple arcs | 25 | 61 | 2 | 0 | 52 | 3 | 61 | 1 |
| Containers | 28 | 60 | 10 | 2 | 51 | 12 | 61 | 4 |
| Containers with overlay | 92 | 22 | 33 | 7 | 21 | 38 | 59 | 16 |
| Containers with opa | 41 | 58 | 14 | 1 | 45 | 19 | 61 | 5 |
| Containers with opa_layer | 62 | 41 | 29 | 2 | 31 | 30 | 61 | 10 |
| Containers with scrolling | 97 | 21 | 37 | 7 | 20 | 41 | 50 | 18 |
| Widgets demo | 99 | 13 | 61 | 4 | 9 | 53 | 28 | 24 |
| All scenes avg. | 64 | 43 | 25 | 3 | 36 | 28 | 53 | 12 |

The LPC averaged 7 FPS above the STM32 reference and 10 FPS below STMCMP.
Rotated ARGB images reached 33 FPS on the LPC, compared with 9 and 24 FPS.
Screen-sized text was the slowest LPC scene at 6 FPS, with 146 ms render
and 7 ms flush. Widgets reached 13 FPS, with 61 ms render and 4 ms flush.

The LPC benchmark sets the LVGL refresh period to 16 ms and wakes the timer
handler every 4 ms. Several light scenes reached 60 or 61 FPS.
The paper states that both STM32 ports used the same LVGL version and
configuration. It gives neither the version number nor the refresh period
used for the measurements. Treat these figures as a cross-board comparison.

LVGL separately measured 19 FPS on the LPCXpresso54628 with its music
certification workload. Comparing against that figure requires running the
music workload on IOsonata.
[LVGL board certification](https://lvgl.io/blog/showcase-nxp-lpc54628)

## Draw buffer and LCD copy

The 96-line version gives LVGL a 90 KiB draw buffer in SRAM1 through SRAM3.
A full 480 x 272 redraw fits in three strips of up to 96 lines each. The
former 28-line buffer required ten strips, each with another pass over the
objects in that part of the screen. For landscape flushes the LCD driver
copies a full-width strip in one bulk operation. For a narrower rectangle it
copies one row at a time to preserve the framebuffer stride.

The following measurements use the host LCD register model and LVGL
`de96805205`. Each number is the median of five runs in microseconds of
host CPU time per rendered refresh. Each pair used the same 16 upstream scenes,
RGB565, a 16 ms refresh period and a simulated tick advancing by 4 ms.
Render time excludes the synchronous framebuffer copy. The overall rows
weight each rendered refresh equally.

| Orientation and scene | Before render (us) | After render (us) | Before flush (us) | After flush (us) |
| --- | ---: | ---: | ---: | ---: |
| Landscape, screen-sized text | 986.4 | 434.4 | 71.4 | 21.0 |
| Landscape, widgets | 454.0 | 273.1 | 47.8 | 14.0 |
| Landscape, all refreshes | 308.4 | 187.3 | 41.8 | 18.2 |
| Portrait, screen-sized text | 950.9 | 461.8 | 82.2 | 80.9 |
| Portrait, widgets | 509.2 | 341.2 | 68.2 | 66.4 |
| Portrait, all refreshes | 328.2 | 236.1 | 59.1 | 56.1 |

## Full-screen draw buffer in SDRAM

The full-screen benchmark used a 261120-byte RGB565 draw buffer in external SDRAM.
A full-screen redraw fits in one pass in either orientation. LVGL still redraws
only invalidated areas and the LCD scans a separate framebuffer. The application
reserves the framebuffer first, the draw buffer next and the 512 KiB LVGL pool
last. The resolution, fonts, scene code and 16 ms refresh period are the same.

For the host comparison below, LVGL v9.6.0 ran the same 16 benchmark scenes
with each buffer size and a simulated tick advancing by 4 ms. The table gives
the median of three runs in microseconds of host CPU time per rendered
refresh, including the synchronous copy into a host framebuffer. The host
does not model contention with the LPC LCD controller for external SDRAM.

| Orientation and scene | 96-line buffer (us) | Full-screen buffer (us) |
| --- | ---: | ---: |
| Landscape, screen-sized text | 341.4 | 243.5 |
| Landscape, widgets | 196.5 | 176.0 |
| Landscape, all refreshes | 137.2 | 122.9 |
| Portrait, screen-sized text | 350.4 | 248.4 |
| Portrait, widgets | 247.1 | 200.6 |
| Portrait, all refreshes | 166.4 | 140.7 |

### Landscape hardware results with the full-screen buffer

The UART reported `LVGL 10.0.0dev, start 480x272, draw buffer 261120 bytes`.
The last column compares each scene with the 96-line SRAM run.

| Scene | CPU (%) | FPS | Render (ms) | Flush (ms) | FPS change from 96-line SRAM |
| --- | ---: | ---: | ---: | ---: | ---: |
| Empty screen | 99 | 52 | 8 | 9 | -10 |
| Moving wallpaper | 98 | 38 | 15 | 9 | -22 |
| Single rectangle | 22 | 61 | 0 | 2 | 0 |
| Multiple rectangles | 93 | 49 | 7 | 10 | -11 |
| Multiple RGB images | 35 | 61 | 2 | 2 | 0 |
| Multiple ARGB images | 39 | 61 | 4 | 2 | 0 |
| Rotated ARGB images | 95 | 32 | 28 | 1 | -4 |
| Multiple labels | 83 | 60 | 10 | 3 | 0 |
| Screen sized text | 99 | 15 | 50 | 9 | +2 |
| Multiple arcs | 23 | 61 | 2 | 0 | 0 |
| Containers | 35 | 57 | 9 | 7 | -4 |
| Containers with overlay | 94 | 19 | 39 | 9 | -14 |
| Containers with opa | 53 | 49 | 16 | 7 | -12 |
| Containers with opa_layer | 72 | 35 | 27 | 7 | -12 |
| Containers with scrolling | 98 | 27 | 25 | 9 | -7 |
| Widgets demo | 100 | 22 | 31 | 6 | -3 |
| All scenes avg. | 71 | 43 | 17 | 5 | -6 |

Full-screen text improved from 13 to 15 FPS as render time fell from 68 to
50 ms. Ten scenes lost FPS and five held steady. Moving wallpaper fell
from 60 to 38 FPS and containers with overlay fell from 33 to 19 FPS.
Across all scenes, flush time rose from 1 to 5 ms and CPU usage rose by
12 percentage points. The 96-line SRAM buffer is the benchmark default.

### Portrait hardware results with the full-screen buffer

The UART reported `LVGL 10.0.0dev, start 272x480, draw buffer 261120 bytes`.
Both orientations used the full-screen SDRAM buffer. The last column gives
portrait FPS minus landscape FPS for the same scene.

| Scene | CPU (%) | FPS | Render (ms) | Flush (ms) | FPS change from landscape |
| --- | ---: | ---: | ---: | ---: | ---: |
| Empty screen | 99 | 24 | 8 | 29 | -28 |
| Moving wallpaper | 99 | 21 | 16 | 29 | -17 |
| Single rectangle | 28 | 61 | 0 | 2 | 0 |
| Multiple rectangles | 93 | 41 | 8 | 14 | -8 |
| Multiple RGB images | 40 | 60 | 1 | 3 | -1 |
| Multiple ARGB images | 43 | 60 | 4 | 3 | -1 |
| Rotated ARGB images | 95 | 29 | 27 | 5 | -3 |
| Multiple labels | 99 | 58 | 10 | 5 | -2 |
| Screen sized text | 100 | 11 | 51 | 29 | -4 |
| Multiple arcs | 28 | 60 | 2 | 0 | -1 |
| Containers | 55 | 50 | 11 | 8 | -7 |
| Containers with overlay | 97 | 13 | 43 | 24 | -6 |
| Containers with opa | 86 | 38 | 18 | 8 | -11 |
| Containers with opa_layer | 97 | 12 | 56 | 15 | -23 |
| Containers with scrolling | 100 | 14 | 36 | 29 | -13 |
| Widgets demo | 99 | 14 | 37 | 24 | -8 |
| All scenes avg. | 78 | 35 | 20 | 14 | -8 |

Portrait averaged 35 FPS versus 43 in landscape. Average flush time rose
from 5 to 14 ms and render time from 17 to 20 ms. Empty-screen render time
was 8 ms in both runs, while its flush rose from 9 to 29 ms. In this run,
the LPC546xx BitBlt loop wrote successive portrait pixels one framebuffer
row apart. Landscape can copy a full-width strip contiguously.

### Portrait hardware results with the 96-line SRAM buffer

The UART reported `LVGL 10.0.0dev, start 272x480, draw buffer 92160 bytes`.
The final column compares FPS with the full-screen SDRAM run in portrait.

| Scene | CPU (%) | FPS | Render (ms) | Flush (ms) | FPS change from portrait SDRAM |
| --- | ---: | ---: | ---: | ---: | ---: |
| Empty screen | 99 | 30 | 6 | 24 | +6 |
| Moving wallpaper | 100 | 25 | 12 | 24 | +4 |
| Single rectangle | 29 | 61 | 0 | 2 | 0 |
| Multiple rectangles | 86 | 47 | 7 | 11 | +6 |
| Multiple RGB images | 39 | 61 | 1 | 2 | +1 |
| Multiple ARGB images | 36 | 60 | 2 | 2 | 0 |
| Rotated ARGB images | 95 | 30 | 26 | 4 | +1 |
| Multiple labels | 85 | 59 | 8 | 5 | +1 |
| Screen sized text | 99 | 10 | 69 | 24 | -1 |
| Multiple arcs | 27 | 61 | 2 | 0 | +1 |
| Containers | 46 | 57 | 8 | 6 | +7 |
| Containers with overlay | 94 | 16 | 33 | 22 | +3 |
| Containers with opa | 67 | 49 | 13 | 6 | +11 |
| Containers with opa_layer | 88 | 26 | 31 | 8 | +14 |
| Containers with scrolling | 99 | 16 | 32 | 24 | +2 |
| Widgets demo | 99 | 14 | 41 | 20 | 0 |
| All scenes avg. | 74 | 38 | 18 | 11 | +3 |

The SRAM draw buffer raised the portrait average from 35 to 38 FPS and
reduced average flush time from 14 to 11 ms. Containers with opa_layer
gained the most, from 12 to 26 FPS. Screen-sized text fell from 11 to
10 FPS as render time increased from 51 to 69 ms.

With the same 96-line buffer, landscape averaged 49 FPS and portrait
averaged 38 FPS. The empty screen took 6 ms to render in both orientations,
but the landscape flush took 3 ms and the portrait flush took 24 ms.

### Portrait hardware results after changing the framebuffer write order

The LPC54628 ran the portrait copy from `e8cea1f`. The UART reported
`LVGL 10.0.0dev, start 272x480, draw buffer 92160 bytes`. Each source
column is copied to consecutive RGB565 pixels in a physical framebuffer row.
The last column compares FPS with the preceding portrait run using the same SRAM buffer.

| Scene | CPU (%) | FPS | Render (ms) | Flush (ms) | FPS change |
| --- | ---: | ---: | ---: | ---: | ---: |
| Empty screen | 85 | 61 | 6 | 6 | +31 |
| Moving wallpaper | 98 | 47 | 12 | 7 | +22 |
| Single rectangle | 17 | 61 | 0 | 0 | 0 |
| Multiple rectangles | 61 | 60 | 8 | 2 | +13 |
| Multiple RGB images | 21 | 61 | 1 | 0 | 0 |
| Multiple ARGB images | 26 | 61 | 2 | 1 | +1 |
| Rotated ARGB images | 92 | 34 | 26 | 1 | +4 |
| Multiple labels | 69 | 60 | 8 | 1 | +1 |
| Screen sized text | 98 | 13 | 67 | 7 | +3 |
| Multiple arcs | 25 | 61 | 1 | 0 | 0 |
| Containers | 32 | 60 | 8 | 1 | +3 |
| Containers with overlay | 92 | 22 | 35 | 7 | +6 |
| Containers with opa | 49 | 59 | 11 | 2 | +10 |
| Containers with opa_layer | 88 | 32 | 31 | 2 | +6 |
| Containers with scrolling | 98 | 23 | 32 | 7 | +7 |
| Widgets demo | 99 | 19 | 41 | 5 | +5 |
| All scenes avg. | 65 | 45 | 18 | 3 | +7 |

The empty-screen flush fell from 24 to 6 ms and its frame rate rose from
30 to 61 FPS. Average flush time fell from 11 to 3 ms, with average render
time at 18 ms in both runs. The portrait average reached 45 FPS, compared
with 49 FPS in the measured landscape run using the same buffer.

### Internal SRAM for glyph masks

LVGL expands the 4-bit Montserrat glyphs into an 8-bit opacity mask before
blending the text into the RGB565 draw buffer. The benchmark reserves 1024
bytes beside the draw buffer in internal SRAM for one temporary mask. Larger
masks and additional outstanding requests use the application pool in SDRAM.
The font, draw buffer size and scene are the same as in the preceding run.

In a host run of the portrait screen-sized text scene with the live performance
overlay paused, all 1353 font buffer requests fit in the SRAM-sized buffer.
The 939 flushes produced identical RGB565 output with either allocator.

### Portrait hardware results with the SRAM glyph mask

The LPC54628 run with the glyph mask change from `9dfec1d` reported
`LVGL 10.0.0dev, start 272x480, draw buffer 92160 bytes`. The last column
compares FPS with the preceding portrait run using the SDRAM pool for glyph masks.

| Scene | CPU (%) | FPS | Render (ms) | Flush (ms) | FPS change |
| --- | ---: | ---: | ---: | ---: | ---: |
| Empty screen | 75 | 61 | 5 | 7 | 0 |
| Moving wallpaper | 97 | 49 | 11 | 7 | +2 |
| Single rectangle | 17 | 61 | 0 | 0 | 0 |
| Multiple rectangles | 60 | 61 | 8 | 1 | +1 |
| Multiple RGB images | 21 | 61 | 1 | 0 | 0 |
| Multiple ARGB images | 25 | 61 | 2 | 1 | 0 |
| Rotated ARGB images | 91 | 34 | 26 | 1 | 0 |
| Multiple labels | 63 | 61 | 7 | 2 | +1 |
| Screen sized text | 98 | 14 | 61 | 7 | +1 |
| Multiple arcs | 22 | 61 | 1 | 0 | 0 |
| Containers | 30 | 60 | 7 | 1 | 0 |
| Containers with overlay | 93 | 22 | 33 | 7 | 0 |
| Containers with opa | 48 | 59 | 11 | 1 | 0 |
| Containers with opa_layer | 81 | 35 | 27 | 1 | +3 |
| Containers with scrolling | 97 | 25 | 30 | 7 | +2 |
| Widgets demo | 99 | 20 | 39 | 5 | +1 |
| All scenes avg. | 63 | 46 | 16 | 3 | +1 |

Screen-sized text took 61 ms to render, down from 67 ms (9%), and rose from
13 to 14 FPS. Its flush took 7 ms in both runs. Across all scenes, the
reported average rose from 45 to 46 FPS, render time fell from 18 to 16 ms,
and CPU usage fell from 65% to 63%. Average flush time was 3 ms in both runs.

### Release compiler settings for text rendering

The LPC54628 library builds the LVGL font lookup, bitmap-font decoder, text
layout and RGB565 blend sources with GCC `-O2`. These four files use the same
link-time optimization as the rest of LVGL. The Release default is `-Os`.

On the host, the portrait screen-sized text scene took 386 us per refresh
with the previous settings and 336 us with the four files at `-O2` (medians
of 15 runs per build, LVGL `6253bde`). Both runs used the 1 KiB glyph mask,
a fixed 4 ms tick and a paused performance overlay. A separate pixel comparison
matched across all 939 flushes. The Eclipse Embedded CDT Release benchmark linked with 3939 more
bytes of text and read-only data. The preceding board measurement for this
comparison is 61 ms render, 7 ms flush and 14 FPS in portrait.

### Portrait hardware results with the four sources at `-O2`

The LPC54628 run with the compiler settings from `3cb54c7` reported
`LVGL 10.0.0dev, start 272x480, draw buffer 92160 bytes`. The FPS change
is relative to the preceding portrait run with the same SRAM glyph mask.

| Scene | CPU (%) | FPS | Render (ms) | Flush (ms) | FPS change |
| --- | ---: | ---: | ---: | ---: | ---: |
| Empty screen | 74 | 61 | 5 | 7 | 0 |
| Moving wallpaper | 96 | 50 | 10 | 7 | +1 |
| Single rectangle | 17 | 61 | 0 | 0 | 0 |
| Multiple rectangles | 60 | 60 | 8 | 1 | -1 |
| Multiple RGB images | 20 | 61 | 1 | 0 | 0 |
| Multiple ARGB images | 23 | 61 | 2 | 0 | 0 |
| Rotated ARGB images | 92 | 35 | 26 | 1 | +1 |
| Multiple labels | 66 | 61 | 8 | 2 | 0 |
| Screen sized text | 98 | 15 | 58 | 7 | +1 |
| Multiple arcs | 25 | 61 | 1 | 0 | 0 |
| Containers | 30 | 61 | 6 | 1 | +1 |
| Containers with overlay | 90 | 26 | 28 | 7 | +4 |
| Containers with opa | 45 | 59 | 9 | 1 | 0 |
| Containers with opa_layer | 71 | 41 | 23 | 1 | +6 |
| Containers with scrolling | 98 | 25 | 29 | 6 | 0 |
| Widgets demo | 99 | 20 | 38 | 5 | 0 |
| All scenes avg. | 62 | 47 | 15 | 2 | +1 |

Screen-sized text took 58 ms to render, down from 61 ms (5%), and rose from
14 to 15 FPS. Its flush took 7 ms in both runs. Containers with opa_layer
gained the most, from 35 to 41 FPS, followed by containers with overlay,
from 22 to 26 FPS. Multiple rectangles fell from 61 to 60 FPS.

## Board measurement

Build `IOsonata_LPC54628` once in **Release**. Rebuild the archive when its
sources, settings, or LVGL revision change. For benchmark changes, build only
`LvglBenchmark` in **Release**. If make reports a missing legacy asset such as
`img_benchmark_cogwheel_alpha16.c`, refresh the example (F5), clean that
project, and rebuild it to regenerate its build rules.

Open the LPC-Link2 virtual COM port at 1000000 baud, 8N1, with flow control off.
Flash the Benchmark application. Reset with SW5
released for landscape. For portrait, hold SW5 through reset until the first
scene appears, then release it. Leave the orientation fixed throughout each run.

Save the startup line and the UART table for each orientation. The startup line
reports the LVGL version, starting resolution and draw-buffer size. As an alternative, after the results
screen appears, halt the board in IOcomposer. In the GDB
console, enter `source` followed by the full filename of [results.gdb](results.gdb)
from this project. It prints the upstream per-scene CPU usage, FPS, render time
and flush time. Render and flush times use whole milliseconds, as on the TFT.

## Original 28-line host measurement with LVGL v9.6.0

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
