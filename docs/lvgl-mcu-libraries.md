# LVGL in the MCU libraries

These IOcomposer projects compile the LVGL core, the software renderer and
IOsonata's `LvglInit` into the MCU archive. The application selects its display,
provides the memory pool and draw buffer, and compiles the upstream demo and
assets it uses. A firmware image that never calls LVGL can link the same archive.

| Family | Managed library targets with resources for the full benchmark |
| --- | --- |
| Nordic | nRF52840, nRF5340 application core, nRF54L15, nRF54LM20A, nRF54LM20B, nRF7120x, nRF9160, nRF91x1 |
| STM32 | STM32H753, STM32L496, STM32L4S9, STM32WBA65 |
| Renesas | RE01 1500KB |
| Raspberry Pi | RP2040, RP235xA and RP235xB (Arm and RISC-V) |
| Espressif | ESP32-C2, ESP32-C3, ESP32-C5, ESP32-C6, ESP32-C61 |
| NXP | LPC54628 with the evaluation board's external SDRAM |

The [nRF52 examples](nrf52-lvgl.md) and [LPC54628 benchmark](../ARM/NXP/LPC546xx/LPC54628/exemples/LvglBenchmark/README.md)
supply a display driver and board pin assignments. The [LPC54628 single-display stress test](../ARM/NXP/LPC546xx/LPC54628/exemples/LvglStress/README.md) exercises widget creation and deletion in both orientations. The nRF52832 uses a smaller
LVGL configuration for animation and stress. The other 20 targets each have a [single-panel SPI example with Benchmark and Stress configurations](lvgl-spi-examples.md).

## Building an application

1. Build the MCU library in IOcomposer. Link its archive from the application's
   matching configuration, for example Release with Release.
2. Add the external LVGL root and IOsonata's `include` to the application
   compiler include paths. For the new targets also include
   `include/display/lvgl`, which supplies their shared RGB565 configuration.
   For LPC54628 and both nRF52 targets, use the MCU library's `include` for
   its target configuration.
3. Pass an aligned static pool and its byte count to `LvglInit`. Register the
   display, its flush callback, a separate draw buffer and a millisecond tick.
   Run `lv_timer_handler()` from the application.
4. For the full benchmark, use the upstream benchmark, widgets and their assets
   as in the nRF52840 single-panel project. Define `LV_USE_DEMO_BENCHMARK=1`
   and `LV_USE_DEMO_WIDGETS=1` in the application.

## Memory and validation

Upstream recommends at least 128 KiB for the benchmark pool. Budget separately
for the draw buffer, static data, stack and other application features. The
allocator uses the memory passed to `LvglInit`. Its compile-time size limit
sets the TLSF index size.

All 20 additional target libraries passed a Release cross-link check with
LVGL 10.0.0dev at `894e241bb36c4387551177feeb26649eb0def49d`. Each test
image includes a 128 KiB pool, an 8 KiB partial RGB565 draw buffer, all 16
upstream scenes and a flush callback that immediately releases the buffer. On nRF54L15 the pool occupies RAM1 and on STM32H753 it occupies
RAM2. The draw buffer and ordinary application data fit in the default RAM
region. ESP32-C2 has 160 KiB of application RAM in the bare-metal linker
script, and the test image leaves 22,392 bytes for the stack and other features. Radio stacks,
modems, framebuffers and bootloaders have separate memory requirements.

The library project check runs with
`python3 tests/display/check_lvgl_library_projects.py`. Board frame rate,
physical display output and bus throughput require a run on the intended
board and panel.
