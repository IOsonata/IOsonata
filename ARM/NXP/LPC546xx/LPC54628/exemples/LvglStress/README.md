# LPC54628 single-display LVGL stress test

`LvglStress` runs the upstream LVGL stress demo continuously on the
LPCXpresso54628 kit's onboard 480 x 272 LCD. The demo creates, animates and
deletes widgets, clears the screen and starts another cycle.

Build **IOsonata_LPC54628** once in IOcomposer, then build **LvglStress**
in the matching Release or Debug configuration and flash **LvglStress.elf**.
The test starts in landscape. Hold SW5 during reset to start in portrait,
or press and release SW5 while it runs to rotate 90 degrees.

The application reserves a 128 KiB LVGL pool in SDRAM and a 90 KiB RGB565
draw buffer in on-chip SRAM. It compiles the upstream stress demo and links
the LVGL core from the MCU archive.

The Release firmware's stress routine completed repeated cycles at 480 x 272
and 272 x 480 in Cortex-M4 emulation with a simulated display flush. Physical
LCD output and the SW5 input still need a board run.
