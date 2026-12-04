# MipLcdDemo for the EK-RE01 1500KB

Displays a 16-by-16 checkerboard on the kit's 256-by-256 Kyocera
TN0181ANVNANN-AN00 serial MIP LCD. Press and release SW3 to invert the
squares. Holding the switch selects the pattern once.

## Run on the kit

1. With power off, fit the supplied LCD daughterboard to PMOD1, aligning pin 1.
   Use the kit's normal USB-powered configuration.
2. In IOcomposer, build **IOsonata_RE01_1500KB / ReleaseCFB** once. Import
   **MipLcdDemo** as an existing Eclipse project and build **ReleaseCFB**.
   The example links the prebuilt MCU archive.
3. Open the USB2 serial port at **1,000,000 baud, 8N1, flow control off**.
   Use the USB1 onboard J-Link to program **MipLcdDemo.elf**, then run it.
4. Look for a checkerboard covering the panel and the first two lines below.
   Press SW3 once and wait for the squares to reverse. Press it again to
   restore the original pattern. An update can take about one second before transfer.

```text
MipLcdDemo (400 kHz SPI)
Pattern 0 sent
Pattern 1 sent
Pattern 0 sent
```

The serial message confirms a complete SPI transfer. Check the image on
the panel to verify the LCD received it. If only the banner appears, check
the following UART line for an initialization or transfer error.

## Signals

| Function | RE01 pin |
| --- | --- |
| SPI1 SCK / MOSI | P607 / P609 |
| SPI1 MISO (unused by LCD) | P608 |
| LCD SCS, active high | P610 |
| LCD RST | P605 |
| LCD VCOM | P606 |
| SW3, active low | P410 |
| USB2 SCI4 TX / RX | P812 / P813 |

SPI1 uses PSEL 6 (IOPINOP_FUNC5) on P607, P608 and P609. It runs in mode 0 at 400 kHz (1.25 us per clock half-cycle). Each line contains its zero-based address
sent least-significant bit first, 32 bytes of pixels and four dummy bytes.
The example holds SCS high across all 256 lines and reuses one 37-byte row
buffer. On startup it writes a blank frame with RST high, then pulls RST
low after a 10 ms hold. During display operation AGT0 times a VCOM
transition every 500 ms.
Checkerboard writes begin during the high phase after VCOM has settled.

See the Renesas [kit manual, section 8.7.2](https://www.farnell.com/datasheets/3168241.pdf),
[application note R01AN4837, section 3](https://www.mouser.com/pdfDocs/RE01_AN01_Energy_Harvesting.pdf)
the [Kyocera panel specification, sections 6-2 and 9-4](https://media.digikey.com/pdf/Data%20Sheets/Kyocera%20International/TN0181ANVNANN-xNx03_Spec.pdf),
and the [serial MIP driver](https://github.com/renesas/re-driver-package/tree/d67d8f1410421e33923e65a776add5401fbb11b8/SDK_RE01_1500KB/RE01_1500KB_DFP/Device/Driver/Src/r_smip).
