# WildThing51 bring-up

Pin maps follow WildThing51 schematic revision 0 dated 2026-10-26, with the
BLYST840 / nRF52840 module fitted and an nRF9151 cellular processor. The
alternative BLYST LM20 footprint uses different GPIO names.

## Select the board

Use the existing managed IOcomposer projects under
`ARM/Nordic/nRF52/nRF52840/exemples` and
`ARM/Nordic/nRF91/nRF91x1/exemples`.

Add `BOARD=WILDTHING51` to the C and C++ compiler preprocessor symbols for the
configurations being built. Without this symbol, the existing board selection
is retained. The nRF91x1 projects currently use `NRF9120_XXAA`; this change adds
board wiring and does not change their MCU, library or linker selection.

The physical mappings are in the family headers:

- [nRF52840 pin map](../ARM/Nordic/nRF52/include/board_wildthing51.h)
- [nRF9151 pin map](../ARM/Nordic/nRF91/include/board_wildthing51.h)

The example `board.h` files select the pins needed by each application. The
following examples include the WildThing51 selection:

| Target | Examples |
| --- | --- |
| Both | Blinky, LedDemo, TimerDemo, CoreClockTest, CorePowerTest, TimerTest, UartPrbsTxTest, UartPrbsRxTest |
| nRF52840 | BleAdvertiser, UartBleDemo, UartLoopbackTest, UartPrbsTxTestTaktOS, UartUsbBridge, I2CScan |
| nRF9151 | LteModemInfo, LteUdp, LteUdpTaktOS, GnssDemo, NvmDemo, MqttDemo, MqttTlsDemo, CoapDemo, nPM1300Test |

## Pin map

UART directions below are relative to each processor.

| Signal | BLYST840 / nRF52840 | nRF9151 |
| --- | --- | --- |
| Red LED, active low | P1.10 | P0.31 |
| Green LED, active low | P1.11 | P0.29 |
| Blue LED, active low | P1.12 | P0.30 |
| Button to ground | P1.14 | P0.20 |
| Console RX | P0.21 / BTLTE2 | P0.03 / BTLTE3 |
| Console TX | P1.04 / BTLTE3 | P0.02 / BTLTE2 |
| HCI RX | P0.23 / BTLTE0 | P0.01 / BTLTE1 |
| HCI TX | P0.24 / BTLTE1 | P0.00 / BTLTE0 |
| nPM1300 SDA | P0.22 | P0.11 |
| nPM1300 SCL | P0.25 | P0.12 |
| nPM1300 interrupt | P0.19 | P0.10 |
| Local EEPROM SDA | P0.28 | P0.14 |
| Local EEPROM SCL | P0.29 | P0.15 |
| Shared SPI SCK | P0.14 | P0.05 |
| Shared SPI MOSI | P0.13 | P0.04 |
| Shared SPI MISO | P0.17 | P0.07 |
| NAND flash CS | P0.20 | P0.28 |
| IMU CS | P0.15 | P0.06 |
| IMU interrupt | P1.02 | P0.27 |
| Peer reset control, active low | P1.03 resets nRF9151 | P0.26 resets nRF52840 |

The BLYST840 pad numbers resolve the mixed BLYST840/LM20 symbol labels:
LED R/G/B use pads 51/50/49 and the button uses pad 47. These are
P1.10/P1.11/P1.12 and P1.14 on the fitted BLYST840.

## First tests

1. Run Blinky or LedDemo on each processor to check the three LED colors.
   Blinky uses only the fitted button and LEDs; the WildThing51 selection does
   not enable the broad GPIO pulse test or a second button.
2. For nRF9151 console output over USB, load the nRF52840 UartUsbBridge example
   with `BOARD=WILDTHING51`. It bridges UARTE1 on BTLTE2/3 to USB CDC, starts at
   115200 baud, and follows the baud selected by the host terminal.
3. Run CoreClockTest, CorePowerTest and TimerTest. The wake button is P1.14 on
   the nRF52840 and P0.20 on the nRF9151. Standalone console tests use UART0;
   the bridge uses UARTE1 with DMA. These are separate applications.
4. Run nPM1300Test on the nRF9151. The WildThing51 selection attaches through
   I2C2 on P0.11/P0.12 and reports PMIC and regulator status. It does not
   configure charging, regulator outputs, the NTC or a battery model. The
   Thingy:91 X battery model remains confined to the original board selection.
5. Continue with LteModemInfo, then LTE registration/data tests after checking
   the supply during modem startup. Adding the board selection does not change
   the USB input current limit or resolve the reported LTE-startup reboot.

The nRF9151 CoreClockTest, CorePowerTest, TimerTest, LteModemInfo, LteUdp,
LteUdpTaktOS, GnssDemo, NvmDemo and nPM1300Test use 115200 baud with this
selection. UART PRBS, MQTT, CoAP and the ordinary UART/TimerDemo examples
retain their 1000000-baud settings. Match the bridge's host terminal rate to
the running nRF9151 application.

Keep the other processor from driving the shared PMIC I2C and SPI buses while
testing them. Peer-reset control pins are excluded from ordinary GPIO tests;
preload the output high before enabling output mode when deliberately using
one. Both local EEPROMs are 24CS512 devices at address 0x50 with WP tied high
in this schematic, so the existing EEPROM write demo is not selected. The
shared flash is MX35LF1GE4 NAND, not the NOR device used by the NOR examples.

## Validation

- All 31 WildThing51 example board configurations pass C++ preprocessing and
  pin-array/type checks for UART, LEDs, buttons, wake pins and selected I2C pins.
- Existing default macro values match the original headers for 30 examples;
  the original I2CScan board block is preserved verbatim.
- The configured C/C++ include paths resolve the new family headers. Missing
  paths were added to I2CScan and the nRF91x1 UartPrbsTxTest managed projects.
- nPM1300Test passes host C++ syntax checks for both board selections.

These are source checks, not firmware links or hardware results. IOcomposer
managed builds and board validation remain to be run on the development setup.
