# Thingy:91 X and WildThing51 comparison

Use Nordic Thingy:91 X (PCA20065, nRF9151 + nRF5340), not the older
Thingy:91 (nRF9160 + nRF52840). These are IOsonata applications using the
existing nRF91x1 library and managed IOcomposer projects.

## Select and program

Import `ARM/Nordic/nRF91/nRF91x1/lib/ioc` and the desired example's `ioc`
from `ARM/Nordic/nRF91/nRF91x1/exemples`. In the example's C and C++
preprocessor symbols, select **`BOARD=THINGY91X`** for both Debug and Release.
Replace an existing `BOARD=WILDTHING51`; do not define `BOARD` twice. Build
the library and application with matching configurations. The MCU symbol
`NRF9120_XXAA`, linker script and cellular modem archive remain unchanged.
There is no Zephyr application, device tree or Kconfig to configure.

Program the nRF9151 through SWD with the board's debug selector in the nRF91
position. These managed projects produce standalone images at the existing
linker address; they are not signed images for the factory MCUboot/USB DFU
workflow. Keep the nRF5340 connectivity-bridge firmware installed. Do not
erase the companion MCU or modem configuration as part of an ordinary
application update.

The stock nRF5340 bridge exposes two USB serial ports. Use the port connected
to **UART0**, **115200 baud, 8-N-1, no flow control**. If no banner appears,
try the other port and reset the nRF9151. All newly added Thingy console
selections below use 115200. TimerDemo uses debugger semihosting in Debug
and UART in Release. Older sensor, flash and PMIC tests retain their
own console settings. UART performance comparisons must use the same baud
and transfer mode on both boards; configure the bridge to match a deliberate
`UART_BAUDRATE` override.

The pure pin map is [board_thingy91x.h](../ARM/Nordic/nRF91/include/board_thingy91x.h).
Startup and configuration remain in each example and its `src/board.h`.
Existing defaults and `BOARD=WILDTHING51` selections are retained.

## nRF9151 wiring

All directions are relative to the nRF9151.

| Function | Thingy:91 X | WildThing51 |
| --- | --- | --- |
| Console UART0 RX / TX | P0.00 / P0.01 | P0.03 / P0.02 |
| Companion UART1 RX / TX | P0.04 / P0.05 | P0.01 / P0.00 |
| nPM1300 I2C2 SDA / SCL | P0.09 / P0.08 | P0.11 / P0.12 |
| nPM1300 interrupt | P0.02, PMIC GPIO3 | P0.10, PMIC GPIO1 |
| User button, active low | P0.26 | P0.20 |
| Red / green / blue LED | P0.29 / P0.31 / P0.30, active high | P0.31 / P0.29 / P0.30, active low |
| Companion reset, active low | P0.20 | P0.26 |

Blinky uses the single button and the RGB LEDs. Its Thingy selection handles
active-high LEDs and excludes the GPIO pulse sweep. PwmDemo fades the red
and green LEDs. Neither example drives the companion reset or RF controls.

## Supported example selections

| Group | Examples |
| --- | --- |
| GPIO, timing and core | Blinky, LedDemo, PwmDemo, TimerDemo, CoreClockTest, CorePowerTest, TimerTest, WdtDemo |
| Console and memory | UartRetargetDemo, UartPrbsTxTest, UartPrbsRxTest, UartSlipPrbsTxTest, UartSlipPrbsRxTest, NvmDemo, CryptoTest |
| Modem and networking | LteModemInfo, LteAtClient, LteUdp, LteUdpTaktOS, GnssDemo, MqttDemo, MqttTlsDemo, CoapDemo, AssetTracker |
| Gateway nRF9151 side | BleLteGateway; companion HCI firmware is required, as described below |

The existing Thingy-specific ADXL367Test, BMI270Test, BMM350Test, BME688Test,
nPM1300Test, nPM6001Test, Thingy91XBoardTest and four Flash demos already
select their onboard hardware. Their sensor-power, flash geometry and
battery-model settings are unchanged. See [device support](thingy91-device-support.md).

AdcDemo, DfuBoot, EepromDemo, I2CMasterSlave, SPIMasterSlave, LvglDisplay and
TPHDemo stop compilation when explicitly selected for Thingy. Their inherited
wiring or boot layout is not a ready-to-use Thingy configuration. Configure
external hardware before using them; use BME688Test for the onboard TPH
sensor and FlashMemoryDemo for onboard external storage. In particular, the
DK ADC pins overlap Thingy's SPI bus, and Thingy has no onboard EEPROM or LCD.

## PMIC before the modem

Every modem/network example above retains its own nPM1300 initialization.
For Thingy it uses I2C2, SDA P0.09/SCL P0.08 and address 0x6B, before modem
startup. Failure stops the example before RF activity.

| Setting | Default and effect |
| --- | --- |
| `PMIC_ENABLE` | `1`; set `0` to omit local PMIC initialization |
| `PMIC_INPUT_CURRENT_MA` | `500`; set `0` to preserve the existing input limit |
| `PMIC_CFG` | Preserve regulator voltages, disable charging, no battery profile |

Use a USB source that supports the selected limit. The battery may remain
connected, but these bring-up examples do not charge it. The dedicated
nPM1300Test has its own battery-model configuration. The modem examples do
not enable sensor rails or reconfigure the shared SPI bus. Do not run another
PMIC configuration owner on the companion at the same time.

## Antenna setup before LTE comparison

Thingy uses an LTE MIPI RFFE antenna tuner and a COEX0-controlled GNSS LNA.
The modem needs their board settings before RF activity. Run **LteAtClient
with `BOARD=THINGY91X` once before the other LTE examples**, and repeat after
erasing/replacing modem configuration. Its optional `MODEM_INIT_CMDS` array
in `board.h` supplies the Nordic tuner/LNA values. After local PMIC and modem
initialization, it applies the commands and finishes with `AT+CFUN=0` to save
them in modem nonvolatile storage. It does not attach automatically.

Wait for both `Modem board setup complete` and `Ready`. A failed setup command
prints its one-based index and modem result and stops startup. Do not proceed
to the LTE comparison until this succeeds. You can inspect the stored tuner
with `AT%XMIPIRFFEDEV?` and check firmware with `AT+CGMR`. Then flash the next
example without erasing modem settings. The LTE subsystem retains ownership
of normal modem startup and fault recovery.

GnssDemo and the Thingy AssetTracker selection also send the COEX0 LNA command
through their existing `GNSS_CMD_LIST` mechanism. WildThing51's AssetTracker
antenna configuration remains unchanged. Do not copy Thingy tuner settings
to WildThing51.

## Comparison sequence

1. Run LteAtClient to set up the antenna and verify the PMIC banner, modem
   firmware and AT responses. Record modem firmware and application/library
   revision for both boards.
2. Run LteUdp. Use the same SIM/network settings, endpoint, location and power
   source when comparing boards. Record registration/RRC transitions, sent
   and echoed packets, RSRP or unavailable, and any reboot. Different onboard
   antennas mean RSRP need not match.
3. Run GnssDemo outdoors with a clear sky view. Record time to first fix and
   subsequent fixes. Then run AssetTracker with your MQTT/TLS broker and CA.
   Give each board a unique client ID and topic. Check acknowledged reports,
   valid coordinates and reconnect recovery.
4. Run core, timer, UART or sensor examples as needed to isolate a difference.
   CorePowerTest deliberately enters System OFF; use the Thingy button to wake
   it. A test's deliberate power-off must not be recorded as an LTE reboot.

Keep the existing [WildThing51 LteUdp result](wildthing51-bringup.md) as its
own hardware evidence. No Thingy hardware pass is implied by the pin-map or
host tests.

## BleLteGateway companion requirement

The Thingy selection routes HCI to nRF9151 UART1, RX P0.04/TX P0.05 at
1000000 baud without flow control. Its nRF5340 peer uses UART1 TX P1.08/RX
P1.06. The console is a separate link: nRF5340 UART0 TX P0.29/RX P1.04.

The stock Thingy connectivity bridge is a serial bridge, not a BLE HCI
controller. A matching nRF5340 controller/bridge firmware integration is
still needed to test BLE advertisements or GATT notifications on this board.
This change supplies the nRF9151 gateway pin selection only. Do not flash the
WildThing51 nRF52840 HciController image onto the nRF5340. LTE, GNSS and
AssetTracker can be compared using the stock USB bridge without this work.

## Validation and references

Host checks:

```sh
python3 tests/nordic/run_thingy91x_boards.py
python3 tests/nordic/run_lte_at_client.py
python3 tests/nordic/run_asset_tracker.py
python3 tests/nordic/run_ble_lte_gateway.py
```

Host validation on 2026-12-29 passed for all 25 selections with PMIC enabled,
disabled and unchanged input limit. The existing default and WildThing51 board
macros matched the previous branch revision in 50 configurations. LteAtClient,
AssetTracker and BleLteGateway host runs passed at O0/O2 with ASan/UBSan,
including failure of each antenna-setup command. Firmware builds and hardware
validation remain pending.

These check physical pin selections, managed include paths, optional PMIC
configuration, AT setup ordering/failure handling and existing tracker/gateway
behavior with host peripheral substitutes. They do not replace IOcomposer
Debug/Release firmware links, antenna/current measurements or hardware tests.

Board reference: Nordic sdk-nrf revision
[`2afeec80350b7c90b99abee0e3b1f60c7aebbeda`](https://github.com/nrfconnect/sdk-nrf/tree/2afeec80350b7c90b99abee0e3b1f60c7aebbeda/boards/nordic/thingy91x),
particularly `thingy91x_nrf9151_common.dtsi`, its pinctrl file,
`thingy91x_common.dtsi` and `Kconfig.defconfig.nrf9151`.
The nRF5340 pinctrl file and
[connectivity bridge overlay](https://github.com/nrfconnect/sdk-nrf/blob/2afeec80350b7c90b99abee0e3b1f60c7aebbeda/applications/connectivity_bridge/boards/thingy91x_nrf5340_cpuapp.overlay)
define the peer UARTs. These are wiring references, not application dependencies.

- [Nordic Thingy:91 X user guide](https://docs.nordicsemi.com/r/bundle/ug_thingy91x/)
- [Nordic MIPI RFFE configuration and persistence](https://docs.nordicsemi.com/r/bundle/nwp_055/page/wp/nwp_034/config_mipirffe_ext.html)
