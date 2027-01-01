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
The `BleLteGateway` and `AssetTracker` projects select WildThing51 by default
in their own `board.h` files.

The physical mappings are in the family headers:

- [nRF52840 pin map](../ARM/Nordic/nRF52/include/board_wildthing51.h)
- [nRF9151 pin map](../ARM/Nordic/nRF91/include/board_wildthing51.h)

The example `board.h` files select the pins needed by each application. The
following examples include the WildThing51 selection:

| Target | Examples |
| --- | --- |
| Both | Blinky, LedDemo, TimerDemo, CoreClockTest, CorePowerTest, TimerTest, UartPrbsTxTest, UartPrbsRxTest |
| nRF52840 | BleAdvertiser, UartBleDemo, UartLoopbackTest, UartPrbsTxTestTaktOS, UartUsbBridge, I2CScan |
| nRF9151 | LteModemInfo, LteAtClient, BleLteGateway, AssetTracker, LteUdp, LteUdpTaktOS, GnssDemo, NvmDemo, MqttDemo, MqttTlsDemo, CoapDemo, nPM1300Test |

For a reference-board comparison, select `BOARD=THINGY91X` in the nRF91x1
examples and follow the [Thingy:91 X bring-up guide](thingy91x-bringup.md),
reusing its tested antenna settings. Thingy:91 X already has recorded hardware
validation; see the guide's [existing results](thingy91x-bringup.md#existing-board-validation).
The WildThing51 pin map and hardware results below remain unchanged.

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
5. Continue with LteModemInfo, then LTE registration/data tests. With
   `BOARD=WILDTHING51`, these examples initialize the nPM1300 before starting
   the modem, as described below. Check the supply during modem startup to
   determine whether the reported LTE-startup reboot is resolved.

The nRF9151 CoreClockTest, CorePowerTest, TimerTest, LteModemInfo, LteAtClient, BleLteGateway, AssetTracker, LteUdp,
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

## Optional PMIC initialization

LteModemInfo, LteAtClient, BleLteGateway, AssetTracker, LteUdp, LteUdpTaktOS, GnssDemo, MqttDemo, MqttTlsDemo
and CoapDemo keep the PMIC configuration and startup in their example source and `board.h`.
There is no shared startup helper. The WildThing51 selection enables the
nPM1300 on I2C2, with SDA on P0.11 and SCL on P0.12.

Each `main()` initializes the I2C interface, calls the PMIC driver's `Init()`
with `PwrMgntCfg_t`, and applies the configured input-current limit before any
modem or network initialization. `Init()` probes the configured device before
applying its settings. A failed bus initialization, PMIC initialization or
input-current write reports an error and stops the application before the
modem starts. In LteUdpTaktOS, power setup precedes kernel and thread startup;
the modem still starts in the LTE thread.

The following settings are local to each project's `board.h`. The first two
can also be supplied as compiler preprocessor symbols.

| Setting | WildThing51 default | Purpose |
| --- | --- | --- |
| `PMIC_ENABLE` | `1` | Set to `0` to omit PMIC setup from the example. |
| `PMIC_INPUT_CURRENT_MA` | `500` | USB input-current limit in mA. Set to `0` to keep the existing hardware limit. |
| `PMIC_DEV` | `PmnPM1300` | Driver selected by this board. Boards without this definition omit PMIC setup. |
| `PMIC_CFG` | USB-only configuration | Keeps regulator voltages and disables battery charging. |

The USB supply must support the selected input current. The 500 mA default is
for the current USB-only bring-up; it is not evidence that the supply can
support every LTE transmit peak. Select a supported higher limit only when the
USB source and cable can supply it.

`PMIC_CFG` has no regulator output entries, so initialization leaves the active
BUCK voltages unchanged. Charging is disabled with `ChrgCurr = 0`; no battery
profile, NTC configuration or PMIC interrupts are enabled. Configure the actual
battery and charging requirements before enabling charging. The nRF9151 owns
this setup; the nRF52840 examples do not program the shared PMIC.

With the default setting, the console prints
`PMIC ready; input-current limit 500 mA` before modem or network startup.
`nPM1300Test` remains a separate read-only inspection example on WildThing51.

## BLE to LTE gateway

Import `ARM/Nordic/nRF91/nRF91x1/exemples/BleLteGateway/ioc`. It forwards
manufacturer advertisements and GATT notifications using IOsonata `BtApp`,
`Lte`, `SockIntrf` and `AppRun`. Its source and `board.h` contain all example
configuration and optional nPM1300 startup, which completes before LTE starts.

The nRF52840 must run **HciController with `BOARD=WILDTHING51`**. Its separate
CDC 1 console bridge runs at 115200 baud; `UartUsbBridge` alone cannot provide
BLE. Defaults accept I-SYST manufacturer data and connect to up to two
`BlueIOThingy` sensors for environmental notifications. A non-connectable
`TPHSensorTag` remains an advertisement source. The UDP server, filters and
service/characteristic identifiers are configurable in the example's `board.h`.

See [BleLteGateway/README.md](../ARM/Nordic/nRF91/nRF91x1/exemples/BleLteGateway/README.md)
for both firmware builds, pin assignments, packet format, limits and bench
checks. Host tests cover both BLE paths, two peers, PMIC options, retry/expiry
handling and the managed project. The maintainer has reported a successful
BleLteGateway firmware build; its ELF sizes are recorded under
[Validation](#bleltegateway-firmware-build-reported-2027-01-02). WildThing51
gateway hardware validation remains pending.

### Next bench test after LteUdp

Use the existing IOsonata `TPHSensorTag` example to test advertised sensor
data, and `UartBleDemo` to test GATT notifications. `BleAdvertiser` is a simple
counter alternative when testing without sensors. Run the peers on separate
BLE boards; the WildThing51 nRF52840 remains the gateway's HciController.
One spare board can run the tests in turn if it has the sensor hardware needed
by TPHSensorTag; two let advertisements and notifications run together.

1. Keep the working USB supply, SIM, LTE antenna and UDP echo-server settings
   from the LteUdp test. Leave `PMIC_ENABLE=1` and
   `PMIC_INPUT_CURRENT_MA=500` for this comparison.
2. Build and flash `HciController/nRF52840/ioc` with `BOARD=WILDTHING51` on the
   BLYST840. Rebuild its required IOsonata and TaktOS libraries in the matching
   configuration. Select the HciController linker layout for the installed
   bootloader; ordinary SWD builds without a bootloader use Debug or Release.
3. Set the gateway's three GATT settings to the UART profile shown below.
   In IOcomposer, build `ARM/Nordic/nRF91/nRF91x1/lib/ioc` and
   `ARM/Nordic/nRF91/nRF91x1/exemples/BleLteGateway/ioc` in the same Debug or
   Release configuration. Flash the gateway onto the nRF9151. WildThing51 is
   already the default in this example's `board.h`.
4. Start HciController, then reset the nRF9151. Open the CDC 1 UART bridge at
   115200, 8-N-1, no flow control. CDC 0 carries controller diagnostics; USB COM
   numbers may change after replacing UartUsbBridge. Confirm the gateway
   banner, PMIC-ready line and LTE registration. With no matching BLE source,
   `pending no` and no UDP readings are expected.
5. Run the existing `TPHSensorTag` example on its sensor board. Managed
   projects are under the nRF52832 and nRF52840 `exemples/TPHSensorTag/ioc`
   directories; use the matching library, sensor selection and board pin map.
   It advertises as `EnvSensorTag`, with company ID `0x0177`, accepted by
   the gateway's default filter. Within a 60-second report cycle, expect
   `Sent ... source=adv ... company=0177 data=...` and its `Received ...`
   echo. TPH records also contain `pressure_pa`, `temperature_centi_c` and
   `humidity_centi_pct`. The example interleaves gas and battery payloads;
   those are forwarded as raw `data` without the TPH fields.
   TPHSensorTag is non-connectable and must not trigger `GATT connecting`.
   No GATT setting change is needed to receive its advertisements.
   For a counter-only check, run `BleAdvertiser` with `EXTADV` disabled;
   its four-byte payload appears as eight hexadecimal digits in `data`.
6. Flash the spare board's existing `UartBleDemo/ioc` project, or use a second
   spare board. Wait for `GATT connected` and `GATT notifications enabled`
   on the gateway. Open the peripheral board's UART terminal at 1000000 baud,
   8-N-1, no flow control. Send one ASCII `A` with no line ending. Within the
   next report cycle, expect an echoed `source=gatt` record with
   `characteristic=0102 data=41`. The peripheral forwards received UART bytes;
   connecting alone does not generate notification data. The gateway console
   remains at 115200 baud.
7. After that echo, send `B` and then `C`, waiting for each report before the
   next byte. Expect `data=42` and `data=43`. The gateway keeps the latest
   notification, so several notifications before a report can replace earlier
   ones. With two spare boards, leave TPHSensorTag (or BleAdvertiser) running
   during this test.
   Turn the connected UART peripheral off and confirm advertisements still
   arrive; restore it, wait for reconnection/subscription after the 30-second
   retry interval, then send another byte. A second UART peripheral can test
   both GATT slots; identify their records by address. Keep the startup log
   and three complete send/receive cycles, with build revisions/configurations.

For step 3, replace these definitions in the gateway's
`ARM/Nordic/nRF91/nRF91x1/exemples/BleLteGateway/src/board.h`:

```c
#define GATEWAY_GATT_NAME "UARTDemo"
#define GATEWAY_GATT_SERVICE 0x0101
#define GATEWAY_GATT_CHARACTERISTICS {0x0102}
```

These values come from `exemples/bluetooth/uart_ble.cpp` and
`include/bluetooth/blueio_blesrvc.h`. Characteristic `0x0102` provides
notifications; `0x0103` receives writes. The checked-in gateway defaults still
select BlueIOThingy, so the UART test requires this local configuration change.
UartBleDemo also advertises manufacturer data; its `source=adv` records alone
do not establish that notification forwarding works.

TPHSensorTag has nRF52832 and nRF52840 managed projects. BleAdvertiser and
UartBleDemo also have nRF54L15 projects. Select the spare board's own pin map
and BLE library configuration.
See the gateway README's [existing-example test instructions](../ARM/Nordic/nRF91/nRF91x1/exemples/BleLteGateway/README.md#test-with-existing-ble-examples)
for the source links and optional BlueIOThingy GATT checks.

Pending GATT connection attempts now have a 45-second timeout, selected by
`GATEWAY_GATT_CONNECT_TIMEOUT_SEC` in the gateway's `board.h` (0: unlimited).
GAP sends LE Create Connection Cancel and retains the pending procedure until
the controller's terminal connection event. The existing failure callback resumes
scanning and applies the 30-second sensor retry interval. A connection that wins
the cancellation race is handled normally; established links are not disconnected.
The example supplies the timeout clock from its existing timer and leaves
connection/cancellation handling inside the BLE stack.

Host regression checks cover the GAP/HCI event ordering, cancellation retries,
legacy and enhanced completion events, clock rollover and the shared host status
path. WildThing51 hardware confirmation remains pending: remove a peripheral
while `GATT connecting` is still pending, verify timeout/failure followed by scan
recovery without reset, then restore it and check notifications after retry.
Keep another source active to check that it continues reporting. The gateway
README gives the expected logs and distinguishes this from removal after a
connection has already succeeded. The LteUdp hardware result above is unchanged.

## GNSS asset tracker

Import `ARM/Nordic/nRF91/nRF91x1/exemples/AssetTracker/ioc`. This self-contained
IOsonata example combines the existing GNSS receiver, LTE and MQTT/TLS client.
Its optional nPM1300 initialization completes before the modem starts.
Set your broker, per-board client ID/topic and CA in its `src/board.h` first;
the host is empty by default because reports contain real coordinates.

The default runs continuous GNSS and sends a JSON report every 60 seconds with
QoS 1, waiting for PUBACK. Missing or stale coordinates and unavailable RSRP
are null. One pending report is retained in RAM for bounded retry; there is
no persistent offline history. LTE owns modem recovery, after which the
example reinitializes the GNSS interface without waiting for registration.

Use the existing UartUsbBridge at 115200 baud for the console. BLE is not
required. See [AssetTracker/README.md](../ARM/Nordic/nRF91/nRF91x1/exemples/AssetTracker/README.md)
for broker/CA setup, receiver settings, report fields and the bench sequence.
Host checks use the production MQTT, generic LTE and GNSS code with simulated
hardware. Debug and Release firmware links now pass for both boards; see the
[software completion checks](#software-completion-checks-2027-01-02). The actual
TLS connection, GNSS antenna control and acquisition, LTE/GNSS coexistence and
power measurements still require hardware.

## AT command terminal

Import `ARM/Nordic/nRF91/nRF91x1/exemples/LteAtClient/ioc`, select
`BOARD=WILDTHING51`, and rebuild the nRF91x1 library and example in the same
Debug or Release configuration. Also rebuild the nRF52840 library and
UartUsbBridge, select `BOARD=WILDTHING51` in the bridge, and flash both
processors. Open the bridge at 115200 baud, 8-N-1, without flow control.
Enable local echo in the terminal.

The PMIC setup is local to this example and finishes before the modem starts.
`PMIC_ENABLE=0` omits it. There is no automatic network attachment: type AT
commands to inspect the modem and then start registration. See the
[LteAtClient instructions](../ARM/Nordic/nRF91/nRF91x1/exemples/LteAtClient/README.md)
for the command sequence and input limits.

The nRF91 and nRF52840 UART receive blocks are now one byte. Previously their
four-byte blocks could leave a short command or reply waiting for more input.
This is why both libraries must also be rebuilt. The receive storage size is
retained; this change increases RX completion interrupts on these targets.

Host checks cover the production terminal with simulated UART, modem and PMIC
calls at O0/O2 with address and undefined-behavior sanitizers, plus the
production UART receive completion functions. IOcomposer firmware builds and
WildThing51 terminal reception remain to be verified on hardware.

## UDP signal reporting

LteUdp and LteUdpTaktOS send `rsrp unavailable` when `LteGetSignal()` cannot
read a measurement. A valid measurement is still sent as a number. An
unavailable signal reading does not stop the UDP exchange.

The first query runs from the registration event. Later queries run before
the next UDP transmission, after the previous radio connection may have been
released. The examples request PSM. Nordic documents that `AT+CESQ` can report
255 (unknown) while the modem is asleep, so querying before the next send can
explain a valid first reading followed by unavailable readings. The reported
RRC idle state alone does not establish that PSM was entered.

`LteGetSignal()` now reports failures through the application's global SysLog:

- `measurement unavailable (CESQ rsrp=255 rsrq=255, RRC idle)` means the AT
  command succeeded and the modem reported unknown measurements. RRC is the
  last state reported to the LTE subsystem.
- `AT+CESQ failed (<code>), response: ...` reports the command return code and
  its response. A positive code is a modem error; a negative code is a local
  command or response-buffer error, as documented by `LteAtCmd()`.
- `missing +CESQ response` or `incomplete +CESQ response` identifies a response
  the signal reader could not parse.

The query is not retried and no extra data is transmitted to wake the modem.
The follow-up capture below shows valid RSRP on all seven exchanges, including
those after the first packet. It does not reproduce or identify the cause of
the earlier failed reads. If unavailable readings recur, capture the diagnostic
line to distinguish these cases. Rebuild the nRF91x1 IOsonata library and the
example in the same configuration so that the signal diagnostics are included.

References:

- [Nordic nRF91x1 +CESQ values](https://docs.nordicsemi.com/r/bundle/ref_at_commands_nrf91x1/page/ref/at_commands/mob_termination_ctrl_status/cesq_set.html)
- [Nordic explanation of unknown signal readings in PSM](https://devzone.nordicsemi.com/f/nordic-q-a/70240/at-cesq-signal-strength-255-unknown-yet-connection-works-great/288270)

## Validation

- All 31 WildThing51 example board configurations pass C++ preprocessing and
  pin-array/type checks for UART, LEDs, buttons, wake pins and selected I2C pins.
- Existing default macro values match the original headers for 30 examples;
  the original I2CScan board block is preserved verbatim.
- The configured C/C++ include paths resolve the new family headers. Missing
  paths were added to I2CScan and the nRF91x1 UartPrbsTxTest managed projects.
- nPM1300Test passes host C++ syntax checks for both board selections.
- The seven modem/network example projects pass host C++ syntax checks with
  WildThing51 PMIC setup enabled, disabled and with their original board
  selection. With PMIC setup disabled, the preprocessed application source
  matches the previous source for WildThing51 and the original board.
- Host checks run the examples' PMIC startup block with the production driver
  and a simulated I2C interface. The 500 mA, 1000 mA, unchanged-limit and
  disabled settings pass. Bus, probe, configuration and input-limit failures
  stop startup; regulator writes and charger-enable writes are absent.
  All seven projects have the same PMIC block, placed before modem or kernel
  startup.
- The existing nPM1300 production-driver tests pass at `-O0` and `-O2` with
  address and undefined-behavior sanitizers. Leak detection was disabled for
  the host test environment.

- AssetTracker passes host checks at `-O0` and `-O2` with address and
  undefined-behavior sanitizers: 44 cases per optimization across PMIC and
  credential configurations. The real MQTT client, LTE core, GNSS driver and
  application queue run with simulated hardware. Source links, project XML,
  matching Debug/Release libraries and real-PMIC-header syntax checks pass.
  Run `python3 tests/nordic/run_asset_tracker.py`. The 2026-12-29 run used
  sdk-nrfxlib public headers from `17f4b2d128bb01358a0727e0126b580cf7e56d53`.

These host checks are separate from the maintainer's firmware and board results
below. LteUdp has a recorded board pass and BleLteGateway now has a recorded
firmware build pass. Simultaneous BLE/LTE operation and the pending-connection
cancellation still require gateway hardware validation.

### LTE UDP board capture reported 2026-12-28

With modem firmware `mfw_nrf91x1_2.0.4`, the supplied LteUdp capture shows LTE-M
roaming registration and matching replies for all twelve packets numbered
0 through 11. RRC returns to idle between exchanges. No reboot or modem fault
appears in the capture. The PMIC startup line was outside the captured portion,
so its configured current limit is not verified by this log.

The first packet reported RSRP -121; the subsequent packets reported the old
example's zero fallback. The capture predates the signal diagnostics above and
does not identify which `LteGetSignal()` failure occurred.

The LTE host tests exercise valid and unknown +CESQ readings, later recovery,
positive and negative AT errors, missing and incomplete responses, and bounded
logging after a response-buffer failure. The same reads are checked without
the optional logger linked. Run `python3 tests/net/run_lte_core.py`.

### Follow-up LTE UDP validation reported 2026-12-28

**Observed result: PASS for the seven captured exchanges.** The maintainer's
WildThing51 LteUdp screenshot shows modem firmware `mfw_nrf91x1_2.0.4`,
LTE-M roaming registration, and the console at 115200 baud. The bring-up power
setup was previously reported as USB only, with no battery connected.

The console prints `PMIC ready; input-current limit 500 mA` before modem
information and attachment. Every transmitted packet has a matching reply:

| Packet sequence | Reported RSRP (dBm) | UDP echo |
| --- | --- | --- |
| 0 | -120 | Matching reply |
| 1 | -116 | Matching reply |
| 2 | -116 | Matching reply |
| 3 | -118 | Matching reply |
| 4 | -120 | Matching reply |
| 5 | -119 | Matching reply |
| 6 | -118 | Matching reply |

RSRP continues updating after the first packet; all seven values are between
-120 and -116 dBm. There is no zero fallback, unavailable measurement or signal
query error in the capture. RRC returns to idle between exchanges, and no reboot
or modem fault appears in the shown run.

This confirms repeated signal reporting and UDP echo operation for this run.
It does not exercise the unavailable-measurement path or establish the cause of
the earlier failed readings. The PMIC current limit is the reported setting,
not a supply-current measurement. Application/library revisions and the build
configuration are not shown in the capture. This result applies to LteUdp;
BleLteGateway still needs its own hardware test.

### BleLteGateway firmware build reported 2027-01-02

**Maintainer-reported result: PASS for the supplied build.** The managed Arm
build produced `BleLteGateway.elf` and completed its GNU size step:

```text
arm-none-eabi-size --format=berkeley "BleLteGateway.elf"

   text    data     bss     dec     hex  filename
 173362    2184   85184  260730   3fa7a  BleLteGateway.elf

Finished building: BleLteGateway.siz
```

| ELF accounting | Bytes | KiB |
| --- | ---: | ---: |
| Text + initialized data | 175546 | 171.4 |
| Static RAM, data + BSS | 87368 | 85.3 |

The raw `dec` column is text + data + BSS. Static RAM here is section accounting,
not a measurement of runtime stack use or total RAM headroom.

The excerpt does not identify Debug/Release, the board-selection symbol or the
application/library revisions. It records one successful firmware build in the
WildThing51 bring-up work; it does not establish both configurations or a
Thingy:91 X firmware build. BLE scanning, notifications, cancellation, LTE
forwarding and power behavior still need observation on the board.

### Software completion checks, 2027-01-02

The requested bring-up applications and relay integration are implemented.
This pass found no additional implementation change required for the current
USB-powered bring-up scope. The remaining work is the board testing below
and any corrections those results reveal. Charging, low-power tracking and
persistent history remain separate product work.

All builds and host checks in this section used IOsonata
[`78068b72af6c5410625b2c1a3c2ae6ca619b85b9`](https://github.com/IOsonata/IOsonata/commit/78068b72af6c5410625b2c1a3c2ae6ca619b85b9).
The documentation update does not change application, library, USB or HCI code.
The nRF5340 relay Debug/Release results remain in the
[USB restoration record](thingy91x-bringup.md#nrf5340-usb-restoration-2027-01-02).

Managed builds used Eclipse Embedded CDT and xPack GNU Arm 15.2.1,
with nrfx `5822caf07442042310103c391dd91cbcaaaa1beb` (4.7.1) and
sdk-nrfxlib `17f4b2d128bb01358a0727e0126b580cf7e56d53`.
The nRF91x1 library passed Debug and Release with no warnings. Each example
used its matching library configuration and the existing nRF9120 hard-float
cellular modem archive. All sixteen builds below passed with no warnings.

Each size entry is GNU size **text / data / BSS**, in bytes:

| Board selection | Example | Debug | Release |
| --- | --- | ---: | ---: |
| WILDTHING51 | LteAtClient | 72506 / 892 / 61052 | 39718 / 880 / 61048 |
| WILDTHING51 | AssetTracker | 119324 / 976 / 51272 | 71368 / 964 / 51268 |
| WILDTHING51 | BleLteGateway | 173382 / 2184 / 85184 | 91606 / 2172 / 85180 |
| WILDTHING51 | LteUdp | 92238 / 896 / 49072 | 52858 / 884 / 49068 |
| THINGY91X | LteAtClient | 73062 / 892 / 61052 | 40230 / 880 / 61048 |
| THINGY91X | AssetTracker | 119352 / 976 / 51272 | 71396 / 964 / 51268 |
| THINGY91X | BleLteGateway | 173382 / 2184 / 85184 | 91606 / 2172 / 85180 |
| THINGY91X | LteUdp | 92238 / 896 / 49072 | 52858 / 884 / 49068 |

PMIC initialization was enabled at the default 500 mA limit. The board was
selected with `BOARD=WILDTHING51` or `BOARD=THINGY91X`. AssetTracker used the
build-only host `tracker.example.invalid`, leaving CA selection at its default
of an already-provisioned modem tag. This keeps the GNSS, LTE, MQTT and TLS
paths in both images; their symbols were checked in the resulting ELFs.
The checked-in host remains empty. Set a real broker and its CA before a board
test. No broker connection or TLS handshake was attempted by these builds.

The gateway size rows retain the two-peer example default. For the existing
Thingy network-core controller, select `GATEWAY_GATT_MAX_PEERS=1` as described
in the [companion setup](thingy91x-bringup.md#bleltegateway-companion-requirement).
That single-peer configuration also passed Debug and Release without warnings:
173382 / 2184 / 83984 bytes and 91478 / 2172 / 83980 bytes respectively.
Sizes do not measure runtime stack use, radio behavior or supply headroom.
The maintainer's earlier firmware result above is retained independently.

Host regression results at this revision:

| Check | Result |
| --- | --- |
| AssetTracker | PASS, 68 cases per optimization at O0/O2 with ASan/UBSan; both boards, optional PMIC, credentials, MQTT acknowledgements/recovery, GNSS freshness and LTE-owned modem recovery |
| LteAtClient | PASS, eight selections at O0/O2 with ASan/UBSan; command editing, short lines, notifications, startup/failure paths and Thingy antenna setup |
| BleLteGateway | PASS, six selections at O0/O2 with ASan/UBSan; advertisements, GATT notifications, recovery and queue handling |
| LTE core | PASS at O0/O2 with ASan/UBSan; network loss, modem recovery, signal availability/errors, optional socket and logger linkage |
| BLE connection cancellation | PASS, 504 checks with the production GAP/HCI code and ASan/UBSan |
| Thingy board selections | PASS, 25 supported examples with PMIC enabled, disabled and unchanged limit; seven unsupported wiring/boot selections reject explicitly |

Run the existing checks from the repository root:

```sh
python3 tests/nordic/run_asset_tracker.py
python3 tests/nordic/run_lte_at_client.py
python3 tests/nordic/run_ble_lte_gateway.py
python3 tests/net/run_lte_core.py
python3 tests/nordic/run_thingy91x_boards.py
make -C tests/bluetooth/host build/bt_gap_connect_test
ASAN_OPTIONS=detect_leaks=0 UBSAN_OPTIONS=halt_on_error=1 tests/bluetooth/host/build/bt_gap_connect_test
```

These tests simulate hardware. They do not replace the maintainer's existing
WildThing51 LteUdp and earlier Thingy hardware results, or establish new radio,
antenna, USB enumeration, TLS or power results.

### Remaining bring-up work

The branch contains the board selections, optional local PMIC initialization,
LteAtClient, BleLteGateway, AssetTracker and the fix for canceling pending GAP
connections. The following work concerns WildThing51 and the new examples.
Thingy:91 X is an already-tested reference board; its earlier core, power,
modem and managed-build results remain valid for their recorded revisions.
The maintainer also confirmed that nRF5340 USB was implemented and hardware-tested
before the relay work. This existing support is not a new feature of this branch.
See [existing Thingy validation](thingy91x-bringup.md#existing-board-validation).

| Area | Remaining work |
| --- | --- |
| BleLteGateway on WildThing51 | Run HciController on the nRF52840 and the gateway on the nRF9151. Verify TPHSensorTag advertisement forwarding, UartBleDemo or BlueIOThingy notifications, two active peers, repeated LTE sends and recovery after LTE loss. |
| Pending BLE connection | Remove a peripheral while initiation is pending. Verify cancellation after about 45 seconds, scan recovery without reset, retry when the peer returns, and continued operation of established links. The GAP/HCI host regressions already pass. |
| LteAtClient | Firmware builds pass for both boards and configurations. Check short AT commands with CR/LF/CRLF, complete replies and registration notifications through the updated UART libraries on hardware. |
| AssetTracker | Firmware builds pass for both boards and configurations. Verify the real broker TLS connection and certificate/hostname rejection, QoS 1 acknowledgements, GNSS antenna operation and fixes, stale-fix handling, reconnect/modem recovery and sustained LTE/GNSS operation. |
| WildThing51 core, peripherals and power | Record the first-test results above for its LEDs/button, clocks, timers, sleep/wake, UART and PMIC inspection. Measure its supply during LTE activity and sustained operation; the successful LteUdp capture remains the existing data-path evidence. Existing MCU and Thingy results are retained. |
| Thingy:91 X comparison | Use the previously tested board and saved antenna settings as a reference for the new examples when useful. Compare LTE UDP and GNSS/AssetTracker under the same conditions; do not repeat baseline board validation solely for the new selections. |
| Thingy:91 X nRF9151-hosted gateway | `HciUartIpcRelay` selects IPC as the controller `DeviceIntrf` of the existing HciController UART routing. HciController's USB console and worker are linked unchanged. The duplicate console remains removed. The nRF5340 library links and target USB support are restored; library and relay Debug/Release managed builds pass in the [USB restoration record](thingy91x-bringup.md#nrf5340-usb-restoration-2027-01-02). Check the [three-image gateway setup](thingy91x-bringup.md#bleltegateway-companion-requirement) on hardware next. Earlier Thingy and nRF5340 USB validation stands. |
| Build records | The new application Debug/Release matrix is recorded above. Record firmware/library revisions and configuration with each future board result; preserve the earlier maintainer results. |

Battery charging/NTC settings, PMIC interrupt use, low-power tracking and
persistent offline history are later product work. The current examples retain
their documented USB bring-up settings and keep a limited number of reports in RAM.
