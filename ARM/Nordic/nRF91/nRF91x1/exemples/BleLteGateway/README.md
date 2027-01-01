# BleLteGateway on WildThing51

For the nRF9151 side of Thingy:91 X, select `BOARD=THINGY91X` and follow the
[Thingy guide](../../../../../../docs/thingy91x-bringup.md). Its earlier board
validation stands. HciController already supports the nRF5340 network core
over IPC, and IOsonata already has the application-core IPC host. This new
nRF9151-hosted gateway uses the new
[HciUartIpcRelay](../../../../../../ARM/Nordic/nRF53/nRF5340_App/exemples/HciUartIpcRelay/README.md)
application-core image using HciController's unchanged UART routing and USB
console, with IPC selected as the controller DeviceIntrf; see the guide's
[connection details](../../../../../../docs/thingy91x-bringup.md#bleltegateway-companion-requirement).
The nRF52840 firmware described below is for WildThing51. The Thingy selection
includes its console, UART1 HCI pins and optional local nPM1300 initialization
before LTE.

This example forwards BLE manufacturer advertisements and subscribed GATT
notifications through LTE UDP. The nRF9151 runs the IOsonata BLE host, LTE and
socket interfaces in `AppRun()`. The BLYST840/nRF52840 runs the existing
[IOsonata HciController](https://github.com/IOsonata/HciController).

The application, UART configurations, timer, static storage and optional PMIC
startup are in
[`ble_lte_gateway.cpp`](../../../../../../exemples/gateway/ble_lte_gateway.cpp).
Board selection and application settings are in [`src/board.h`](src/board.h).
There is no shared example startup helper, Device Tree, Kconfig or Zephyr code.

## Build and flash

1. Import `ARM/Nordic/nRF91/nRF91x1/lib/ioc` and this example's `ioc` directory
   into IOcomposer. Build the library and `BleLteGateway` in the same Debug or
   Release configuration. The project retains the existing nRF91x1 target,
   modem archive and linker script used by `LteAtClient` and `LteUdp`.
2. WildThing51 is this project's default board. Edit `src/board.h` for the
   server, SIM APN and BLE sensors to use. The example starts LTE-M registration
   automatically; the SIM and LTE antenna must be fitted.
3. Build `HciController/nRF52840/ioc` with `BOARD=WILDTHING51` and flash the
   nRF52840. Follow its
   [build instructions](https://github.com/IOsonata/HciController/blob/main/BUILDING.md)
   for the library configuration and installed bootloader layout. The existing
   WildThing51 selection supplies both the HCI transport and console bridge.
   `UartUsbBridge` alone cannot supply the Bluetooth controller.
4. Flash `BleLteGateway` onto the nRF9151. Open HciController's **CDC 1 UART
   bridge** at **115200, 8-N-1, no flow control**. CDC 0 is the controller's own
   diagnostic log. Start the controller before resetting the nRF9151.

| Connection | nRF9151 | nRF52840 | Rate |
| --- | --- | --- | --- |
| HCI TX -> RX | UART1 TX P0.00 | UART0 RX P0.23 | 1000000 |
| HCI RX <- TX | UART1 RX P0.01 | UART0 TX P0.24 | 1000000 |
| Console TX -> RX | UART0 TX P0.02 | Bridge UART1 RX P0.21 | 115200 |
| Console RX <- TX | UART0 RX P0.03 | Bridge UART1 TX P1.04 | 115200 |
| nPM1300 SDA / SCL | I2C2 P0.11 / P0.12 | Shared bus | 100000 |

There are no HCI RTS/CTS wires on WildThing51. The HCI and console UARTs have
separate FIFO memory. This example does not drive either peer-reset pin.

## Startup and settings

Startup is: console, optional nPM1300, timer, BLE host, LTE, then scanning and
`AppRun()`. PMIC bus, probe/configuration or input-current-limit failure stops
startup before `LteInit()` can start the radio. HciController does not configure
the shared PMIC.

| Setting in `board.h` | Default | Meaning |
| --- | --- | --- |
| `PMIC_ENABLE` | `1` | Set `0` to omit PMIC initialization. |
| `PMIC_INPUT_CURRENT_MA` | `500` | USB input-current limit; `0` preserves the existing limit. |
| `PMIC_CFG` | Charging off, no output entries | Leaves BUCK voltages unchanged; no battery profile. |
| `GATEWAY_UDP_HOST`, `GATEWAY_UDP_PORT` | `echo.u-blox.com`, `7` | Same development echo endpoint as `LteUdp`; replace with your reachable server. |
| `GATEWAY_APN` | `nullptr` | SIM/network default APN. |
| `GATEWAY_RAT`, `GATEWAY_RAT_PREF` | LTE-M, no preference | Passed directly to `LteCfg_t`. |
| `GATEWAY_REPORT_MS` | `60000` | Latest readings are sent once per minute, and when LTE registers. |
| `GATEWAY_STALE_MS` | `180000` | Discard a reading after three minutes without an update. |
| `GATEWAY_MAX_REPORTS` | `16` | Total records: one per address/type/company for advertisements, one per address/type/characteristic for notifications. |
| `GATEWAY_COMPANY_ID` | `0x0177` | Manufacturer advertisement filter; `-1` accepts any company. |
| `GATEWAY_GATT_MAX_PEERS` | `2` | Simultaneous GATT sensor connections, configurable from 1 to 4. |
| `GATEWAY_GATT_CONNECT_TIMEOUT_SEC` | `45` | GAP initiation timeout in seconds; `0` leaves it unlimited. |
| `GATEWAY_GATT_SERVICE` | `0x0200` | Environmental service identifier used for discovery. |
| `GATEWAY_GATT_CHARACTERISTICS` | `{0x0201, 0x0202, 0x0203}` | Temperature, pressure and humidity notification identifiers. |
| `GATEWAY_GATT_NAME` | `"BlueIOThingy"` | Exact advertised name selecting a GATT peer; `""` disables name selection. |

The current USB-only PMIC profile disables charging. Select a different input
limit only when the USB source supports it, and configure the actual battery
profile before enabling charging.

## BLE data selection

Advertisement forwarding accepts manufacturer data with the selected company
ID. It keeps the manufacturer payload, address type, address and RSSI. The
existing `TPHSensorTag` example advertises temperature, pressure and humidity
and is the primary sensor-data test. `BleAdvertiser` supplies a simple counter
for testing without sensors. Neither example needs a BLE connection.
BlueIO TPH data is also decoded into integer Pa, centi-degrees Celsius and
centi-percent humidity; any trailing payload bytes remain in the raw data.

GATT candidates advertise either the configured 16-bit service UUID or the exact
configured name. `BlueIOThingy` is selected by name because its advertised
configuration service uses a vendor UUID. Manufacturer data alone does **not**
trigger a connection: `TPHSensorTag` is non-connectable even though it shares
BlueIOThingy's manufacturer format.

For another GATT sensor, change the name, service and characteristic identifiers
together. The discovery calls use IOsonata's existing 16-bit identifier helpers,
including the short identifiers in discovered vendor UUIDs. Select a known
connectable sensor with notification-capable characteristics. This example does
not initiate pairing or enable indications.

The stack performs discovery and owns the BLE peer records. Each application
subscription stores the address and the callback's connection handle so readings
from different peers stay separate. It writes one CCCD, waits for its completion,
then enables the next. A rejected subscription, missing service/characteristic
or discovery/setup timeout disconnects that peer. Other links keep running.
A disconnected peer may be retried after 30 seconds and a new matching report.

Connection initiation follows the existing `BtGapConnect()` completion/failure
callbacks. `GATEWAY_GATT_CONNECT_TIMEOUT_SEC` in `board.h` defaults to 45 seconds;
0 leaves initiation unlimited. The example passes this through the existing
`BtGapScanCfg_t.Param.Timeout` and supplies `BtGattMsTick()` from its timer.
The one-second BLE maintenance trigger wakes the existing status checks.
Rebuild the matching nRF91x1 library as well as the example to include the GAP
change. HciController already dispatches the standard cancellation command.

GAP owns the pending attempt and sends LE Create Connection Cancel on expiry.
It waits for the controller's terminal connection event before reporting failure
and permitting another attempt. The gateway's failure callback then resumes
scanning; a fresh matching report can retry the sensor after 30 seconds.
A connection that succeeds during cancellation proceeds through normal discovery.
Other established links remain active. A rejected cancel is logged and retried
at most once per second; a controller that stops responding still needs separate
HCI recovery.

The 45-second `GATEWAY_GATT_SETUP_MS` timeout starts **after connection** and
covers discovery and subscription. The 4000 ms connection parameter is link
supervision, independent of both timeouts. Cancellation state and controller
commands stay in the BLE stack; the example only configures the timeout and clock.

## Test with existing BLE examples

Use IOsonata's existing managed examples on separate BLE boards. TPHSensorTag
has projects in `ARM/Nordic/nRF52/nRF52832/exemples/TPHSensorTag/ioc` and
`ARM/Nordic/nRF52/nRF52840/exemples/TPHSensorTag/ioc`. Select the sensor and
pin map for the board running it. BleAdvertiser and UartBleDemo have projects
for nRF52832, nRF52840 and nRF54L15. Build each with its matching IOsonata BLE
library in the same Debug or Release configuration. The WildThing51 nRF52840
must keep running HciController.

One spare board with the required sensors can run the tests in turn. Two let
sensor advertisements continue while a UART peripheral is connected.

| Existing example | Shared source | Gateway path |
| --- | --- | --- |
| TPHSensorTag | [TPHSensorTag.cpp](../../../../../../ARM/Nordic/exemples/TPHSensorTag.cpp) | Non-connectable sensor advertisements; checks raw forwarding and TPH decoding. |
| BleAdvertiser | [ble_advertiser.cpp](../../../../../../exemples/bluetooth/ble_advertiser.cpp) | Counter-only alternative without sensors. |
| UartBleDemo | [uart_ble.cpp](../../../../../../exemples/bluetooth/uart_ble.cpp) | Received UART bytes sent as GATT notifications. |

### Advertisements

Run `TPHSensorTag` on its sensor board. Its advertised name is
`EnvSensorTag`; it places sensor data in manufacturer advertisements with
company ID `0x0177`. Leave `GATEWAY_COMPANY_ID` at its default. No gateway
GATT setting changes are needed for this path.

After LTE registration, expect echoed `source=adv` records for the tag's
address at the gateway's 60-second report interval. Every record contains
`company=0177` and raw hexadecimal `data`. TPH payloads additionally contain:

| UDP field | Unit |
| --- | --- |
| `pressure_pa` | Pa |
| `temperature_centi_c` | 0.01 degrees Celsius |
| `humidity_centi_pct` | 0.01 percent relative humidity |

Check the decoded measurements and matching UDP echoes over several cycles.
TPHSensorTag interleaves TPH, gas and battery payloads. Gas and battery records
are forwarded as raw bytes; the gateway only adds decoded fields for TPH.
It keeps the latest manufacturer payload per address and company, so a report
cycle need not contain every payload type.

TPHSensorTag is non-connectable. It must not cause a `GATT connecting` line.
Keep `GATEWAY_GATT_NAME` for the connectable notification peer; do not select
`EnvSensorTag` as a GATT candidate.

For a counter-only check, use `BleAdvertiser` with `EXTADV` disabled. Its
four-byte payload appears as eight hexadecimal digits in `data`, with the
counter in little-endian order on these Nordic targets. Counter updates depend
on the BLE port delivering the example's advertising timeout callback; an
unchanged counter alone does not mean forwarding failed. Check repeated
advertisement reports and UDP echoes. It must not trigger a connection either.

### GATT notifications

Before building the gateway for `UartBleDemo`, replace these three definitions
in its `src/board.h`:

```c
#define GATEWAY_GATT_NAME "UARTDemo"
#define GATEWAY_GATT_SERVICE 0x0101
#define GATEWAY_GATT_CHARACTERISTICS {0x0102}
```

The identifiers are defined in
[blueio_blesrvc.h](../../../../../../include/bluetooth/blueio_blesrvc.h).
`0x0102` is the UART notification characteristic; `0x0103` is the write
characteristic. These are short identifiers within the BlueIO vendor UUID.
The checked-in gateway defaults remain the BlueIOThingy environmental profile.

1. Start `UartBleDemo` on the spare board and wait for `GATT connected` and
   `GATT notifications enabled` on the gateway.
2. Open the peripheral's UART terminal at **1000000, 8-N-1, no flow control**.
   Send one ASCII `A` with no line ending. Keep the gateway's own CDC 1 console
   at **115200**. UartBleDemo sends notifications when UART bytes arrive; it
   does not produce sample values automatically.
3. Within the next 60-second report cycle, expect matching `Sent` and
   `Received` records containing `source=gatt`, `characteristic=0102` and
   `data=41`, with the peripheral's address.
4. Send `B` and `C` in separate report cycles; expect `data=42` and
   `data=43`. Wait for each echo before sending the next byte. The gateway
   retains only the latest notification for each characteristic.
5. Keep TPHSensorTag (or a separate BleAdvertiser) running to check both paths
   during LTE sends. Power off the connected UART peripheral after subscription,
   check that advertisement forwarding continues, then restore it. After the
   30-second retry interval and renewed subscription, send another byte.
   A second UartBleDemo peripheral can test the second GATT slot; distinguish
   the two by address.

UartBleDemo also sends manufacturer advertisements, so `source=adv` output from
that address alone is not a GATT pass. Use individual bytes for the first test:
typing a line can produce several notifications, of which only the latest is
retained. Continuous PRBS traffic is a separate load test and can exceed the
gateway's finite HCI storage during modem calls.

`BlueIOThingy` is an additional sensor test for GATT notifications. To use it,
restore the default name, service `0x0200` and notification identifiers
`{0x0201, 0x0202, 0x0203}` together, then rebuild the gateway.

## UDP readings

Each successful send contains one ASCII record. Example advertisement:

```text
ble source=adv seq=0 addr_type=0 addr=06:05:04:03:02:01 rssi=-61 age_ms=500 reports=3 rsrp=-121 company=0177 data=01cd8b0100d4fe8813 pressure_pa=101325 temperature_centi_c=-300 humidity_centi_pct=5000
```

Example notification:

```text
ble source=gatt seq=1 addr_type=0 addr=06:05:04:03:02:01 rssi=unavailable age_ms=500 reports=2 rsrp=unavailable characteristic=0201 data=1732
```

`data` is hexadecimal, preserving the notification's actual representation.
For BlueIOThingy's temperature characteristic, `17 32` means 23 degrees and 50
hundredths. It is not the little-endian centi-degree encoding used by the TPH
advertisement. Notification RSSI is unavailable rather than a cached scan value.
LTE RSRP is queried once per batch; a failed reading prints `unavailable`.

`reports` counts updates received for that record, and `age_ms` is its age on the
gateway. A new reading replaces an older reading for the same key. Records are
limited to 64 payload bytes; oversized readings and records refused by a full
table increment the printed counters. Fresh records are never evicted to make
room for a new source. This is a latest-value example, not a history recorder.

On LTE loss or UDP failure, unsent readings remain in RAM until the next report
interval or registration event, subject to the age limit. Successfully submitted
readings are marked sent. UDP acceptance is not delivery acknowledgement; there
is no persistent queue or resend based on an application acknowledgement. Received
UDP data is printed, including replies from an echo server.

Scans pause around DNS/modem operations. Sends are limited to one datagram per
application event, with a one-second socket send timeout, so queued BLE events
can run between sends. Established sensors can still notify during a modem call;
the HCI RX FIFO is 8 KiB. Slow DNS/modem recovery or high-rate notifications can
exceed this finite storage without RTS/CTS. Use low-rate environmental sensors
for bring-up and a numeric server address when practical. LTE PSM requests do not
make this a complete low-power application: scanning and a one-second BLE
maintenance timer remain active.

## Bench checks

1. Confirm `PMIC ready; input-current limit 500 mA` precedes LTE registration.
   A PMIC failure must stop startup. Repeat with `PMIC_ENABLE=0` only when the
   board already has the required power configuration.
2. Run `TPHSensorTag` and confirm echoed `source=adv` packets, including
   decoded TPH fields when a TPH payload is reported. It must not produce a
   `GATT connecting` line. BleAdvertiser is the counter-only alternative.
3. Apply the UART GATT settings above and run `UartBleDemo`. Wait for
   `GATT connected` followed by `GATT notifications enabled`, then send a
   single UART byte and confirm the echoed `source=gatt` record for 0102.
   Add a second peripheral if available and distinguish them by address.
4. Turn one connected peripheral off. Confirm other active sources keep
   reporting; restore it and check discovery/subscription after the retry
   interval. Send new UART input after subscription resumes.
5. Remove a selected GATT peripheral while `GATT connecting` is still pending.
   After about 45 seconds, expect an HCI connection failure with status `0x02`
   and `GATT connection failed`. GAP logs that it is waiting for cancellation
   if the terminal event has not yet arrived. Scanning must resume without a
   gateway reset.
   Restore the peripheral after the 30-second retry interval and verify a new
   connection and notifications. If connection completed before removal, this
   tests link supervision instead; repeat to exercise the pending attempt.
   Keep a second source active and confirm it continues reporting.
6. Interrupt LTE service and restore it. Check that recent readings resume,
   expired readings are omitted and failed RSRP queries show `unavailable`.
7. Run both BLE paths through repeated LTE sends while watching the controller
   and application logs for UART/HCI errors and unexpected resets.

## Reported firmware build

The maintainer reported a successful managed `BleLteGateway.elf` build on
2027-01-02. GNU size reported text 173362, data 2184 and BSS 85184 bytes:
171.4 KiB for text + data and 85.3 KiB for data + BSS. The size step completed.

The excerpt does not identify Debug/Release, the board-selection symbol or
application/library revisions. This records the supplied image's build pass;
the bench checks above remain pending. See the
[full build record and remaining work](../../../../../../docs/wildthing51-bringup.md#bleltegateway-firmware-build-reported-2027-01-02).

Separate Debug and Release managed builds now pass for both board selections
at IOsonata `78068b7`, with matching nRF91x1 libraries and no warnings. The
[software completion record](../../../../../../docs/wildthing51-bringup.md#software-completion-checks-2027-01-02)
contains configurations, dependencies and sizes. This does not replace the
maintainer's reported build or the board checks above.

## Host checks

From the IOsonata root:

```sh
python3 tests/nordic/run_ble_lte_gateway.py
```

The tests run the actual example with the production event queue, DeviceIntrf,
manufacturer/name parser, discovery queries and peer pool. Physical peripherals,
HCI procedures and LTE calls are substituted. PMIC on/off and preserved-limit
selections are checked at `-O0` and `-O2` with address and undefined-behavior
sanitizers. Separate syntax checks use the real nPM1300 header. The project XML
and matching Debug/Release library paths are checked as well.

These host checks are separate from the reported firmware build above. Radio,
USB, power and over-the-air results still require the bench checks.

Pending-connection regression coverage also runs with the real GAP and HCI
parser in `tests/bluetooth/host/bt_gap_connect_test.cpp`. It checks terminal-event
ordering, legacy/enhanced completion events, rejected commands, cancellation
races, callback restart, clock rollover and unrelated links. The ESP32-C6 central
host test exercises the shared `BtAppCheckStatus()` path through the existing
completion callbacks. These host checks do not replace the bench checks above.
