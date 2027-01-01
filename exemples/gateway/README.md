# IOsonata LTE/BLE UDP examples

## BleLteGateway: WildThing51

The self-contained nRF91x1 example is
[`BleLteGateway`](../../ARM/Nordic/nRF91/nRF91x1/exemples/BleLteGateway/README.md),
with source in `ble_lte_gateway.cpp`. It forwards manufacturer advertisements
and multiple peers' GATT notifications over LTE UDP. Its own `board.h` selects
WildThing51 pins, optional nPM1300 initialization, server and BLE filters.
PMIC startup precedes LTE. It uses the existing IOsonata HCI host, discovery
callbacks, socket interface and `AppRun`; HciController runs on the nRF52840.

Host checks and Debug/Release firmware builds pass for WildThing51 and
Thingy:91 X. Radio validation of this gateway remains pending. See the
[build and validation record](../../docs/wildthing51-bringup.md#software-completion-checks-2027-01-02).

## AssetTracker on nRF9151

The self-contained
[AssetTracker](../../ARM/Nordic/nRF91/nRF91x1/exemples/AssetTracker/README.md)
is implemented for WildThing51 and Thingy:91 X. It combines the existing GNSS,
LTE and MQTT/TLS interfaces, optional PMIC initialization before the modem,
QoS 1 reports and bounded reconnect. One report is retained in RAM; there is
no persistent offline history. Both configurations build and host checks pass.
Configure the broker and CA before testing GNSS acquisition and real delivery.

## Earlier Thingy:91 work

The following record concerns the original nRF9160 Thingy:91 examples.
Development branch: `ble_gateway_asset_tracker_udp` (based on IOsonata main).
These examples reuse the IOsonata LTE, UDP socket and BLE host implementations;
HciController runs independently on the companion nRF52840 of Thingy:91.
No Zephyr or NCS driver code is included.

## BleGateway: first integration milestone

Project: `ARM/Nordic/nRF91/nRF9160/exemples/BleGateway/ioc`
Application: `exemples/gateway/ble_gateway.cpp`.

- nRF9160 board configuration currently selects `NORDIC_THINGY91`.
- UART0 (1000000 baud) is the diagnostic console through HciController's CDC bridge.
- UART2 (1000000, RTS/CTS) connects to the nRF52840 HCI controller.
- BLE runs in observer mode, with active scanning and the latest advertising
  address, RSSI and cumulative report count sampled at the UDP send interval.
- LTE-M initialization, UDP socket, registration handling, timer, and
  application event queue are derived from the existing `LteUdp` example.
- UDP target currently uses the original echo-server development default,
  `echo.u-blox.com:7`, which is not a production telemetry backend.
  Set `LTE_UDP_HOST` and `LTE_UDP_PORT` in the board configuration.

**Status: built and hardware validated on Nordic Thingy:91 (October 16, 2026).**
The nRF9160 (modem firmware 1.3.6) with HciController on the nRF52840
successfully scanned BLE advertisers while sending and receiving LTE-M UDP
echo telemetry. Four consecutive messages (sequences 0 to 3) were echoed;
BLE report counts increased 552, 1044, 1217, 1676. Observed LTE-M network
registration was roaming, with intermittent unregistered/registered events.
This confirms the advertisement-observer UDP milestone only.
BLE central connections, GATT discovery/subscriptions, data batching, retry
persistence and secure cloud delivery are not implemented by this milestone.
An observer reports advertisements; it is not equivalent to a connected
sensor gateway yet.

## Earlier nRF9160 tracker proposal

This historical proposal is separate from the implemented nRF9151 MQTT/TLS
example above. The proposed UDP tracker would reuse `exemples/lte/lte_udp.cpp` for LTE/UDP and
`exemples/gnss/gnss_demo.cpp` for GNSS. It will need timestamped location
records, fix validity, location acquisition scheduling and an offline queue.
Do not assume that the Thingy:91 nRF9160 supports GNSS: revision 1 with
modem firmware 1.2.8 does not; modem firmware 1.3.4 or newer on supported
hardware is required for the existing GNSS example.

## Test gates

1. Build the new IOcomposer project against the current IOsonata and Nordic
   modem libraries; review any linker diagnostics before flashing.
2. On Thingy:91, confirm HciController UART H:4 startup and BLE scan reports.
3. Confirm LTE-M registration and receive UDP datagrams at a controlled server.
4. Run simultaneous scanning and UDP telemetry while watching modem/HCI errors.
5. Add GATT notification forwarding and exercise a known sensor before claiming
   a complete BLE sensor gateway.
6. Build and validate AssetTracker independently after BLE gateway verification.

No changes to IOsonata `main` or to HciController firmware are required for
this branch's initial application integration.

## BlueIO SensorTag and original Nordic Thingy:52

The nRF52832 `ARM/Nordic/exemples/TPHSensorTag.cpp` broadcasts non-connectable
I-SYST manufacturer data. `ARM/Nordic/exemples/BlueIOThingy/BlueIOThingy.cpp`
also advertises compatible TPH/GAS payloads, but additionally exposes
connectable GATT sensor services. BleGateway now decodes the company ID and
TPH (pressure Pa, temperature in centi-degrees Celsius, relative humidity in
centi-percent) and GAS (gas resistance and air-quality index) records into UDP.
Only the latest decoded measurement is retained; this does not provide a
multi-device history.

The **original Nordic Thingy:52** is a different firmware/protocol target:
its native environmental sensor data is exposed through its GATT services.
The BlueIO advertising decoder does not automatically cover that device.
Thingy:52 service discovery and notifications remain to implement and test.
These additional source changes have not yet been rebuilt or hardware tested.

