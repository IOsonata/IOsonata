# ESP32-C6 MQTT over Wi-Fi

This managed IOcomposer project runs the MQTT client example
`exemples/net/mqtt_client.cpp` through `Wifi -> NetIntrf -> IP -> SockIntrf -> DeviceIntrf`.
It uses the same protocol source as the Nordic LTE and STM32 Ethernet
examples, with the same source: `WIFI_DEVNO` in [src/board.h](src/board.h)
selects the Wi-Fi station where the STM32 board selects Ethernet. The station
joins the access point of [src/wifi_config.h](src/wifi_config.h) and keeps the
link by itself, as an Ethernet driver does.

## Build and run

1. From the repository root, run `python3 Installer/install_esp32_ble.py`.
   Keep lwIP 2.2.0 in `external/lwip` beside IOsonata. The project links the
   C6 PHY archive and ROM maps in `external/esp32-ble/esp32c6`; no full ESP-IDF
   installation is required.
2. Edit [src/wifi_config.h](src/wifi_config.h): country, test AP SSID and password.
   With an empty SSID the station has no access point to join.
   Use WPA2-Personal/CCMP with an 8-63 character password or 64 hexadecimal
   PMK digits. Credentials are compiled into the image; keep real credentials
   out of commits. Open, WPA3-only and Enterprise APs are unsupported.
3. Set the peer in [src/board.h](src/board.h), as described below.
4. Import `ESP32C6/lib/ioc` and this `ioc` directory into IOcomposer. Build the
   library first, then `MqttDemo`, with matching Debug or Release configurations.
   The application links the MCU archive and PHY archive, without the
   Espressif MAC archives. Project References remain empty. The normal Direct Boot linker
   script and post-build step produce the `.bin` image.
5. Connect a 3.3 V UART adapter to GPIO16 TX, GPIO17 RX and common ground.
   Open **1000000 baud, 8N1**, program using the normal C6 Direct Boot procedure
   and reset. This project uses UART0, not USB CDC.

The default peer is `broker.emqx.io:1883`. The application generates
one random client ID and topic per boot, subscribes at QoS 1 and checks both
the broker's PUBACK and the matching echo. It sends synthetic data every ten
seconds. Set `MQTT_DEMO_HOST` and `MQTT_DEMO_PORT` for a local broker if preferred.
MQTT runs in plaintext over TCP in this example;
[MqttTlsDemo](../MqttTlsDemo/README.md) is the same example over TLS 1.3.

Expected progress is `Wi-Fi started, waiting for IPv4`, `Wi-Fi IPv4`, `MQTT subscribed`, then
`MQTT QoS 1 echo checked 1, failures=0`. Later checks print every ten echoes.
The existing MQTT application reports session errors and retries after 30
seconds when the network is ready. A broker interruption must create a fresh
protocol session using the same boot's client ID/topic.

## Board results

December 25, 2026, radio RNG: 50 QoS 1 echoes with `failures=0` on
`broker.emqx.io:1883`, and a new client ID at each of three boots.
test.mosquitto.org closed most connections that day. See the
[guide](../../../../../../docs/network-protocol-examples.md#validation-status).

## Connection recovery and board acceptance

The station runs on the existing `AppRun` owner. Each C6 timer has one
trigger: timer group 1 (`IP_TIMER_DEVNO`) runs the IP service and timer group 0
(`MQTT_DEMO_PUMP_TIMER_DEVNO`) the 20 ms pump of the example, as in
WifiHttpServer. Wi-Fi owns no Timer device; native MAC/WPA deadlines read the
running SYSTIMER. The station keeps the foreground queue active while
connected and does not implement CPU sleep or Wi-Fi power saving.

Use a 2.4 GHz WPA2-CCMP AP on channel 1..11 with the legacy 1 Mbps rate enabled.
The native station uses 20 MHz, with 802.11n and WMM when the AP has both;
both ends can then send A-MPDUs. PMF is
supported. See the [native profile](../../../../../../docs/networking.md#esp32-c6-wi-fi).

IP polls the link of the interface every 250 ms. On Wi-Fi that poll joins the
access point again after a failure or a loss, after 2 seconds, then after a
wait that doubles after each failure, up to 60 seconds, and starts a station
stopped by an error again. The station and IP stay initialized. A link loss
ends the socket, so a short disconnect/reconnect cannot make an old protocol
session usable again: the application opens a new one once DHCP has given the
address back. A failed start of Wi-Fi or IP is reported on the console and
the example stops there, as for Ethernet. Failures print automatically; no
status command is required.

The radio uses fixed buffers in the library and no heap, as in
`WifiStationDemo`. Stack peaks and radio timing need board measurement.

Use Release for both projects and save the complete console with the revision:

- Verify DHCP, name resolution and at least 100 checked protocol responses.
- Stop and restore the peer service. Confirm a failure log followed by a new
  session and increasing checked count, without resetting the board.
- Remove and restore the AP five times. Confirm `Network down`, reconnection
  within about a minute, DHCP and resumed protocol checks without manual
  commands.
- Start with the AP absent or the password wrong, then restore the intended AP
  configuration. Confirm that the station joins within about a minute.
- Temporarily disable DHCP on a test AP. Confirm recovery after DHCP is
  restored.

## Software checks and limits

Run the complete local batch from the repository root:

```sh
python3 tests/esp32/check_wifi_station.py --output /tmp/c6-wifi-check
```

Use `--prefix /path/to/riscv-none-elf-` when needed. It includes the actual
protocol applications at O0/O2 under ASan/UBSan, Wi-Fi join/restart tests,
native association/WPA/encrypted-frame/lwIP checks and Debug/Release firmware links for all three
C6 Wi-Fi examples. Both empty and dummy configured credentials are built.
No GitHub workflow is invoked.

The setup tests replace public hardware/IP/socket calls and test application
policy. The packet tests run the real station owner, notifications, frame
driver and lwIP with an independent peer; the packet engine hardware boundary, entropy and elapsed time are modeled. GNU firmware checks use managed source links and real
production objects, but do not run Eclipse.
The C6 station has associated and obtained an address on the board, see
[WifiStationDemo](../WifiStationDemo/README.md). This example's traffic and
recovery over Wi-Fi have not been run on hardware.

See [MQTT and CoAP examples](../../../../../../docs/network-protocol-examples.md)
and the [station example](../WifiStationDemo/README.md).
