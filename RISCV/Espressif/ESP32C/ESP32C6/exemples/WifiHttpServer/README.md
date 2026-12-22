# ESP32-C6 web server over Wi-Fi

This managed IOcomposer project runs the generic web server example,
[exemples/net/http_server.cpp](../../../../../../exemples/net/http_server.cpp),
on the C6 Wi-Fi station. It is the same source as `EthernetHttpServer` on
NUCLEO-H753ZI and LPCXpresso54628. `WIFI_DEVNO` in [src/board.h](src/board.h)
selects the Wi-Fi station, and the [Wi-Fi setup](../../../../../../exemples/net/wifi_net_demo.cpp)
of `MqttDemo` and `CoapDemo` connects it. The server works on `SockIntrf`, see
the [small web server](../../../../../../docs/networking.md#small-web-server).

## Build and run

1. From the repository root, run `python3 Installer/install_esp32_ble.py`.
   Keep lwIP 2.2.0 in `external/lwip` beside IOsonata.
2. Edit [src/wifi_config.h](src/wifi_config.h): country, test AP SSID and password.
   An empty SSID leaves the network stopped and prints a configuration message
   every 30 seconds. The AP must be WPA2-Personal/CCMP, as for `MqttDemo`.
   Credentials are compiled into the image; keep real credentials out of commits.
3. Import `ESP32C6/lib/ioc` and this `ioc` directory into IOcomposer. Build the
   library first, then `WifiHttpServer`, with matching Debug or Release configurations.
4. Connect a 3.3 V UART adapter to GPIO16 TX, GPIO17 RX and common ground.
   Open **1000000 baud, 8N1**, program using the normal C6 Direct Boot procedure
   and reset.

The console shows `Wi-Fi connected`, `Wi-Fi IPv4 <address>`, then
`Open http://<address>/`. Open that address in a browser on the same network.
The page reads `/status` once a second. From a computer:

```sh
curl http://<address>/status
curl "http://<address>/hello?name=Hoan"
curl -X POST http://<address>/led
```

`/status` gives the uptime, the number of requests, the address and the Wi-Fi
channel. The button of the page and `/led` turn the onboard addressable RGB
LED (GPIO8) white or off. SPI 0 drives it on MOSI with `LedWs2812`, as in
`LedDemo`, at brightness 32 of 255. For a plain LED on a GPIO, replace the
`LED_SPI_*` lines in `src/board.h` with `LED_PINS_MAP`.

It is plain HTTP without authentication. Anyone on the network can call the
routes, so use a network that is trusted.

## How it runs

- Each C6 timer has one trigger. Timer group 1 runs the IP service and timer
  group 0 the pump of the server, every 10 ms (`HTTP_DEMO_PUMP_TIMER_DEVNO`).
  The Wi-Fi station uses no timer device.
- The pump also runs the Wi-Fi setup: connection, DHCP and recovery, as described
  in [MqttDemo](../MqttDemo/README.md#connection-recovery-and-board-acceptance).
  An AP disconnect keeps the IP service and connects again after 30 seconds. A
  connection or DHCP timeout, or a station fault, closes the IP service and the
  station and starts them again after 30 seconds. Connections in progress end,
  and the server takes new ones once the IP service is back.
- The address comes from DHCP. `HTTP_DEMO_DHCP` and the static address apply to
  Ethernet only.
- The station sends data frames at a rate that follows the ACKs, from 12 Mbps
  up to 54 Mbps, or with 802.11n from 13 up to 65 Mbps (72.2 Mbps with the
  short guard interval); both ends can send A-MPDUs. See the
  [station profile](../../../../../../docs/networking.md#supported-station-profile).

## Board checks

Run on a C6 board on 2026-12-21, with an access point without PMF on channel 11:
address by DHCP, the page and `/status` in a browser for several minutes, the
LED button on the RGB LED, `ping -c 5` and `ping -c 20 -s 1400` without loss
(1400-byte replies in 16 to 27 ms), and a reset, after which the board got the
same address and served the page again. On 2026-12-22, with 802.11n and WMM
taken by the access point, the board got its address by DHCP and
`ping -c 100 -s 1400` had no loss (5.1 to 16.2 ms, average 10.0 ms). Still to
run, with a Release build,
saving the complete console:

1. Access point lost: switch it off, or take the board out of its range, for a
   minute. The console shows `Wi-Fi disconnected: reason=200` after 10 seconds
   and `Network down`. Once the access point is back, it shows
   `Open http://<address>/` and the page works without a reset. A phone hotspot
   on 2.4 GHz, WPA2-Personal, channel 1 to 11, can serve as an access point to
   switch off.
2. Station restart: after the page has been served, disable DHCP on the access
   point until the 30 second DHCP timeout, then enable it. Once the console
   shows `Open http://<address>/` again, the page must answer within a few
   seconds.
3. A-MPDU: on an 802.11n association, `sudo ping -l 8 -i 0.01 -c 1000 -s 1400
   <address>` from another computer. The station asks the access point for a
   block ack agreement once replies wait to be sent: the console shows
   `Wi-Fi A-MPDU send: TID 0, buffer size <n>` (or `refused: status <s>`). The
   ping must have no loss.

## Software checks

```sh
python3 tests/esp32/check_wifi_station.py --output /tmp/c6-wifi-check
```

builds this example in Debug and Release with empty and dummy credentials, with
the other C6 Wi-Fi examples. `tests/net/run_http_tap.py` (Linux, root,
`/dev/net/tun`) runs the same example source on Ethernet with the real server,
IP service and lwIP against `curl`, including the IP service closed and started
again with connections in progress.
