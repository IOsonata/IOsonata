# ESP32-C6 web server over Wi-Fi

This managed IOcomposer project runs the generic web server example,
[exemples/net/http_server.cpp](../../../../../../exemples/net/http_server.cpp),
on the C6 Wi-Fi station. It is the same source as `EthernetHttpServer` on
NUCLEO-H753ZI and LPCXpresso54628. `WIFI_DEVNO` in [src/board.h](src/board.h)
selects the Wi-Fi station in place of Ethernet. The station joins the access
point of [src/wifi_config.h](src/wifi_config.h) and keeps the link by itself,
as an Ethernet driver does, so the example has no Wi-Fi code beyond that
configuration. The server works on `SockIntrf`, see the
[small web server](../../../../../../docs/networking.md#small-web-server).

## Build and run

1. From the repository root, run `python3 Installer/install_esp32_ble.py`.
   Keep lwIP 2.2.0 in `external/lwip` beside IOsonata.
2. Edit [src/wifi_config.h](src/wifi_config.h): country, test AP SSID and password.
   With an empty SSID the station has no access point to join. The AP must be
   WPA2-Personal/CCMP, as for `MqttDemo`.
   Credentials are compiled into the image; keep real credentials out of commits.
3. Import `ESP32C6/lib/ioc` and this `ioc` directory into IOcomposer. Build the
   library first, then `WifiHttpServer`, with matching Debug or Release configurations.
4. Connect a 3.3 V UART adapter to GPIO16 TX, GPIO17 RX and common ground.
   Open **1000000 baud, 8N1**, program using the normal C6 Direct Boot procedure
   and reset.

The console shows `Waiting for the network`, then `Open http://<address>/`. Open that address in a browser on the same network.
The page reads `/status` once a second. From a computer:

```sh
curl http://<address>/status
curl "http://<address>/hello?name=Hoan"
curl -X POST http://<address>/led
```

`/status` gives the uptime, the number of requests, the address and the link
rate (`link_mbps`), the rate at which the station sends its data frames. The button of the page and `/led` turn the onboard addressable RGB
LED (GPIO8) white or off. SPI 0 drives it on MOSI with `LedWs2812`, as in
`LedDemo`, at brightness 32 of 255. For a plain LED on a GPIO, replace the
`LED_SPI_*` lines in `src/board.h` with `LED_PINS_MAP`.

It is plain HTTP without authentication. Anyone on the network can call the
routes, so use a network that is trusted.

## How it runs

- Each C6 timer has one trigger. Timer group 1 runs the IP service and timer
  group 0 the pump of the server, every 10 ms (`HTTP_DEMO_PUMP_TIMER_DEVNO`).
  The Wi-Fi station uses no timer device.
- The IP service polls the link of the interface every 250 ms. On Wi-Fi that
  poll also joins the access point again after a failure or a loss: after 2
  seconds, then after a wait that doubles after each failure, up to 60
  seconds. A station stopped by an error is started again the same way. When
  the link goes down, connections in progress end; the server takes new ones
  once DHCP has given the address back.
- The address comes from DHCP, or from the static address in `src/board.h`
  when `HTTP_DEMO_DHCP` is false.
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
   minute. The console shows `Network down` after about 10 seconds. Within
   about a minute of the access point coming back, it shows
   `Open http://<address>/` and the page works without a reset. A phone
   hotspot on 2.4 GHz, WPA2-Personal, channel 1 to 11, can serve as an access
   point to switch off.
2. Access point absent at start: reset the board with the access point off,
   switch it on after two minutes. Within about a minute the console shows
   `Open http://<address>/` and the page answers.
3. A-MPDU: on an 802.11n association, `sudo ping -l 8 -i 0.01 -c 1000 -s 1400
   <address>` from another computer. The station asks the access point for a
   block ack agreement once replies wait to be sent, then sends the replies
   that wait together. The ping must have no loss.

## Software checks

```sh
python3 tests/esp32/check_wifi_station.py --output /tmp/c6-wifi-check
```

builds this example in Debug and Release with empty and dummy credentials, with
the other C6 Wi-Fi examples. `tests/net/run_http_tap.py` (Linux, root,
`/dev/net/tun`) runs the same example source on Ethernet with the real server,
IP service and lwIP against `curl`, including the IP service closed and started
again with connections in progress. `tests/esp32/run_wifi_device.py` checks the
join, the waits and the restart of the station.
