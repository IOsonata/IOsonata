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
channel. The button of the page and `/led` toggle an external LED on GPIO6,
connected through a series resistor to GND, as for `Blinky`. The RGB LED on
GPIO8 of the C6 devkit is an addressable LED that a GPIO toggle does not drive
(`LedDemo` drives it). Change `LED_PINS_MAP` in `src/board.h` for another pin.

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
- The station sends at 1 Mbps for now, so a page takes longer than on Ethernet.

## Board checks

Use Release and save the complete console with the revision:

1. Open the page and leave it open for a minute; the status keeps updating.
   Run the three `curl` commands.
2. `ping -c 20 <address>`.
3. Turn the AP off until the console shows `Network down`, then on again. The
   console shows `Open http://<address>/` and the page works without a reset.
4. After the page has been served, make the station start again: disable DHCP on
   the AP until the 30 second DHCP timeout, then enable it. Once the console shows
   `Open http://<address>/` again, the page must answer within a few seconds.

## Software checks

```sh
python3 tests/esp32/check_wifi_station.py --output /tmp/c6-wifi-check
```

builds this example in Debug and Release with empty and dummy credentials, with
the other C6 Wi-Fi examples. `tests/net/run_http_tap.py` (Linux, root,
`/dev/net/tun`) runs the same example source on Ethernet with the real server,
IP service and lwIP against `curl`, including the IP service closed and started
again with connections in progress. This example has not been run on hardware.
