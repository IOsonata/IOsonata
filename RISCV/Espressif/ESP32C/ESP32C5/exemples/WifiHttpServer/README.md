# ESP32-C5 web server over Wi-Fi

The [C6 WifiHttpServer](../../../ESP32C6/exemples/WifiHttpServer/README.md)
built for the ESP32-C5: the generic web server example,
[exemples/net/http_server.cpp](../../../../../../exemples/net/http_server.cpp),
on the C5 Wi-Fi station, 2.4 GHz only. Routes, page, connection recovery and
the station profile are those of the C6 example. See
[WifiStationDemo](../WifiStationDemo/README.md) for the C5 differences.

Not yet run on a C5 board.

## Build and run

1. From the repository root run
   `python3 Installer/install_esp32_ble.py --target esp32c5`. Keep lwIP 2.2.0
   in `external/lwip` beside IOsonata.
2. Edit [src/wifi_config.h](src/wifi_config.h): country, test AP SSID and
   password (a 2.4 GHz access point). Credentials are compiled into the
   image; keep real credentials out of commits.
3. [src/board.h](src/board.h) sets the 48 MHz crystal of the ESP32-C5 modules.
   For a 40 MHz board set 40000000 in `MCU_OSC`.
4. Import `ESP32C5/lib/ioc` and this `ioc` directory into IOcomposer. Build
   the library first, then `WifiHttpServer`, with matching Debug or Release
   configurations.
5. Connect a 3.3 V UART adapter: adapter RX to GPIO4, adapter TX to GPIO5,
   ground. Open **1000000 baud, 8N1**, flash with the C5 Direct Boot
   procedure and reset.

The button of the page and `/led` turn on or off an LED on GPIO6, wired
through a series resistor to ground as for the C5 Bluetooth examples
(`LED_PINS_MAP` in [src/board.h](src/board.h)). Timer group 1 runs the IP
service and timer group 0 the pump of the server.

## Board checks

Those of the C6 example, after the C5
[WifiMacPacketTest](../WifiMacPacketTest/README.md).
