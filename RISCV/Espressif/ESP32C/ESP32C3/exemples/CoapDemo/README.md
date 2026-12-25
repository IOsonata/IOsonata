# ESP32-C3 CoAP client over Wi-Fi

The [C6 CoapDemo](../../../ESP32C6/exemples/CoapDemo/README.md) built for the
ESP32-C3: [exemples/net/coap_client.cpp](../../../../../../exemples/net/coap_client.cpp)
on the C3 Wi-Fi station. Peer, checks and connection recovery are those of the
C6 example, and the same source runs on Ethernet and LTE. See
[WifiStationDemo](../WifiStationDemo/README.md) for the C3 differences.

Not yet run on a C3 board.

## Build and run

1. From the repository root run
   `python3 Installer/install_esp32_ble.py --target esp32c3`. Keep lwIP 2.2.0
   in `external/lwip` beside IOsonata.
2. Edit [src/wifi_config.h](src/wifi_config.h): country, test AP SSID and
   password. Credentials are compiled into the image; keep real
   credentials out of commits.
3. Import `ESP32C3/lib/ioc` and this `ioc` directory into IOcomposer. Build
   the library first, then `CoapDemo`, with matching Debug or Release
   configurations.
4. Connect a 3.3 V UART adapter: adapter RX to GPIO21, adapter TX to GPIO20,
   ground. Open **1000000 baud, 8N1**, flash with Direct Boot at offset `0x0`
   and reset.

Timer group 1 runs the IP service and timer group 0 the pump of the example.
The random bytes come from the radio (`CryptoRngEsp32RadioInstance()` in
[src/board.h](src/board.h)), once Wi-Fi runs.

## Board checks

Those of the C6 example, after the C3
[WifiMacPacketTest](../WifiMacPacketTest/README.md).
