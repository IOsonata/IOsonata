# WifiStationDemo - ESP32-C3

The [C6 WifiStationDemo](../../../ESP32C6/exemples/WifiStationDemo/README.md)
built for the ESP32-C3: the same shared
[`wifi_station_demo.cpp`](../../../../../../exemples/net/wifi_station_demo.cpp),
station, WPA2 key exchange and lwIP, over the C6 MAC packet engine with the
C3 registers. No Espressif MAC archive, WPA supplicant source or ESP-IDF SDK
is used. The station profile and the console are those of the C6 example.

Not yet run on a C3 board.

## Differences from the C6

- The C3 Wi-Fi MAC is of an older generation than the C6 one: no HE, no TX
  power words. The packet engine takes the C3 register map, receive metadata
  (44 bytes and a four-byte trailer), TX words and block ack layout. See the
  [C3 register notes](../WifiMacPacketTest/register-notes.md).
- The Wi-Fi MAC runs on the radio clocks it shares with Bluetooth LE. The
  System Core keeps the radio domain on while either uses it. Wi-Fi and
  Bluetooth LE together are not supported.
- UART0 on GPIO21 TX and GPIO20 RX.

## Build and run

1. From the repository root run
   `python3 Installer/install_esp32_ble.py --target esp32c3`. It installs the
   C3 PHY archive and ROM maps in `external/esp32-ble/esp32c3`. Keep lwIP
   2.2.0 in `external/lwip` beside IOsonata.
2. Edit [`src/wifi_config.h`](src/wifi_config.h) as for the C6 example. Values
   put in this header are compiled into the firmware; do not commit real
   credentials.
3. Import `ESP32C3/lib/ioc` and this `ioc` directory into IOcomposer. Build
   the library, then `WifiStationDemo`, in the same Debug or Release
   configuration.
4. Connect a 3.3 V UART adapter: adapter RX to GPIO21, adapter TX to GPIO20,
   ground. Open the console at 1000000 baud, 8N1, without local echo.
5. Flash the `.bin` at offset `0x0` with Direct Boot and reset.

## Board checks

Run the board checks of the C6 example. First run
[WifiMacPacketTest](../WifiMacPacketTest/README.md): it checks the engine
without a station.

## Tests without a board

The station, key exchange and IP code are the same as on the C6, where
`tests/esp32/check_wifi_station.py` runs them on an emulator. The packet
engine of the C3 is checked by `run_wifi_mac_packet.py` on the C3
WifiMacPacketTest images.
