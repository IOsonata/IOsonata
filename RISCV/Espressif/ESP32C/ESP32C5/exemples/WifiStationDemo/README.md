# WifiStationDemo - ESP32-C5

The [C6 WifiStationDemo](../../../ESP32C6/exemples/WifiStationDemo/README.md)
built for the ESP32-C5: the same shared
[`wifi_station_demo.cpp`](../../../../../../exemples/net/wifi_station_demo.cpp),
station, WPA2 key exchange and lwIP, over the C6 MAC packet engine with the
C5 registers. No Espressif MAC archive, WPA supplicant source or ESP-IDF SDK
is used. The station profile and the console are those of the C6 example.

Not yet run on a C5 board.

## Differences from the C6

- 2.4 GHz only, channels 1 to 11. The C5 radio also has 5 GHz; the station
  does not use it.
- The C5 Wi-Fi MAC is version 3, as the C61 (version 2 on the C6). See the
  [C5 register notes](../WifiMacPacketTest/register-notes.md).
- The C5 crypto engine is not ported: the key exchange runs on the software
  Crypto engines. CCMP is done by the MAC, as on the C6. The SNonce comes from
  the hardware random number generator.
- [src/board.h](src/board.h) sets the 48 MHz crystal of the ESP32-C5 modules
  (`MCU_OSC`). For a 40 MHz board set 40000000; the radio refuses a value
  that differs from the crystal the chip detected.
- UART0 on GPIO4 TX and GPIO5 RX.

## Build and run

1. From the repository root run
   `python3 Installer/install_esp32_ble.py --target esp32c5`. It installs the
   C5 PHY archive and ROM maps in `external/esp32-ble/esp32c5`. Keep lwIP
   2.2.0 in `external/lwip` beside IOsonata.
2. Edit [`src/wifi_config.h`](src/wifi_config.h) as for the C6 example. Values
   put in this header are compiled into the firmware; do not commit real
   credentials.
3. Import `ESP32C5/lib/ioc` and this `ioc` directory into IOcomposer. Build
   the library, then `WifiStationDemo`, in the same Debug or Release
   configuration.
4. Connect a 3.3 V UART adapter: adapter RX to GPIO4, adapter TX to GPIO5,
   ground. Open the console at 1000000 baud, 8N1, without local echo.
5. Flash the `.bin` at offset `0x0` with the Direct Boot procedure of the
   [C5 README](../../README.md) and reset.

## Board checks

Run the board checks of the C6 example, with a 2.4 GHz access point. First
run [WifiMacPacketTest](../WifiMacPacketTest/README.md): it checks the engine
without a station.

## Tests without a board

The MAC models run on the built C5 images:

```sh
python3 tests/esp32/run_wifi_mac_tx.py <Debug and Release WifiStationDemo.elf>
python3 tests/esp32/run_wifi_mac_crypto.py <Debug and Release WifiStationDemo.elf>
python3 tests/esp32/run_wifi_mac_tx_status.py <Debug and Release WifiStationDemo.elf>
```

The station, key exchange and IP code are the same as on the C6, where
`tests/esp32/check_wifi_station.py` runs them on an emulator.
