# WifiStationDemo - ESP32-C6

Wi-Fi station with DHCP on the ESP32-C6, bare metal. The project builds the
shared [`wifi_station_demo.cpp`](../../../../../../exemples/net/wifi_station_demo.cpp)
with the C6 library. The library holds the MAC packet engine, the station and
the WPA2 key exchange (`src/net/wifi_wpa.cpp`); lwIP provides IP. No Espressif
MAC archive, WPA supplicant source or ESP-IDF SDK is used.

## What it supports

- 2.4 GHz, channels 1 to 11, 20 MHz, legacy rates. The access point must allow
  the 1 Mbps rate.
- WPA2-Personal with CCMP: PSK or PSK-SHA256 key management, with or without
  management frame protection. Password of 8 to 63 characters, or the PMK as
  64 hex digits.
- Not supported: open networks, WPA, WPA3-only and Enterprise networks, power
  saving, roaming.

## Build and run

1. From the repository root run `python3 Installer/install_esp32_ble.py`. It
   installs the C6 PHY archive and ROM maps in `external/esp32-ble/esp32c6`.
   Keep lwIP 2.2.0 in `external/lwip` beside IOsonata.
2. Edit [`src/wifi_config.h`](src/wifi_config.h). Set the country of the place
   the board is used in (default `CA`). Leave SSID and password empty to enter
   them on the console. Values put in this header are compiled into the
   firmware; do not commit real credentials.
3. Import `ESP32C6/lib/ioc` and this `ioc` directory into IOcomposer. Build the
   library, then `WifiStationDemo`, in the same Debug or Release configuration.
   The post-build step produces the `.bin`.
4. Connect a 3.3 V UART adapter: GPIO16 TX, GPIO17 RX, ground. Open the console
   at 1000000 baud, 8N1, without local echo. The example uses UART0, not USB.
5. Flash the `.bin` at offset `0x0` with the C6 Direct Boot procedure and
   reset. There is no ESP-IDF bootloader or partition table.

## Console

The application scans at startup and lists the access points it found.

| Key | Action |
| --- | --- |
| `c` | Enter credentials: pick a network from the scan or type the SSID, then the password (not echoed). They stay in RAM. |
| `s` | Scan |
| `r` | Connect |
| `d` | Disconnect |
| `q` | Close the station |

A connection prints `Connected: <SSID> channel=<n>; waiting for DHCP`, then
`IPv4 a.b.c.d`. A loss prints `Disconnected: reason=<n>`. There is no
automatic reconnect: use `r`. A connection or a DHCP request that takes more
than 30 seconds is reported as a timeout.

The library itself prints only failures: a refused authentication or
association, no usable access point for the SSID, or a MAC fault with its
register dump.

## Board checks

Run on an ESP32-C6-DevKitC-1-N8 on 2026-12-21: scan, association, WPA2 key
exchange and DHCP. Still to run:

1. Connect and wait for the address. Ping it from the same network: 20
   requests with a small payload, then 20 with a 1400-byte payload.
2. `d`, then `r`, five times, with a ping after each connection.
3. Wrong password: a disconnection reason or the connection timeout.
4. Switch the access point off and on: disconnection is reported; `r`
   connects again.
5. `q`, reset, connect again.

## Tests without a board

```sh
python3 tests/net/run_wifi_wpa.py
python3 tests/esp32/check_wifi_station.py --output /tmp/c6-wifi-check
```

The first runs the key exchange on the host against an access point model.
The second runs the station code on an RV32 emulator against the same kind of
model at the radio boundary, the component checks, and a build of the library
and the demo images from the project files. It needs host GCC/G++, a RISC-V
GCC (`--prefix /path/to/riscv-none-elf-`), Unicorn, pyelftools and
cryptography. Neither exercises the radio.

Register and key-table findings are in the
[MAC register notes](../WifiMacPacketTest/register-notes.md). Design and limits
are in [docs/networking.md](../../../../../../docs/networking.md#esp32-c6-wi-fi).
