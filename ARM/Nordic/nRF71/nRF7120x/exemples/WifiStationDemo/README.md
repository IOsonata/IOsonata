# nRF7120 DK Wi-Fi station

[WifiStationDemo](ioc/) connects to a WPA2-Personal access point and obtains
an IPv4 address by DHCP. The [application](../../../../../../exemples/net/wifi_station_demo.cpp)
accepts credentials on the first DK virtual COM port. The default build
contains no credentials.

## Before flashing

Read the [Wi-Fi resource list](../WifiScan/README.md#before-flashing).
**Wi-Fi startup writes persistent settings to WICR page 0.** These include
the ROM selection and the addresses of the mailboxes in RAM2. The driver
rejects another firmware image or entry point. The linker reserves 64 KiB
at `0x200C0000` through `0x200CFFFF`. Wi-Fi uses BELLBOARD group 0 event 0
and GRTC compares 14 and 15 with interrupts 4 and 5.

Reserve KMU slots 128 through 179 for Wi-Fi. The
[key loader](../../../src/wifi_kmu_nrf71.cpp) skips occupied slots. It
temporarily enables access to SICR page 3, pushes the keys to Wi-Fi key RAM
and revokes only the slots it provisioned. CCMP requires two consecutive
empty slots. Check the allocation before using a board with provisioned keys.

## Build

1. Install the [library dependencies](../WifiScan/README.md#build), including
   lwIP 2.2.0. From the IOsonata root install the Nordic firmware headers.

   ```sh
   python3 Installer/install_nrf71_wifi.py
   ```

2. Import the [nRF7120x library](../../lib/ioc/) and [WifiStationDemo](ioc/)
   in IOcomposer. Both projects default to `NRF7120E_XXAA`. For nRF7120
   replace it with `NRF7120_XXAA` in C and C++ for Debug and Release in
   both projects. Keep `NRF_APPLICATION`.
3. Select the country of operation in [wifi_config.h](src/wifi_config.h).
   The default is the world domain `00`. Leave the SSID and password empty
   for UART entry. Values set in the header become part of the firmware.
4. Clean and rebuild the library, then build the application in the same
   configuration. Use Release for the board check.

## Board check

1. Open the first DK virtual COM port at 1000000 baud, 8N1, no flow control.
   UARTE20 uses P1.00 for TX and P1.01 for RX. Disable terminal local echo.
2. Reset the DK. After the startup scan enter the network number, or enter
   `0` and type the SSID (1 to 32 bytes). Enter the password when prompted.
   Use 8 to 63 printable ASCII characters or a 64-digit hexadecimal PMK.
   The application keeps UART credentials in RAM and does not echo the password.
3. Check the reported SSID and channel, followed by the `IPv4` line. Ping
   that address from a host on the same LAN with client isolation disabled.
4. Send `d` to disconnect and `r` to reconnect. Check that DHCP completes
   again. Repeat on 2.4 and 5 GHz. Send `q` to close IP and Wi-Fi.

| Key | Action |
| --- | --- |
| `s` | Scan while disconnected |
| `c` | Choose a network and enter credentials |
| `r` | Connect with the current credentials |
| `d` | Disconnect |
| `q` | Close IP and stop the Wi-Fi cores |

The station accepts WPA2-Personal with CCMP, PSK or PSK-SHA256, and
protected management frames with BIP-CMAC. A scan also lists networks the
station cannot join, including open, enterprise and WPA3-only networks.

[Errors 1 through 10](../WifiScan/README.md#board-check) cover startup,
mailbox operations and the scan. The station adds the following errors.

| Error | Operation |
| --- | --- |
| 11 | No matching access point with compatible security |
| 12 | Authentication |
| 13 | Association |
| 14 | WPA2 key exchange |
| 15 | Station timeout |
| 16 | Key transfer or firmware key installation |

## Network applications

[WifiHttpServer](../WifiHttpServer/README.md), [MqttDemo](../MqttDemo/README.md),
[MqttTlsDemo](../MqttTlsDemo/README.md) and [CoapDemo](../CoapDemo/README.md)
each have their own `src/wifi_config.h`. Set the country, SSID and password
locally. Keep real credentials out of Git. These programs supply
`WifiCfg_t.Network` at startup and retry automatically after loss of link.
The interactive station uses `r` to reconnect.

## Register tests

Build Debug and Release for the library and the Wi-Fi examples. Leave the
SSID and password empty and keep the default server addresses. Run from the
IOsonata root with the part selected for the builds.

```sh
python3 -m pip install 'unicorn>=2,<3' pyelftools cryptography
python3 tests/nordic/run_nrf71_wifi.py --part nrf7120e
python3 tests/nordic/run_nrf71_wifi_station.py --part nrf7120e
python3 tests/nordic/run_nrf71_wifi_apps.py --part nrf7120e
```

Use `--part nrf7120` for the nRF7120 builds. The
[station test](../../../../../../tests/nordic/run_nrf71_wifi_station.py)
executes the application ELF files with simulated firmware, peripherals
and network peers. It checks the WPA2 exchange, key handling, reconnect,
frame transfer, DHCP, ARP, ICMP and an HTTP request over TCP.

The [application test](../../../../../../tests/nordic/run_nrf71_wifi_apps.py)
delays UARTE20 transmit completion and checks that WifiScan and
WifiStationDemo print all 32 scan results with 32-byte SSIDs. It enters
credentials through UARTE20, checks that the password stays off the console
and sends `d`, `r` and `q`. It checks DHCP and ping before and after reconnect.

For the HTTP server and network clients, the test supplies credentials in
emulated flash. After the first exchange it drops the link on channel 44.
The first retry after 2 seconds finds no access point. After another
4 seconds the station finds it on channel 6. The DHCP server rejects the
old address and gives the station a new lease.

The test checks that HTTP accepts new connections, CoAP completes a GET
on a new UDP socket and MQTT subscribes again and completes a second QoS 1
echo. The clients count the simulated link loss as one failure. See the
[MQTT over TLS test](../MqttTlsDemo/README.md#register-test) to repeat the
exchange with a test CA.

ROM execution, radio operation on both bands, key transfer on silicon and
live network tests are pending.
