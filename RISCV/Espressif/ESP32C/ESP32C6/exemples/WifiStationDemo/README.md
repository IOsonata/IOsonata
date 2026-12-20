# ESP32-C6 Wi-Fi station

This managed IOcomposer project uses the shared
[`wifi_station_demo.cpp`](../../../../../../exemples/net/wifi_station_demo.cpp)
application, `Wifi : NetIntrf` and the existing bare-metal IP service.
The native IOsonata MAC scans, connects to a WPA2-Personal/CCMP access point and obtains an IPv4
address through DHCP. Radio association and DHCP have not yet been validated
on a C6 board.

The separate [MqttDemo](../MqttDemo/README.md) and [CoapDemo](../CoapDemo/README.md)
projects add application traffic and automatic recovery through the existing
generic protocol applications. This station diagnostic keeps its manual commands.

## Build and run

1. Install the pinned radio package from the repository root:
   `python3 Installer/install_esp32_wifi.py`. It supplies selected ESP-IDF
   sources, archives and ROM maps; a full ESP-IDF installation is unnecessary.
   Keep the SDK's lwIP 2.2.0 checkout in `external/lwip` beside IOsonata.
2. Edit [`src/wifi_config.h`](src/wifi_config.h). Set the country to the board's
   operating location (default `CA`). An empty SSID runs only the scan. For
   connection, set a test AP's SSID and password. Credentials are compiled into
   the firmware; do not commit real credentials. The initial station profile
   accepts WPA2-Personal/CCMP, with an 8-63 character password or 64 hexadecimal
   PMK digits. Open, WPA3-only and Enterprise networks are unsupported.
3. Import `ESP32C6/lib/ioc` and this `ioc` directory into IOcomposer. Build the
   MCU library first, then `WifiStationDemo`, using the same Debug or Release
   configuration. The project links the MCU library and retained PHY archive,
   without the Espressif MAC archives, and uses the normal C6 Direct Boot linker script. A `.bin` is produced by the
   managed post-build step. There is no ESP-IDF bootloader/partition image.
4. Connect a 3.3 V UART adapter: GPIO16 TX, GPIO17 RX and common ground.
   Open the console at **1000000 baud, 8N1**, flash using the existing C6 Direct
   Boot procedure, then reset. This example uses UART0, not USB CDC.

The application owns all buffers. Timer DevNo 1 serves IP (trigger 0) and the
console/status report (trigger 1). Wi-Fi uses elapsed SYSTIMER checks and owns
no Timer device. Its foreground queue remains active while connected; CPU
sleep and Wi-Fi power saving are not implemented. Initialization, native MAC,
WPA, IP and station commands run on the existing foreground `AppRun` owner.

The AP must be on 2.4 GHz, channel 1..11, with WPA2-CCMP and the legacy 1 Mbps
rate enabled. This initial station uses 20 MHz and unaggregated legacy frames.
PMF is supported. See the [native station profile](../../../../../../docs/networking.md#esp32-c6-wi-fi)
for exact limits and ownership.

The initial radio pool profile reserves 161792 bytes in aligned HP SRAM.
Its adequacy and peak demand require board measurement. Pool exhaustion is a
startup/operation failure; the example does not fall back to a heap. Cleanup errors print automatically; `WifiStatus().bOwned` indicates retained
resources. Packet guard/clock verification may fail after hardware release.

## Console and board checks

Failures and disconnection reasons print automatically. There is no status
command required to see them. At startup the scan reports the number found
and prints up to eight AP records; excess scan records are released. With
configured credentials, the application then attempts one connection.

| Command | Operation |
| --- | --- |
| `s` | Scan; completion and results print automatically. |
| `r` | Connect with the configured credentials, or retry after disconnection. |
| `d` | Disconnect. |
| `q` | Close IP, stop the station and release resources; repeat if cleanup failed. Reset to start again after a successful close. |

Run the following as one board acceptance sequence. Save the complete console
log and the tested Git revision. Use Release for both the library and example.

- Empty credentials: `Scan complete` followed by AP records and scan-only notice.
- Configured AP: `Connected` followed by `IPv4 a.b.c.d`. Ping that address from
  the same LAN to check frame RX/TX through the existing ICMP implementation.
  Run at least 20 requests with a small payload, then 20 with a 1400-byte
  payload. Record loss and the console output; this is not a throughput test.
- Wrong password or missing AP: automatic disconnection reason or a 30-second
  connection timeout. A timeout is a diagnostic, not proof that the radio
  request stopped; use `d`, then `r` after disconnection.
- AP with DHCP unavailable: an automatic DHCP timeout after connection.
- AP removal and restoration: automatic disconnect/IP-down logs; `r` reconnects
  explicitly. Repeat disconnect/reconnect and ping five times without resetting.
  There is no hidden automatic reconnect loop.
- `q`: successful close or a reported cleanup error with resources retained.
  Reset after successful close and repeat connection/DHCP/ping. Keep any failure
  log from startup through recovery; no manual status command is required.

## Software validation

```sh
python3 tests/esp32/check_wifi_station.py --output /tmp/c6-wifi-check
```

Add `--prefix /path/to/riscv-none-elf-` if needed. The local batch checks native
association, WPA2/PMF, encrypted frames, key renewal, reconnect and real lwIP
DHCP/DNS/TCP/UDP traffic at O0/Os. Only radio hardware, entropy and elapsed time
are fixtures in that integrated suite. The API/frame/application tests also
run with ASan/UBSan. Logs and `results.json` are saved; no workflow is invoked.
The additional GNU firmware check uses managed source links/options and builds
empty and dummy-configured Debug/Release variants of all three examples.

The complete MCU library and all four managed applications (station, MQTT,
CoAP and packet test) are built separately with Eclipse. See
[the native station build record](results/native-station-2026-12-20.json) for
image hashes, sizes, toolchain and the distinction between software checks and
hardware evidence. Existing hardware results cover the earlier packet test;
association, protected station traffic, DHCP and application recovery still
require the board acceptance sequence above.
