# ESP32-C6 Wi-Fi station

This managed IOcomposer project uses the shared
[`wifi_station_demo.cpp`](../../../../../../exemples/net/wifi_station_demo.cpp)
application, `Wifi : NetIntrf` and the existing bare-metal IP service.
It scans, connects to a WPA2-Personal/CCMP access point and obtains an IPv4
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
   configuration. The project links the pinned Wi-Fi archives as a group and
   uses the normal C6 Direct Boot linker script. A `.bin` is produced by the
   managed post-build step. There is no ESP-IDF bootloader/partition image.
4. Connect a 3.3 V UART adapter: GPIO16 TX, GPIO17 RX and common ground.
   Open the console at **1000000 baud, 8N1**, flash using the existing C6 Direct
   Boot procedure, then reset. This example uses UART0, not USB CDC.

The application owns all buffers and both Timer devices. Timer DevNo 0 serves
Wi-Fi protocol deadlines. Timer DevNo 1 serves IP (trigger 0) and the console
and status report (trigger 1). Scan, connection and DHCP diagnostics compare
elapsed time on the existing IP timer; there is no additional timer device
for a simple timeout. Initialization, deferred radio events, IP and station
commands run on the existing foreground `AppRun` owner.

The initial radio pool profile reserves 161792 bytes in aligned HP SRAM.
Its adequacy and peak demand require board measurement. Pool exhaustion is a
startup/operation failure; the example does not fall back to a heap. A failed
close retains resources and reports the error; type `q` again to retry.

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

## Checks completed without a board

Run the full station software check from the repository root:

```sh
python3 tests/esp32/check_wifi_station.py --output /tmp/c6-wifi-check
```

Add `--prefix /path/to/riscv-none-elf-` if needed. The batch runs 21 checks and
saves individual logs plus `results.json`. Firmware files are under
`firmware/{Debug,Release}/{WifiStationDemo,MqttDemo,CoapDemo}/{default,configured}`. This is a local command, with no
GitHub workflow. Dependencies are GCC/G++, OpenSSL development files and the
Python packages `unicorn`, `pyelftools` and `cryptography`, in addition to the
pinned radio package and lwIP 2.2.0.

`python3 tests/esp32/build_wifi_station.py --output /tmp/c6-wifi-build`
cross-compiles 103 production library source files plus the shared application
and links Debug/Release firmware with the real C6 startup, peripheral drivers, pinned
radio archives and lwIP 2.2.0. Both the default scan-only configuration and a
build with test credentials are checked. Use `--examples WifiStationDemo MqttDemo CoapDemo` to build all three.
The Direct Boot header, reset entry
and required symbols are verified. This is a GNU compile/link check using
managed source links and include paths, not a full Eclipse library build.
The configured check uses dummy credentials in its output directory only.

Recorded with xPack RISC-V GCC 15.2.0, configured build, bytes:

| Configuration | Flash binary | HP RAM data/BSS span | Executable IRAM | RAM from BSS end to stack top |
| --- | ---: | ---: | ---: | ---: |
| Debug | 619541 | 285936 | 7776 | 100640 |
| Release | 501285 | 285924 | 6520 | 100652 |

The separate WPA timer storage adds 256 bytes of fixed RAM.
The radio pools are included in the data/BSS span. Reserved NVM regions are
excluded. The remaining RAM is a link-time measurement, not measured stack or
runtime allocation headroom.

`python3 tests/esp32/run_wifi_device.py` checks the portable C/C++ API, notification
translation, callback restrictions, error propagation and retained ownership
under AddressSanitizer and UndefinedBehaviorSanitizer. Its private station
boundary is a fixture. In a ptraced host environment, run it with
`ASAN_OPTIONS=detect_leaks=0`; address/undefined-behavior checks remain enabled.
The WPA2 check now runs with the production Wi-Fi timer adapter. This exposed
and verifies the correction for an overwrite of WPA callback/context/deadline
state: the legacy timer requires its own writable storage. Short and long
deadlines, cancellation and repeated sessions run through that adapter.
The MCU Timer driver was not changed.

The station/IP check runs the public API, station owner, notifications, frame
driver and lwIP together on RV32. Each optimization level verifies DHCP, 21 UDP
echoes (1..1472 bytes), three ICMP replies, disconnect/reconnect, DHCP recovery
and close/reinitialization against an independent packet peer. Radio commands
and clocks are fixtures. Existing component checks cover IRQ, memory, PHY,
regulatory data, error cleanup and vendor integration; the shared IP packet
suite covers TCP and DNS. None of these checks establishes RF or board timing
results.
