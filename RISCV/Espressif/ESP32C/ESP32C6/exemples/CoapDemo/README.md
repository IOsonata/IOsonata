# ESP32-C6 CoAP over Wi-Fi

This managed IOcomposer project runs the existing generic CoAP
application through `Wifi -> NetIntrf -> IP -> SockIntrf -> DeviceIntrf`.
It uses the same protocol source as the Nordic LTE and STM32 Ethernet
examples. The shared [Wi-Fi setup](../../../../../../exemples/net/wifi_net_demo.cpp)
implements the existing application-only `NetDemoCustom*` hooks.

## Build and run

1. From the repository root, run `python3 Installer/install_esp32_ble.py`.
   Keep lwIP 2.2.0 in `external/lwip` beside IOsonata. The project links the
   C6 PHY archive and ROM maps in `external/esp32-ble/esp32c6`; no full ESP-IDF
   installation is required.
2. Edit [src/wifi_config.h](src/wifi_config.h): country, test AP SSID and password.
   An empty SSID leaves the network stopped and prints a configuration message.
   Use WPA2-Personal/CCMP with an 8-63 character password or 64 hexadecimal
   PMK digits. Credentials are compiled into the image; keep real credentials
   out of commits. Open, WPA3-only and Enterprise APs are unsupported.
3. Set the peer in [src/board.h](src/board.h), as described below.
4. Import `ESP32C6/lib/ioc` and this `ioc` directory into IOcomposer. Build the
   library first, then `CoapDemo`, with matching Debug or Release configurations.
   The application links the MCU archive and PHY archive, without the
   Espressif MAC archives. Project References remain empty. The normal Direct Boot linker
   script and post-build step produce the `.bin` image.
5. Connect a 3.3 V UART adapter to GPIO16 TX, GPIO17 RX and common ground.
   Open **1000000 baud, 8N1**, program using the normal C6 Direct Boot procedure
   and reset. This project uses UART0, not USB CDC.

The default peer is `coap.me:5683/test`, with read-only GET every ten
seconds. This is plaintext UDP; the example does not enable DTLS or OSCORE.
Expected progress is `Wi-Fi connected`, `Wi-Fi IPv4`, then
`CoAP public GET checked 1 code=2.05 ... failures=0`.

For the full eight-step method and payload exercise, run the repository helper
on a computer reachable from the AP:

```sh
python3 Python/coap_server.py --host 0.0.0.0 --port 5683 --verbose
```

Set `COAP_DEMO_PUBLIC_TEST` to `0` and `COAP_DEMO_HOST` to that computer's LAN
address. Permit UDP port 5683 through its firewall. The unchanged application
checks GET, CON/NON POST, PUT, DELETE, missing-resource and separate-response
behavior, with payloads up to 900 bytes. The console reports
`CoAP methods, CON/NON and separate response verified` after one complete cycle.
The existing CoAP application retains its retransmission, retry and unanswered
peer rate controls across transport recovery.

## Connection recovery and board acceptance

All station notifications and commands remain on the existing `AppRun` owner.
Notifications record loss; the next foreground application pump performs
recovery. DevNo 1 has one trigger, numbered 0. IP owns its trigger callback;
the timer's device event callback also queues the existing 20 ms application
work. If IP releases the trigger during recovery, the example resumes an idle
application tick on trigger 0 so retries continue. Wi-Fi owns no Timer device; native MAC/WPA deadlines read
the running SYSTIMER. The station keeps the foreground queue active while
connected and does not implement CPU sleep or Wi-Fi power saving.

Use a 2.4 GHz WPA2-CCMP AP on channel 1..11 with the legacy 1 Mbps rate enabled.
The initial native MAC uses 20 MHz and unaggregated legacy frames. PMF is
supported. See the [native profile](../../../../../../docs/networking.md#esp32-c6-wi-fi).

An ordinary AP disconnect prints its reason and retries association after 30
seconds, retaining the initialized station and IP service. Connection or DHCP
timeout, a stopped station or a station fault closes the socket, then IP, then
Wi-Fi, and attempts startup after 30 seconds. A failed Wi-Fi close retains the
static device and all pools; cleanup is retried before another initialization.
A short disconnect/reconnect cannot make an old protocol session usable again.
All failures print automatically; no status command is required.

The application uses the same 161792-byte fixed radio pool profile as
`WifiStationDemo`. Actual pool demand, stack peaks and radio timing need board
measurement. There is no heap fallback.

Use Release for both projects and save the complete console with the revision:

- Verify DHCP, name resolution and at least 100 checked protocol responses.
- Stop and restore the peer service. Confirm a failure log followed by a new
  session and increasing checked count, without resetting the board.
- Remove and restore the AP five times. Confirm the disconnection reason,
  reconnection, DHCP and resumed protocol checks without manual commands.
- Start with the AP absent or the password wrong. Confirm the automatic reason
  or timeout and paced retries, then restore the intended AP configuration.
- Temporarily disable DHCP on a test AP. Confirm the 30-second DHCP timeout and
  recovery after DHCP is restored.

## Software checks and limits

Run the complete local batch from the repository root:

```sh
python3 tests/esp32/check_wifi_station.py --output /tmp/c6-wifi-check
```

Use `--prefix /path/to/riscv-none-elf-` when needed. It includes the actual
protocol applications at O0/O2 under ASan/UBSan, Wi-Fi setup/recovery tests,
native association/WPA/encrypted-frame/lwIP checks and Debug/Release firmware links for all three
C6 Wi-Fi examples. Both empty and dummy configured credentials are built.
No GitHub workflow is invoked.

The setup tests replace public hardware/IP/socket calls and test application
policy. The packet tests run the real station owner, notifications, frame
driver and lwIP with an independent peer; the packet engine hardware boundary, entropy and elapsed time are modeled. GNU firmware checks use managed source links and real
production objects, but do not run Eclipse. The complete MCU library and managed examples are also built with Eclipse;
see the [build record](../WifiStationDemo/results/native-station-2026-12-20.json).
C6 station association, traffic, recovery and performance remain unverified
on hardware.

See [generic protocol examples](../../../../../../docs/network-protocol-examples.md)
and [station diagnostics](../WifiStationDemo/README.md).
