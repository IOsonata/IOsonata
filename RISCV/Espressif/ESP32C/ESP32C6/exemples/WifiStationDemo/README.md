# ESP32-C6 Wi-Fi station

This managed IOcomposer project uses the shared
[`wifi_station_demo.cpp`](../../../../../../exemples/net/wifi_station_demo.cpp)
application, `Wifi : NetIntrf` and the existing bare-metal IP service.
The native IOsonata MAC scans and connects to a WPA2-Personal/CCMP access point;
the existing IP service requests an IPv4 address through DHCP. The latest
maintainer C6-N8 run (2026-12-21, `network/esp32c6-native-wpa` at `0f98c1b`)
found 22 APs, associated on channel 11, completed WPA2 with the IOsonata key
exchange and obtained an IPv4 address through DHCP. Ping and application
traffic are not yet validated on this board.

The current image uses [MAC hardware CCMP](hardware-crypto.md) for protected
data and unicast management frames. Keys are installed on the station's MAC
interface before the Ethernet link is published. This supersedes the earlier
software-CCMP transmit correction below. DHCP completes on the board with it.

The first hardware-CCMP board log completed WPA2 and key installation on E2-04,
then exposed an RX length error: C6 DMA strips the eight-byte MIC while metadata
still counts it. The current parser and frame delivery account for that layout.
Authentication and replay checks remain required. See the
[RX correction record](results/station-hardware-crypto-rx-2026-12-20.json).
The corrected image delivered protected traffic on the board, but DHCP still
timed out. See the [diagnostic record](results/station-diagnostics-2026-12-21.json).

The board run of that diagnostic image shows group reception working and no
frame protected by the pairwise key in either direction. The PTK key entry
was written with the entry type the reference uses only for WEP keys; it now
has the pairwise type. See [Pairwise entry type](hardware-crypto.md#pairwise-entry-type)
and the [current record](results/station-pairwise-entry-2026-12-21.json).
The board run with the corrected entry completed DHCP: see
[Board result with the corrected entry](hardware-crypto.md#board-result-with-the-corrected-entry).

The separate [MqttDemo](../MqttDemo/README.md) and [CoapDemo](../CoapDemo/README.md)
projects add application traffic and automatic recovery through the existing
generic protocol applications. This station diagnostic keeps its manual commands.

## Build and run

1. Install the pinned radio files from the repository root:
   `python3 Installer/install_esp32_ble.py`. The project links the C6 PHY
   archive and ROM maps in `external/esp32-ble/esp32c6`, the same files the BLE
   examples use. The WPA2 key exchange is built from `src/net/wifi_wpa.cpp`;
   no WPA supplicant source, Espressif MAC archive or ESP-IDF SDK is needed.
   Keep the SDK's lwIP 2.2.0 checkout in `external/lwip` beside IOsonata.
2. Edit [`src/wifi_config.h`](src/wifi_config.h). Set the country to the board's
   operating location (default `CA`). Leave SSID and password empty for UART
   entry after the startup scan. Entered credentials stay in RAM until reset,
   close or replacement; the firmware does not echo the password. Optional
   defaults in this header are compiled into the firmware; do not commit real
   credentials. The initial station profile
   accepts WPA2-Personal/CCMP, with an 8-63 character password or 64 hexadecimal
   PMK digits. Open, WPA3-only and Enterprise networks are unsupported.
3. Import `ESP32C6/lib/ioc` and this `ioc` directory into IOcomposer. Build the
   MCU library first, then `WifiStationDemo`, using the same Debug or Release
   configuration. The project links the MCU library and retained PHY archive,
   without the Espressif MAC archives, and uses the normal C6 Direct Boot linker script. A `.bin` is produced by the
   managed post-build step. There is no ESP-IDF bootloader/partition image.
4. Connect a 3.3 V UART adapter: GPIO16 TX, GPIO17 RX and common ground.
   Open the console at **1000000 baud, 8N1**, flash using the existing C6 Direct
   Boot procedure, then reset. This example uses UART0, not USB CDC. Disable
   local echo in the terminal so it does not display the password itself.

The application owns all buffers. Timer DevNo 1 has one trigger, numbered 0.
IP uses that trigger; the existing `TimerCfg_t::EvtHandler` also observes its
events and queues console/status work at 100 ms intervals. Before IP starts
and after it closes, the application uses the same trigger for the console.
There is no second trigger or additional Timer device. Wi-Fi uses elapsed SYSTIMER checks and owns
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
and prints up to 32 numbered AP records; excess scan records are released. With
compiled credentials, the application then attempts one connection. Otherwise
choose a network number and press Enter, then enter the password at
`Password (not echoed):`. Selection copies the SSID bytes directly from the
scan, including spaces, punctuation, accented letters and other UTF-8 characters.
It selects the network name, without pinning a BSSID or channel.

Choose `0` for manual `SSID:` entry, which is also used when the scan has no
records. Set the terminal text encoding to UTF-8 for non-ASCII names. The SSID
limit is 32 bytes, not 32 displayed characters. Names are preserved exactly,
including leading/trailing spaces; do not add quotes around them. CR, LF and
CRLF are accepted; backspace removes one complete UTF-8 character, and Escape
or Ctrl-C cancels and clears the partial credentials. A pasted SSID/password
pair of lines is accepted at the manual SSID prompt. Passwords remain 8-63
printable ASCII characters or 64 hexadecimal PMK digits and are never echoed.
An eight-digit password is valid, including leading zeros; no letter or symbol
is required. Empty lines at the password prompt are ignored, including extra
line terminators following the SSID/network selection.

If input is rejected, the console prints the retained character count and
separate flags for control/non-ASCII input and excess length. A flag of `1`
means that condition occurred somewhere on the line. The password and rejected
byte values are never printed. These flags remain set until the line is
submitted or cancelled, so an invalid/truncated password cannot be silently
accepted. Re-enter the complete password after a rejection.
After the password line, connection and DHCP start automatically. To leave the
station idle after scanning, cancel at the credential prompt.

| Command | Operation |
| --- | --- |
| `c` | Choose a scanned network or type its SSID, then enter the password. Disconnect first if connected. |
| `s` | Scan; completion and results print automatically. |
| `r` | Connect with the RAM/default credentials, or prompt if none are set. |
| `d` | Disconnect. |
| `q` | Clear RAM credentials, close IP, stop the station and release resources; repeat if cleanup failed. Reset to start again after a successful close. |

Commands apply outside credential entry. Press Escape before issuing a command
at a network-number, SSID or password prompt. Credentials are not saved to flash; reset prompts
again when the built-in defaults are empty.

The native station prints six data reports, five seconds apart after link-up.
These run on its existing foreground owner, using its SYSTIMER deadline checks.
The first eight DHCP messages in each direction and first eight data TX
completions also print automatically. No packet payloads, passwords or keys
are logged. No status command is needed. For a DHCP failure, retain the output
through the sixth report as well as the application's 30-second timeout.

Before starting the radio, the shared example runs the RFC 3610 CCM vector
already used by CryptoEngineTest through the selected `Crypto` provider. It
prints encryption, decryption and bad-tag rejection results. This one-time
application check uses public test data, changes no provider implementation,
and does not select a fallback provider. A pass checks this vector only; it
does not prove that the AP accepted a transmitted Wi-Fi frame.

| Log | Meaning |
| --- | --- |
| `DHCP TX type=1 ... accepted=1` | DISCOVER entered the station TX queue. Type 3 is REQUEST. |
| `data TX complete ... ACK received` | The AP acknowledged the radio frame. This alone does not establish that the AP accepted its protected contents or forwarded DHCP. |
| `station RX seen=... data=... protected-seen=...` | Frames entering station framing, before header/address/type checks. Beacons and probe responses are handled separately. Earlier rejections are counted here. |
| `data RX FC=...` | First eight data frame headers: control flags, length and address-match results only. No addresses, payload, password or key is printed. |
| `protected RX ...` | Frames reached station security checks; key, replay, missing hardware authentication and format drops are counted separately. |
| `MAC CCMP interface=0 keys=... pairwise-entry=...` | Hardware key installation/readback completed; the mask identifies occupied slots, never key contents. PTK is bit 4 and GTK IDs 0..3 are bits 0..3. `pairwise-entry` is the type/cipher/key-ID half of the PTK entry as read back: `086c` for CCMP with the pairwise type. An image without this field predates the entry type correction. |
| `MAC CCMP keys=... pending=... TX=... RX=... rejected=...` | Hardware-crypto submissions, authenticated receive indications and rejected receive indications. These do not prove DHCP completion. |
| `MAC TX CCMP #... frame=... wire=... DMA=... PLCP=... key-valid=... desc=...` | First five protected submissions: the frame, on-air and DMA lengths, selector, key-valid mask and descriptor readback. No key bytes are logged. |
| `AP data=... unicast-to-us=... group=... other-RA=...` | Data from the selected AP at the MAC receive boundary. Separates traffic addressed to this station, group traffic and another receiver. |
| `AP CCMP pairwise-ok=... group-ok=... hw-drop=... auth-drop=...` | Separate hardware authentication indications for unicast/group reception, hardware receive errors and missing authentication indications. Software replay and format checks still follow. |
| `MAC RX hw ...` | Read-only C6 hardware counters and receive-policy registers. Counters are cumulative 16-bit values, can wrap, and can include other stations. An abort count alone does not identify a lost DHCP reply. |
| `Ethernet RX queued=... delivered=... dropped=...` | Authenticated frames entered the interface FIFO, were returned to IP, or were discarded at that boundary. |
| `Ethernet types ... DHCP-ports RX=... TX=...` | IPv4/ARP/IPv6/other frames presented to the FIFO, and UDP 67/68 candidates at the IP transfer boundary, including malformed DHCP messages. |
| `DHCP TX/RX xid=... client=... transaction=... IP-sum=... UDP-sum=...` | First eight candidates per direction: transaction ID, BOOTP client match, match to the last accepted DISCOVER/REQUEST, and checksum results. `UDP-sum=none` is allowed for IPv4. This trace never rejects or modifies a packet. |
| `DHCP TX/RX ... reason=...` | A candidate cannot be parsed because its IP/UDP length or fragmentation is unsuitable. A separate message identifies missing/invalid DHCP options. IP still applies its own input validation. |
| `DHCP RX type=2 ... delivered to IP` | OFFER reached IP. Type 5 is ACK and type 6 is NAK. This does not by itself establish a lease. |
| `IPv4 a.b.c.d` | IP reports an assigned address. |

MAC packet and hardware counters are cumulative since radio initialization;
the software CCMP, selected-AP and station frame counters reset when selecting
the AP, and Ethernet counters reset at link-up. The reports are
observations only: receive validation, queue operation, DHCP retry timing and
radio settings are unchanged.

The diagnostic image prints `Wi-Fi C6 diagnostics 20261221` when selecting an
AP. Earlier CCMP rejection totals included scan traffic, so they could not
identify a failure during DHCP. The selected-AP counters fix that ambiguity.
Keep the complete log through the DHCP timeout and sixth report. If also
capturing DHCP on another LAN client, compare the printed transaction ID and
the C6 client MAC; seeing only other clients is not evidence that the C6's
radio frame was authenticated or forwarded by the AP.

Run the following as one board acceptance sequence. Save the complete console
log and the tested Git revision. Use Release for both the library and example.

- Empty defaults: `Scan complete` followed by numbered AP records. Select the
  test network by number and enter its password locally; do not include the
  password in the saved console log. For a name with special characters, check
  `Selected SSID:` against the scan. Also check manual UTF-8 entry and backspace
  if the terminal supports UTF-8 input.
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
hardware evidence. The earlier packet test passed on hardware, and the later
station run below establishes association and WPA2 authorization. Protected IP
traffic, DHCP and application recovery still require the board acceptance
sequence above.

The [UART credential build record](results/uart-station-2026-12-20.json) records
the later minimal-package check, console tests and managed Debug/Release images
with country `VN` and empty built-in credentials. Console tests include the
actual shared application, substitute the public device operations and run at
O0/O2 with ASan/UBSan. They check input handling and application decisions;
they do not establish UART hardware or radio behavior. The selected ESP-IDF
WPA source/header dependency remains in these images.

The [timer startup correction](results/timer-startup-2026-12-20.json) supersedes
those images after the board reported `IP/console timer initialization failed`.
The earlier example incorrectly requested trigger 1 on a timer with only
trigger 0. Tests now run the actual station `main()` with that limit and
reproduce the old failure. Station, MQTT and CoAP managed Debug/Release builds
pass with the corrected application setup and unchanged MCU archives. The
replacement station image still requires board association/DHCP testing.

The subsequent [DHCP investigation record](results/station-dhcp-2026-12-20.json)
records the successful timer startup, scan, association and WPA2 authorization
reported after that image. It does not identify the DHCP failure's cause.
The replacement diagnostic image adds bounded reports at the native station
and Ethernet boundaries. Tests cover IP startup before association, broadcast
and unicast DHCP replies, and a silent DHCP server without changing the
validated timer, UART, PHY, Crypto or shared IP implementations.

The next [receive investigation record](results/station-rx-2026-12-20.json)
records five DHCP DISCOVER transmissions with AP ACKs and zero frames reaching
software authentication. Beacons continued, and no DMA/header-state error was
reported. The old protected-frame counter did not cover earlier station header
and address rejections, so zero did not prove that no protected frame reached
DMA. The new image closes that observation gap and reads the MAC error counters.
No receive filter, transmit setting, authentication check or retry policy was
changed. The DHCP cause remains unresolved pending that board run.

The next board run passed the CCM encrypt/decrypt/bad-tag checks. It received
only two data frames, both cleartext WPA handshake messages. Five DHCP
DISCOVER frames were acknowledged, but no protected data reached the station.
Buffer-full remained at 638 through all six reports, so the log does not show
continuing receive-buffer exhaustion.

The earlier [software-protected TX correction](results/station-tx-2026-12-20.json)
addresses a separate, concrete mismatch found in the C6 transmit setup. The
pinned Espressif software-CCMP path selects interface 3 for an already encrypted
frame; the native MAC left that selector at interface 0. That correction used
the reference selector. This was not a demonstrated DHCP fix.
Re-test E2-04 with the replacement image, retaining startup through IPv4 or
the 30-second timeout. If it still fails, repeat on a second 2.4 GHz WPA2 AP.
After an address is assigned, use the ping acceptance sequence above.

The actual managed images can be checked independently of the radio:

```sh
python3 tests/esp32/run_wifi_mac_tx.py \
  RISCV/Espressif/ESP32C/ESP32C6/exemples/WifiStationDemo/ioc/Debug/WifiStationDemo.elf \
  RISCV/Espressif/ESP32C/ESP32C6/exemples/WifiStationDemo/ioc/Release/WifiStationDemo.elf
```

This checks the selector, frame bytes and DMA layout; it does not emulate
physical radio encryption or replace the board test. There is no change to
the validated Crypto provider, PHY, UART, timer, NVM or shared IP code.

The [SSID console correction](results/station-ssid-2026-12-20.json) adds numbered
scan selection and fixes byte-at-a-time backspace, which could split a UTF-8
character. The previous parser already passed non-ASCII input bytes through;
this change does not alter their encoding. All changes are in the shared
example, its tests and documentation. The same managed MCU libraries are used.
Console tests cover punctuation, spaces, 2/3/4-byte UTF-8 editing, byte-length
limits, scan selection/replacement, cancellation and password non-disclosure.
The special-character board case and DHCP still require the maintainer's test.

The [password input investigation](results/station-password-2026-12-20.json)
records the later report of an eight-digit password being rejected. Eight-digit
ASCII passwords pass the previous and current application tests; the board's
exact input failure is not yet reproduced. Extra line terminators could produce
a password error before any password was entered; that separate console defect
is corrected. The new refusal diagnostics distinguish missing characters,
unsupported input and excess length without displaying the password. The UART,
Wi-Fi validation and all other MCU library code remain unchanged.
