# WifiStationDemo - ESP32-C6

Wi-Fi station with DHCP on the ESP32-C6, bare metal. The project builds the
shared [`wifi_station_demo.cpp`](../../../../../../exemples/net/wifi_station_demo.cpp)
with the C6 library. The library holds the MAC packet engine, the station and
the WPA2 key exchange (`src/net/wifi_wpa.cpp`); lwIP provides IP. No Espressif
MAC archive, WPA supplicant source or ESP-IDF SDK is used.

## What it supports

- 2.4 GHz, channels 1 to 11, 20 MHz, 802.11b/g, and 802.11n (HT MCS 0 to 7)
  with WMM when the access point has both. The access point must allow the
  1 Mbps rate. Data frames are sent at a rate that follows the ACKs, up to
  54 Mbps, or 65 Mbps with HT (72.2 Mbps with the short guard interval);
  management and EAPOL frames at the lowest basic rate. With HT it accepts
  block ack agreements, so the access point can send A-MPDUs; the station
  gives IP their frames in order. It also asks for one for the data it sends
  and then sends the frames that wait together in an A-MPDU.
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

The library itself prints failures: a refused authentication or
association, no usable access point for the SSID, or a MAC fault with its
register dump. While connected it also prints its transmit and receive
counters (`Wi-Fi TX:`, `Wi-Fi TX rate`, `Wi-Fi RX:`) when they change, at
most every 2 s, the first six A-MPDUs with their block ack, and two board
checks with their result:

- `Wi-Fi queue check: <n> received held, <n> to send waited (<n> without
  room), <n> refused: PASS`. FAIL when a frame from IP was refused because
  the transmit queue was full; `not reached` until the queue was full once.
- `Wi-Fi A-MPDU check: <n> over 8000 bytes, <n> with every MPDU in the block
  ack: PASS`. PASS once the access point received an A-MPDU over 8000 bytes
  whole, FAIL when such A-MPDUs were sent and none was; `not reached` while
  the rate is below MCS 3, where no A-MPDU is that long.

## Board checks

Run on an ESP32-C6-DevKitC-1-N8 on 2026-12-21: scan, association, WPA2 key
exchange and DHCP, with an access point without PMF. On 2026-12-24 the
bursts of step 1 had 160 of 160 replies, with both check lines PASS. Still to
run, with a Release build:

1. Connect and wait for the address. Ping it from the same network: 20
   requests with a small payload, then 20 with a 1400-byte payload.
   Then bursts of eight 1400-byte requests, from a computer on the same
   access point: `for i in $(seq 20); do sudo ping -q -l 8 -c 8 -i 0.01 -s
   1400 <address>; done` (macOS). Every burst should have 8 of 8 replies,
   and the queue check line PASS. With an 802.11n access point, the A-MPDU
   check line should show PASS once the rate is MCS 3 or above.
2. `d`, then `r`, five times, with a ping after each connection.
3. Wrong password: a disconnection reason or the connection timeout.
4. Switch the access point off and on: disconnection is reported; `r`
   connects again.
5. `q`, reset, connect again.

The station uses PMF whenever the access point offers it, and PSK-SHA256
whenever the access point lists it. The console does not show which was
used; read it on the access point (`hostapd_cli all_sta`: `[MFP]` in the
flags, `AKMSuiteSelector=000fac-2` for PSK, `000fac-6` for PSK-SHA256).
Repeat step 1 for each of these access point settings:

6. PMF optional, PSK.
7. PMF required, PSK-SHA256.
8. Group key renewal every 60 seconds and pairwise key renewal every 120
   seconds. Ping without stopping for 5 minutes. After each group key
   renewal, clear the board's entry from the ARP cache of the computer
   (`sudo arp -d <address>` on macOS, `sudo ip neigh flush to <address>` on
   Linux) and ping again: the ARP request reaches the board as a group frame
   encrypted with the new key.
9. A second access point of another make.

With hostapd (2.4 GHz, 1 Mbps allowed by default with `hw_mode=g`):

```
interface=wlan0
driver=nl80211
ssid=c6-test
hw_mode=g
channel=6
wpa=2
wpa_passphrase=<8 to 63 characters>
rsn_pairwise=CCMP
# 6: PMF optional, PSK
wpa_key_mgmt=WPA-PSK
ieee80211w=1
# 7: PMF required, PSK-SHA256 (replace the two lines above)
#wpa_key_mgmt=WPA-PSK-SHA256
#ieee80211w=2
# 8: key renewal
#wpa_group_rekey=60
#wpa_ptk_rekey=120
```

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
