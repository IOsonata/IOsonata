# C6 station MAC hardware CCMP

The station uses the C6 MAC's inline CCMP engine for WPA2-Personal data and
pairwise protected management frames. This follows the existing
`Wifi : NetIntrf : DeviceIntrf` implementation: the private MAC owner controls
the radio, descriptors, key table and completion events. Applications keep the
same generic Wi-Fi and IP interfaces.

The generic `Crypto` provider still supplies WPA key derivation, EAPOL integrity
and BIP-CMAC for group management frames. It does not encrypt/decrypt each Wi-Fi
data frame. The MAC engine is part of the packet pipeline, not a second public
Crypto provider. There is no new task, timeout timer or heap allocation.

This implementation is built and tested below. The maintainer's C6 run after
`25b6c54` confirms protected RX delivery after the length correction: 61 frames
reached Ethernet without key, replay, decrypt or format drops. DHCP still timed
out. A radio ACK alone does not establish that the AP authenticated or forwarded
DHCP. A later reconnect exposed a separate queue-lifetime handling defect,
described in the [packet-engine notes](../WifiMacPacketTest/register-notes.md#transmit-lifetime-and-collision-completion).

The DHCP timeout came from the PTK key entry type. With the entry corrected,
the maintainer's run of `0f98c1b` completed DHCP with protected unicast frames
in both directions: see
[Board result with the corrected entry](#board-result-with-the-corrected-entry).

## C6 implementation evidence

Register behavior was checked against the C6 objects in Espressif's
[esp32-wifi-lib revision c1f74dcf9151ae21b7a3850b90952796a2806358](https://github.com/espressif/esp32-wifi-lib/tree/c1f74dcf9151ae21b7a3850b90952796a2806358):

- `libpp.a` SHA-256:
  `bab079bb63fa65e3b54e95ad4dce608daca0d55cc198fc7ef95716847687ab02`.
- `libnet80211.a` SHA-256:
  `8e3458bd0d3f3f2c3cf950eb3aedcf22f8939b0103e8a12defd96a845df4e8f7`.

These files were inspected as references. Neither archive nor the ROM packet
processor is linked into the demo. The existing `esp-phy-lib` dependency remains.

| C6 register | Use and reference |
| --- | --- |
| `0x600A4800` | Interface 0 cipher control: `0x00030103` for CCMP, from `hal_crypto_enable`. C6 bit 17 enables protected-management RX. |
| `0x600A4814` | Key-valid bitmap, written after entry contents are verified. |
| `0x600A5800 + 40 * slot` | Key entries from `hal_crypto_set_key_entry`: BSSID, cipher/interface/key-ID metadata, 16-byte key, zeroed remaining storage. |
| `0x600A4810` | Clear mask `0x003FFFC0` when enabling CCMP, following `hal_crypto_enable`. |
| `0x600A5488` | TX selector in bits 24:17: interface 0, PTK slot 4 gives `4 << 17`, from `mac_tx_set_plcp1` and `dbg_read_key_entry`. |

The station owns GTK slots 0..3 and PTK slot 4. For interface 0 and CCMP, the
upper half of each entry's second word is respectively `08CC`, `48CC`, `88CC`,
`C0CC`, `086C`; the lower half contains the last two BSSID bytes. Bits 23:21 of
that word are the entry type: 6 for the group entries, 3 for the pairwise
entry (see [Pairwise entry type](#pairwise-entry-type)). The key ID and
the entry number are separate fields. All ten words of an owned entry are
cleared on release, following `hal_crypto_clr_key_entry`.

The [C6 RX metadata definition in ESP-IDF v5.5.1](https://github.com/espressif/esp-idf/blob/v5.5.1/components/esp_wifi/include/esp_wifi_he_types.h)
places interface-match bits in byte 3, RX end state in byte 8, and RX state in
the trailer after the CSI area. The parser exposes these fields without marking
the frame authenticated. The MAC owner requires interface 0, zero error states,
an installed matching PTK/GTK, valid CCMP IV fields and enabled CCMP before
marking a protected frame usable. Nonzero hardware error states are discarded.

The pinned C6 `ccmp_decap` path subtracts eight IV bytes and eight MIC bytes
from its logical packet length without decrypting again. That does not establish
that the MIC remains in DMA: the C6 board captures below show otherwise. The
station preserves the IV for packet-number checking, excludes the stripped MIC
and FCS at the parser, and removes only the IV at Ethernet/management delivery.

## Hardware RX length correction

The run following `f7b812f` selected E2-04 on channel 11, completed WPA2,
installed mask `12` (PTK slot 4 and GTK slot 1), and read back control
`00030103`. Protected `FC=4208` frames then reached DMA with zero hardware
error states and interface 0 matched. The parser rejected them because it
assumed the hardware retained MIC bytes. Five DHCP DISCOVER frames were ACKed;
no DHCP reply reached IP. This is not evidence that any captured frame was a
DHCP OFFER; only its metadata and the first four frame bytes were logged.

| Captures | On-air `sig_len` | Metadata `dump_len` | DMA bytes | Frame bytes without MIC/FCS | Alignment bytes |
| --- | --- | --- | --- | --- | --- |
| First and second | 98 | 94 | 180 | 86 | 2 |
| Third | 282 | 278 | 364 | 270 | 2 |

DMA includes 92 metadata bytes in these captures. The parser now subtracts
the eight-byte MIC as well as FCS for interface-0 protected frames only when
the MAC owner has enabled CCMP. It then enforces the actual DMA bounds. It does
not clamp lengths, classify a short packet as authenticated, or change receive
filters. The MAC still requires its key-valid bits, interface match, valid IV
and zero hardware error states before setting the authentication indication.
Replay checks still precede plaintext delivery.

The old test model incorrectly retained the MIC. It is corrected to match the
board: metadata retains the on-air length, DMA omits the MIC, and padding is
excluded from the delivered view. Three exact metadata captures are regression
vectors, with unlogged bytes explicitly synthetic. The shipped Release ELF
reproduces the rejection with the captured 98/180 length combination.

The [RX correction build/test record](results/station-hardware-crypto-rx-2026-12-20.json)
records the updated images and tests. No validated Crypto, PHY, UART, timer,
NVM or shared IP driver is changed.

### Board result after `25b6c54`

The first supplied run selected E2-04 on channel 11 at -64 dBm, completed WPA2,
and installed key mask `14` (PTK slot 4, GTK slot 2). All 61 protected frames
passed through hardware authentication, replay checking, Ethernet conversion
and delivery to IP. MAC bad-header/state counters and station key/replay/decrypt/
format-drop counters were zero. The six individually logged protected frames
were group traffic. This establishes GTK reception for that run; it does not
establish pairwise transmit or unicast receive interoperability. Five DHCP
DISCOVER frames received radio ACKs; no DHCP reply reached IP before timeout.

The subsequent `d` / `r` run selected the same AP at -65 dBm, then failed in
authentication with queue0 lifetime status `+CB0 = 00010000`, no completion
at `+CB8`, and on-air length 34 at `+1488`. No new association or DHCP exchange
occurred in that attempt. The old handler incorrectly treated queue lifetime
expiry as a fatal MAC fault. Its correction keeps the existing transfer
callback and station retry logic; it does not claim to fix the DHCP timeout.
The console logs contain no firmware hash; these observations are associated
with the reported revision, not an independently verified flashed image.

### Follow-up and added diagnostics

The follow-up log after the queue recovery change still completed WPA2 and
delivered 54 protected frames through Ethernet without key, replay, decrypt,
format or FIFO drops. Five DHCP DISCOVER frames received radio ACKs and no
DHCP response reached IP. The log does not establish a new protected-RX
regression or establish that the AP accepted the encrypted TX contents.

The maintainer also captured DHCP on a Mac connected to E2-04. The supplied
excerpt contains four REQUEST packets from three other clients and no packet
with the previously logged C6 client address. This is a capture on another
Wi-Fi client, not the AP's input or an over-the-air capture. Its absence of
C6 traffic alone cannot localize the failure.

The new image resets software CCMP counts at AP selection so scan rejections
do not pollute connection diagnostics. Separate selected-AP counters distinguish
pairwise RX, group RX, other receiver addresses and hardware/authentication
drops. The first five protected TX submissions report lengths and selector
readback. DHCP diagnostics report transaction/client matches and IP/UDP
checksums without changing packet admission. All logging uses the existing
foreground owner and bounded SysLog mechanism; no new timer or interrupt
masking is introduced.

See the [diagnostic build/test record](results/station-diagnostics-2026-12-21.json).

### Board result of the diagnostic image

The maintainer's run of `89a3eed` (marker `Wi-Fi C6 diagnostics 20261221`)
selected E2-04 on channel 11 at -62 dBm, associated with AID 117, completed
WPA2 and installed key mask `12` (PTK slot 4, GTK slot 1). From link-up to the
30-second DHCP timeout:

| Observation | Count |
| --- | --- |
| Group data from the AP, hardware authenticated and delivered to IP | 42 (24 IPv4, 18 ARP) |
| Key, replay, decrypt, format, hardware and authentication drops | 0 |
| Unicast data from the AP to the station | 2, both cleartext EAPOL before key installation |
| Pairwise authenticated receive indications | 0 |
| DHCP DISCOVER submitted with PTK slot 4, radio ACK, completion bits 15:0 zero | 5 |
| UDP port 67/68 frames received | 0 |

Everything that uses a GTK entry works. Nothing protected by the PTK is seen
in either direction: no unicast frame arrives after key installation, and the
station's broadcast DISCOVER never comes back from the AP as a group frame.
An AP normally repeats an accepted station broadcast to its BSS, but client
isolation would also explain a missing repeat, so this log does not separate
a transmit failure from a receive failure. The PTK entry is the hardware
state both directions share.

### Pairwise entry type

`MacCryptoApply` wrote type 7 in bits 23:21 of the PTK entry (`08EC`). The
pinned `hal_crypto_set_key_entry` selects this field as follows: 7 when the
cipher field is WEP, otherwise 3 for entry 4 and above, otherwise 6. The
earlier reading of that branch sequence took 7 as the pairwise value.

Running the pinned function (the `libpp.a` above, section
`.text.hal_crypto_set_key_entry`) under Unicorn, with interface 0 and a test
BSSID, gives the upper half of the second entry word:

| Entry | Cipher | Key ID | Upper half | Type |
| --- | --- | --- | --- | --- |
| 0..3 | CCMP | 0, 1, 2, 3 | `08CC`, `48CC`, `88CC`, `C0CC` | 6 |
| 4 | CCMP | 0 | `086C` | 3 |
| 4 | WEP-40, WEP-104 | 0 | `08E4`, `08E5` | 7 |

The group values are the ones the station already wrote. The pinned station
key path (`esp_wifi_set_sta_key_internal`, `ppInstallKey`, `ic_set_key`,
`wDev_Insert_KeyEntry`) installs the PTK in entry 4 with interface 0, key ID 0
and the BSSID, so `086C` is what the reference station writes. The open
ESP32 driver [esp-wifi-hal](https://github.com/esp32-open-mac/esp-wifi-hal)
(commit `9159617`, `esp-wifi-hal/src/ll.rs`) has separate pairwise and group
flags in the same word on the older ESP32 MAC, always sets bit 22, and sets
both flags only for WEP. With the values above that reads as bit 21 pairwise
and bit 23 group.

The station now writes type 3 for the PTK entry. Slot use, key ID, cipher,
TX selector, RX checks and the key lifetime are unchanged. The key report
adds `pairwise-entry=`, the upper half of the PTK entry as read back (`086c`
once the PTK is installed). That half has no key or address bytes.

How the MAC treats type 7 on a CCMP entry is not documented. The board's TX
completion words have no state, match or error bits set (fields as decoded by
the pinned `hal_mac_get_txq_complete`), so the MAC raised no key error with
it. This is a correction to the reference value; the board run below shows
its effect.
See the [build/test record](results/station-pairwise-entry-2026-12-21.json).

### Board result with the corrected entry

The maintainer's run of branch `network/esp32c6-native-wpa` at `0f98c1b`
(marker `Wi-Fi C6 diagnostics 20261221`) selected the same AP on channel 11 at
-70 dBm, associated with AID 129, completed the 4-way handshake and installed
key mask `14` (PTK slot 4, GTK key ID 2 in slot 2). The key report reads
`control=00030103 pairwise-entry=086c`. That image also runs the IOsonata
WPA2 key exchange (`src/net/wifi_wpa.cpp`) in place of the hostap supplicant,
so the handshake against the AP is the first board result of that code.
From link-up through the sixth report:

| Observation | Count |
| --- | --- |
| DHCP: DISCOVER, DISCOVER, OFFER, REQUEST, ACK, then an IPv4 address | complete |
| Unicast protected frames from the AP, hardware authenticated | 16 |
| Group protected frames, hardware authenticated | 46 |
| Key, replay, decrypt, format, hardware and authentication drops | 0 |
| Protected frames delivered to IP | 62 of 62 |
| Data frames sent with PTK slot 4, each with a radio ACK | 8 of 8 |

The first unicast protected frame after key installation is the 616-byte DHCP
OFFER (`group=0 match=1 state=0 end=0 CCMP=1 key-id=0`). The first DISCOVER
received no answer and the second did. `buffer-full` stays at 186 in all six
reports, so it was counted before the link came up. With entry type 3 the MAC
decrypts frames addressed to the station and the DHCP server answers the
station's protected frames; with type 7 neither happened. Ping, disconnect and
reconnect, and a second AP were not part of this log.
See the [record](results/station-native-wpa-2026-12-21.json).

## Key and packet lifetime

WPA callbacks stage PTK/GTK changes in fixed storage. The foreground MAC owner
waits for the current TX to finish, stops its RX/DMA, disables the affected key
entry, writes and reads back its contents, and then enables it. Completed RX
descriptors are discarded at this boundary so old-key plaintext cannot advance
the new key's replay state. The Ethernet link is published only after the
pending hardware installation succeeds.

Only the MAC's own event source is masked during that key-table transaction.
This is needed because its DMA list and key state are replaced together. CPU
interrupts, UART interrupts and other peripherals remain enabled. Normal packet
processing uses the existing event/rearm sequence.

Queued protected TX frames retain plaintext until submission. The station
allocates the packet number then, writes the CCMP IV, and selects PTK slot 4.
The DMA buffer reserves eight bytes for the hardware MIC and four for FCS, in
addition to the existing eight-byte DMA prefix. A PTK change therefore does not
reuse a packet number from an old queued frame. Reinstalling the same key keeps
its packet numbers and does not rewrite the hardware entry.

RX packet numbers advance only after successful hardware authentication and
the existing address, format and replay checks. QoS traffic retains separate
replay state per TID. Group data uses the GTK selected by its key ID. IGTK and
BIP verification remain in the existing software path.

Disconnect, close, channel initialization and MAC failure clear the owned key
entries and staged key bytes. A key readback or idle-handshake failure resets
the MAC, wipes keys and reports failure; it cannot publish an encrypted link.

## Validation

The [queue recovery build and test record](results/station-tx-lifetime-2026-12-20.json)
records the current firmware hashes, both new hardware observations and exact
scope. The [RX correction record](results/station-hardware-crypto-rx-2026-12-20.json) and
[initial integration record](results/station-hardware-crypto-2026-12-20.json)
retain the previous images and test results:

| Check | Result |
| --- | --- |
| Full managed IOsonata C6 library, Debug and Release | PASS; two existing UART volatile-increment warnings per configuration. |
| Managed WifiStationDemo, Debug and Release | PASS; native station/WPA/lwIP and Direct Boot link checks pass. |
| Managed-ELF MAC crypto checks | PASS: all five key entries, slot selection, TX reservation, RX status/interface checks, deferred rekey, old DMA discard and failure cleanup. |
| Managed-ELF queue outcome checks | PASS: 12 lifetime/collision, DMA ownership, next-transfer and deadline cases per configuration; previous fatal outcome reproduced. |
| Existing managed packet regression | PASS: 20 event/DMA/start cases per configuration. |
| Existing raw TX regression | PASS: 16 cases per configuration, including the retained software-protected packet-test path. |
| Native RV32 station/WPA/IP tests at O0 and Os | PASS: handshake, PMF, PTK/GTK renewal, same-key reinstall, queued TX packet numbers, RX replay/TIDs, key cleanup, DHCP, ARP, DNS, UDP and TCP. |
| RX format with ASan/UBSan | PASS, including 20,000 malformed inputs. |
| Physical C6 run after `f7b812f` | WPA2/key readback PASS; protected frames reached DMA; parser rejected their lengths and DHCP timed out. |
| Physical C6 run after `25b6c54` | 61 protected frames delivered to IP, zero receive-validation drops; GTK reception observed. DHCP timed out; unicast RX and AP acceptance of encrypted TX remain unverified. |
| Physical C6 reconnect after `25b6c54` | Queue lifetime expiry during authentication incorrectly stopped the MAC. Recovery correction requires a board test. |
| Physical C6 run of `89a3eed` | WPA2/key readback PASS; 42 group frames delivered to IP with zero drops; no pairwise RX; five DISCOVER frames ACKed; DHCP timed out. |
| Pinned `hal_crypto_set_key_entry` under Unicorn | CCMP entry 4 is `086C` (type 3); entries 0..3 match the station; type 7 only for WEP. |
| MAC crypto checks after the entry type correction | PASS Debug/Release with `086C`; the `89a3eed` image fails the corrected expectation. GNU build of the managed sources and options, not the Eclipse build. |
| Station software checks after the correction | PASS 14/14 (`check_wifi_station.py`); raw TX 16 and queue outcome 12 cases per configuration PASS. |
| Physical C6 run with the corrected entry (`0f98c1b`) | WPA2 with the IOsonata key exchange, key readback `086c`; DHCP completed, IPv4 address assigned; 16 unicast and 46 group protected frames delivered with zero drops; 8 of 8 data frames ACKed. Ping and reconnect not run. |

The native tests use an independent known-key AES-CCM peer at the radio boundary.
They test the production station and IP code. The managed-ELF tests execute the
actual MAC implementation against a register/DMA model; they do not emulate the
physical AES engine, RF or timing. The models were updated for the hardware
interface. No validated Crypto, PHY, UART, timer, NVM or shared IP implementation
was changed to accommodate them.

Run the MAC crypto checks against the actual managed images with:

```sh
python3 tests/esp32/run_wifi_mac_crypto.py \
  RISCV/Espressif/ESP32C/ESP32C6/exemples/WifiStationDemo/ioc/Debug/WifiStationDemo.elf \
  RISCV/Espressif/ESP32C/ESP32C6/exemples/WifiStationDemo/ioc/Release/WifiStationDemo.elf
```

## C6 board test

Use the packaged Release binary on ESP32-C6-DevKitC-1-N8, flashed at `0x0` with
the existing Direct Boot procedure. The package uses country `VN`, blank built-in
credentials and UART entry. UART is 1,000,000 baud, 8N1, no flow control; disable
terminal local echo. Credentials remain in RAM and the password is not echoed.

Select E2-04 by its current scan number or enter its SSID with selection `0`.
Keep the console from startup through the IPv4 address or 30-second DHCP timeout.
`Wi-Fi MAC CCMP interface=0 keys=... control=00030103 pairwise-entry=086c`
confirms key installation and readback, and that the image has the pairwise
entry type. PTK is bitmap bit 4; GTK bits depend on the AP's assigned key ID.
The subsequent reports must show protected RX and Ethernet/DHCP receive traffic.

After DHCP, run the README's small and 1400-byte ping tests, then repeat
`d` / `r` five times. Use `q` to exercise close and resource/key cleanup. Repeat
on a second 2.4 GHz WPA2 network if interoperability remains unresolved. Do not
include the password when sharing the console log.
