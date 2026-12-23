# ESP32-C6 Wi-Fi MAC register notes

Register, descriptor and key-table facts that
`RISCV/Espressif/src/wifi_mac_packet_esp32c6.cpp` and the C6 station rely on.
The public C6 TRM and ROM symbol maps do not describe the Wi-Fi packet engine.
What is written here was read from the reference files listed below and
confirmed on the board where stated. No Espressif MAC archive is linked.

## References

| File | Revision | Use |
| --- | --- | --- |
| `esp32c6/libpp.a`, SHA-256 `bab079bb63fa65e3b54e95ad4dce608daca0d55cc198fc7ef95716847687ab02` | [esp32-wifi-lib `c1f74dcf`](https://github.com/espressif/esp32-wifi-lib/tree/c1f74dcf9151ae21b7a3850b90952796a2806358/esp32c6) | Read as a reference for register use. Not linked. |
| `esp32c6/libnet80211.a`, SHA-256 `8e3458bd0d3f3f2c3cf950eb3aedcf22f8939b0103e8a12defd96a845df4e8f7` | Same revision | Read as a reference for key handling. Not linked. |
| `esp32c6/libphy.a`, SHA-256 `69d43dbc33da2b72abd7c251c0b61e7f1ace000884a448e0b8790704cad368b7` | [esp-phy-lib `45ce2703`](https://github.com/espressif/esp-phy-lib/tree/45ce2703403784b4c3983a52e453988d61eb0e9d) | Linked. Installed by `Installer/install_esp32_ble.py`. |
| ESP-IDF v5.5.1 | [`fcae3288`](https://github.com/espressif/esp-idf/tree/fcae32885b0296b32044cb99ecbdc50d98dddb83) | Modem clock setup, RX metadata definition, regulatory table. |

PHY calls used besides calibration and release: `phy_wifi_enable_set(uint8_t)`,
`chip_v7_set_chan(uint16_t, uint8_t)` (second argument zero for 20 MHz),
`phy_get_max_pwr(uint8_t, int8_t[2])` and `phy_disable_low_rate()`.

All offsets below are relative to `0x600A4000` unless an absolute address is
given.

## Clocks and memory

- The MAC needs the WIFIPWR clock besides the MAC, baseband and front-end
  clocks: bit 0 of `0x600AF018` and bit 18 of `0x600AF020`.
  `Esp32C6WifiClockEnable()` sets both and the release restores them. The
  packet engine checks both bits before PHY calibration and stops if either
  is clear.
- Bit 27 of `0x600AD030` is cleared: the station stays awake and does not use
  the RTC timer conversion.
- DMA descriptors and buffers must be in modem-accessible SRAM,
  `[0x40810000, 0x40880000)`, requested with `Esp32C6ModemRamEnable(Start, Size)`.
  The packet engine uses one static block of 18576 bytes: eight RX buffers of
  2048 bytes, one TX buffer, descriptors and guards.

## Initialization

| Operation | Reference functions | State |
| --- | --- | --- |
| Ready, stop, restart | `hal_init`, MAC enable/disable helpers | `+DDC` bit 1 requests ready, bit 0 reports it; `+C00` bits 7:4 stop the MAC; `+080` bit 31 enables RX |
| Active MAC blocks | `hal_mac_init`, `hal_mac_deinit` | Clear mask `0x00FF1000` at `+CA8` and check the readback before RX starts |
| Timing and rates | `mac_txrx_init`, `hal_he_set_mac_delay`, `hal_he_set_bbrxhung_time` | `+C54/+C58` timing; `+C1C/+C20/+C24` RX watchdog; `+440/+444/+44C/+450` response rate map |
| HE defaults | `hal_he_init`, `hal_init_bf`, `hal_init_tb_tx` | Common HE state, inactive secondary interfaces, queue memory `+15F0..+17CC` cleared |
| TX power | `hal_init_tx_pwr`, `hal_init_tb_power`, `hal_init_imrsp_power` | Two calibrated bytes per rate from the PHY; queue 0 power at `+14AC` |
| RX policy | `hal_mac_rx_set_policy`, `mac_last_rxbuf_init` | Management and data capture; interface 0 MAC address at `+05C/+060` |
| Keys | `hal_crypto_init` | No key selected until the station installs one |
| Radio priorities | `hal_coex_pti_init`, `hal_set_default_wifi_pti` | Wi-Fi only; no Bluetooth schedule |

Order for each channel, as `WifiMacPacketChannel` does it:

1. Select the channel in the PHY: `phy_wifi_enable_set(1)`, `chip_v7_set_chan`.
2. Request MAC ready and wait for it. Setting the MAC stop bits before this
   handshake failed on the board.
3. Disable RX and wait for the MAC blocks to go idle. Clearing RX enable alone
   does not end a reception in progress.
4. Program the common settings and bind the RX descriptor list.
5. Clear the block-stop mask at `+CA8` and check that it cleared.
6. Clear pending events, enable RX, enable the event mask.

A channel change resets the MAC before the descriptors are replaced.

## Events

| Offset | Reference name | Use |
| --- | --- | --- |
| `+C40` | `INT_ENA_WDEV` | Event enable mask |
| `+C44` | `INT_RAW_WDEV` | Latched events before masking |
| `+C48` | `INT_ST_WDEV` | Enabled events |
| `+C4C` | Clear | Write the captured bits to acknowledge them |

Bit 14 is RX completion, bit 7 TX completion, bit 19 TX lifetime expiry and
bit 8 collision. The interrupt handler reads `+C48`. It acknowledges the TX
bits at `+C4C` and completes the transmission there: the TX callback may
submit the next frame, so the transmit queue drains from the interrupt. For
bit 14 it keeps the value and masks only that source at `+C40`; the
foreground acknowledges it at `+C4C` before it reads descriptors, then
enables it again. Reading `+C48` returns zero for a masked source.

Transmit DMA reads a frame of the caller's queue in place. The queue is in
the engine's DMA block (`WifiMacPacketTxMemory`), the one SRAM region that
`Esp32C6ModemRamEnable` opens to the modem: each frame starts on a 4-byte
boundary with room for the 8-byte DMA prefix before it and for the FCS or
MIC and padding after it. A frame from elsewhere (scan probe, block ack
request, packet test) is copied to a 2 KB buffer.

## Receive

| Item | Format |
| --- | --- |
| Descriptor | 12 bytes: control, buffer address, next address |
| Capacity | Control bits 13:0 |
| DMA length | Control bits 27:14 |
| Given to hardware | Bit 31 set, bits 30:29 clear, length equal to capacity |
| End of frame | Bit 30 |
| RX base | `+084` |
| RX next | `+088`; zero means the hardware has no next descriptor |
| RX last | `(+08C & 0xFFFFF) \| (+C70 & 0xFFF00000)` |
| Reload | Set bit 0 of `+080` after linking the new tail and wait for it |
| Frame metadata | 84 bytes, then the CSI bytes (count in byte 33 and byte 34 bits 1:0) |
| Trailer | Eight bytes after the CSI; the low 14 bits of its first word are the frame length, byte 4 the RX state |
| Frame bytes | Start at `92 + CSI`. Length is the trailer length minus the 4-byte FCS, which is not in DMA |

The foreground is the only owner of the descriptor list. It takes complete
frames, returns their descriptors, links them at the tail and requests a
reload. When the hardware has used the whole list (`RX next` reads zero),
appending is not enough and the list has to be restarted: see `MacRxRestart`.
Frames with a nonzero RX state are counted and dropped.

## Transmit, queue 0

One descriptor per frame, with owner bit 31 and end-of-frame bit 30 set, bit
29 clear and the DMA length in bits 27:14. The buffer starts with an 8-byte
prefix whose low 14 bits hold the on-air length including FCS; four bytes are
reserved for the hardware FCS.

| Offset | Use | Reference functions |
| --- | --- | --- |
| `+D68` | Lifetime in TU in bits 11:0, backoff slots in bits 21:12, AIFSN in bits 27:24, bits 31:28 set to 1 | `hal_mac_tx_config_timeout`, `hal_mac_tx_config_edca` |
| `+D60` | Bit 31 SW_RTS: an RTS before the PPDU, set by the vendor for txinfo bit 8 (frames over the RTS threshold); bit 30 SW_CTS (CTS to self), never set by the pinned vendor code (names from the `dbg_read_txq_conf2` text); HT: smallest A-MPDU subframe of the peer in bytes (`rcUpdateAMPDUParam`: 20, 40, 76, 148 for 2 us or less, 4, 8, 16 us) in bits 9:0, 19:10 and 29:20; zero for one frame here | `mac_tx_set_txop_q`, `mac_tx_set_htsig` |
| `+D6C` | Low 20 bits of the descriptor address; bits 22:21 (bit 22 for HT only, below); response in bits 26:24: 0 none, 1 ACK, 2 block ack (flag bit 19 of the vendor frame: A-MPDU or block ack request); bits 31:30 start the queue | `mac_tx_set_plcp0`, `mac_tx_set_txop_q`, `hal_mac_txq_enable` |
| `+1488` | Legacy on-air length in bits 11:0 (legacy only), rate code in bits 16:12, key selector in bits 24:17, format in bits 26:25 (0 legacy, 1 HT) | `mac_tx_set_plcp1` |
| `+1494` | HT-SIG: MCS in bits 6:0, 40 MHz in bit 7, length in bits 23:8, then from bit 24 smoothing, not sounding, reserved (all three 1), aggregation, STBC (2 bits), LDPC, short guard interval | `mac_tx_set_htsig` |
| `+14AC` | Power byte of the rate in bits 7:0 (HT: both bytes, bits 15:0), both power bytes of the response (RTS) rate in bits 23:16 and 31:24 | `hal_mac_tx_set_ppdu` |
| `+14B0` | HT: the MPDUs of an A-MPDU in bits 6:0, 13:7 and 20:14 (bytes 42, 46, 42 that `ppCalTxAMPDULength` counts); zero for one frame | `mac_tx_set_htsig` |
| `+14B8` | HT only: MCS in bits 31:28, bits 23:22 as `+14BC`, length (of the whole A-MPDU for an A-MPDU) in bits 15:0; zero for legacy frames | `mac_tx_set_len` |
| `+14BC` | Bit 2 set, 1 in bits 23:22, RTS rate in bits 13:6 (the vendor writes the response rate of the frame; the engine writes the protection rate for a protected frame) | `mac_tx_set_len`, `mac_tx_get_rts_rate` |
| `+14C0` | Duration, from the frame's duration field: SIFS and the ACK at the response rate | `mac_tx_set_duration` |
| `+CB8/+CB4` | Completed queues / clear | `hal_mac_get_txq_state`, `hal_mac_clr_txq_state` |
| `+CB0/+CAC` | Collision bits 10:0 and lifetime bits 23:16 / clear | Same |
| `+14E8` | Completion reason in bits 15:12; zero is success | `hal_mac_get_txq_complete` |
| `+14DC` | Block ack that answered the queue: starting sequence number in bits 15:4, TID in bits 19:16 | `hal_mac_tx_get_blockack` |
| `+14D8/+14D4` | Its bitmap, bits 0 to 31 and 32 to 63 | Same |

Rate codes are those of ESP-IDF `wifi_phy_rate_t`: 0 to 3 DSSS/CCK 1, 2,
5.5, 11 Mbps with long preamble, 5 to 7 the last three with short preamble,
8 to 15 OFDM (the RATE bits of the SIGNAL field: 48, 24, 12, 6, 54, 36, 18,
9 Mbps), 0x10 to 0x19 MCS 0 to 9 with the long guard interval and 0x1A to
0x23 MCS 0 to 9 with the short one. HT uses MCS 0 to 7; MCS 8 and 9 are for
802.11ax. The response rate (`mac_tx_get_rts_rate`) is the highest mandatory
rate of the same modulation not above the frame rate: 1 Mbps for 1 Mbps,
2 Mbps for the other DSSS/CCK rates (short preamble kept), 6, 12 or 24 Mbps
for OFDM, and for MCS 0, MCS 1 and 2, MCS 3 to 9, either guard interval.

For one HT frame, 20 MHz, without A-MPDU, the packet engine writes the
`+1488`, `+1494`, `+14AC`, `+14B0`, `+14B8`, `+14BC`, `+D60` and `+D6C`
words that `hal_mac_tx_set_ppdu` writes when it is run under emulation for
the same frame. Bits 23:22 of `+14B8` and `+14BC` come from the vendor A-MPDU
state of the queue: 0 until it has set up an A-MPDU there, 1 after. The engine
writes 1, the value of every legacy frame; with it the access point
acknowledged every MCS on the board (below). `mac_tx_set_txop_q` is not called
for HT, so bit 22 of `+D6C` stays set.

With the short guard interval (codes 0x1A to 0x21) the vendor writes the same
words with three differences, as its emulation shows: bit 31 of `+1494` is
set; the rate field of `+1488` holds the code AND 31, so MCS 6 and 7 (0x20,
0x21) read 0 and 1 there; and `+14AC` takes the power entry of the long guard
interval code (code - 10). The packet engine does the same.

Protection. The vendor sends an RTS before a frame when txinfo bit 8 is set
(`lmacTxFrame`: frame over the RTS threshold, `lmacIsLongFrame`, or after
retries of a frame marked by txinfo bit 12): `hal_he_set_tx_protection` and
`mac_tx_set_txop_q` set bit 31 of `+D60`. Neither the vendor nor the engine
writes the duration of the RTS; the MAC forms it. While
`WifiMacPacketProtection` is on, the engine sets that bit for each OFDM or HT
frame or A-MPDU, writes the protection rate (DSSS or CCK) to bits 13:6 of
`+14BC` and its power bytes to bits 31:16 of `+14AC`. An RTS without a CTS
ends as completion reason 1 or 2, so an ACK after an RTS also shows the CTS.
Board result (2026-12-23, AP on channel 5 at -61 dBm): a frame at 12 Mbps
to an address no station has ended with reason 2 (CTS timeout, result
0x00BD2300) after an RTS at 1 Mbps and with reason 5 (no ACK) without it;
the AP answered the RTS at 12 Mbps and MCS 3 with the short guard interval
(2/2 each), and the shortest time to the ACK grew from 127 to 804 us and
from 117 to 793 us, the RTS at 1 Mbps and the CTS.

## A-MPDU transmission and block ack

The vendor builds an A-MPDU in `ppCalTxAMPDULength` and `ppAssembleAMPDU`
and sends it with `hal_mac_tx_set_ppdu`; `lmacEndFrameExchangeSequence`
reads the block ack with `hal_mac_tx_get_blockack` when the exchange ends
with reason 0. The MPDUs are one DMA list: the last descriptor of each MPDU
leads to the first of the next one, and only the last of all has EOF. Each
MPDU buffer starts with its own 8-byte prefix, set by `ppProcTxSecFrame`:
on-air length in bits 13:0, the low byte of the sequence number in bits
23:16, bits 31:29 clear; in the second word, the number of empty delimiters
after the MPDU in bytes 0 and 1 (`(min_subframe - roundup4(length + 4)) / 4`
when positive). The hardware adds the MPDU delimiters: the memory holds no
delimiter and no padding between MPDUs.

The subframe length (`ppCalSubFrameLength`) is the MPDU and FCS rounded up
to four bytes, plus four for the delimiter and four per empty delimiter. The
A-MPDU length is the sum, less the padding and empty delimiters of the last
MPDU; it goes to HT-SIG bits 23:8 and `+14B8` bits 15:0 in place of the MPDU
length. `ppCheckTxAMPDUlength` stops adding MPDUs at the sequence number
window of the agreement, at the peer's A-MPDU length (`rcUpdateAMPDUParam`:
8191 to 65535 bytes) and at a rate limit (`rx11NRate2AMPDULimit`: 6490, 9600,
19200, 25600, 43200, 50000, 57600, 65535 bytes for MCS 0 to 7, either guard
interval), of which an HT peer gets half (`rcSetTxAmpduLimit`).

Run under emulation for an A-MPDU (flags bits 19 and 22 set as
`ppAssembleAMPDU` leaves them), `hal_mac_tx_set_ppdu` writes the words of one
HT frame with these differences: `+D6C` bits 26:24 = 2 (block ack); HT-SIG
bit 27 (aggregation) set and the A-MPDU length; `+14B0` = n | n << 7 |
n << 14 for n MPDUs; `+14B8` with the A-MPDU length; `+D60` with the smallest
subframe three times. A block ack request (20 bytes, `ppPrepareBarFrame`,
flag bit 19 only) is one frame with `+D6C` bits 26:24 = 2.

The originator side has no agreement registers: `ht_recv_action_ba_addba_response`
only enables the TID in software. The MAC answers no frame of it; it waits
for the block ack, then reports the starting sequence number and bitmap in
`+14DC`, `+14D8` and `+14D4`. MPDUs missing from the bitmap are sent again
(`ppResortTxAMPDU`); after the retry limit the vendor sends a block ack
request (`lmacEndRetryAMPDUFail`, `ppFillAMPDUBar`): control 4 (compressed
bitmap) with the TID in bits 15:12, starting sequence number in bits 15:4.

The packet engine follows this with up to eight MPDUs, no longer than the
vendor sends at the rate (half of `rx11NRate2AMPDULimit`, about 4 ms), the
station frame layer with the agreement it asks the AP for (TID 0). On
2026-12-23 the station had block acks for A-MPDUs of three MPDUs from MCS 1
to MCS 6 with the short guard interval. On 2026-12-24 A-MPDUs went with up to
six MPDUs; 12 were over 8000 bytes, at MCS 5 with the short guard interval,
and 11 of them were acknowledged in full.

## Block ack agreements, received frames

The MAC answers the A-MPDUs and block ack requests of an agreement with a
block ack. Entry n of 8 (0 to 3 for the station interface,
`ampdu_alloc_rx_ba_index`) is at the offsets below minus 40 * n.
`hal_agreement_add_rx_ba` writes, in this order:

| Offset | Value |
| --- | --- |
| `+298` | Transmitter address, bytes 0 to 3 |
| `+294` | Transmitter address bytes 4 and 5 in bits 15:0, interface in bits 17:16, window in bits 24:18 |
| `+2A0` | Starting sequence number in bits 11:0 (other bits kept) |
| `+290` | Bit 31 cleared |
| `+2A8`, `+2B0` | Zero |
| `+2B4` | Bit n set (one register for all entries) |
| `+290` | TID in bits 15:12, `0xC0000005` |

`ht_recv_action_ba_addba_request` gives every agreement the window 64,
whatever buffer size it answered, and the starting sequence number of the
request. `hal_agreement_del_rx_ba` clears bit 31 of `+290`, writes zero to
`+2A8` and `+2B0`, sets bit 31 again, then writes zero to `+290`.

`wDev_IndicateAmpdu` reads several MPDUs, each after an 8-byte length word,
from one receive buffer, but no object of the C6 library calls it: its
receive path (`wDev_ProcessRxSucData`, `wDev_IndicateFrame`) takes one MPDU
per buffer chain, as for other frames. The station receives the MPDUs of an
A-MPDU the same way; this has not been seen on the board yet. Putting them
back in order is done in software (`ieee80211_ampdu_reorder` in the vendor
library, the station frame layer here).

The MAC sends a frame once per submission. The vendor library sends a frame
without ACK again in software: `lmacProcessAckTimeout`, then
`lmacProcessShortRetryFail` or `lmacProcessLongRetryFail`, then
`lmacRetryTxFrame`, which takes the rate of the next attempt from
`rcGetRate` and submits the frame again (`lmacTxFrame`), up to the limit of
`rcReachRetryLimit`. The retry sets the Retry bit in the frame control field
and keeps the frame. The packet engine reports a failed transfer as a nonzero
completion reason or as the collision or lifetime outcome.

`lmacProcessTxComplete` reads the completion reason in bits 15:12 of `+14E8`:

| Reason | Vendor handler | Vendor action |
| --- | --- | --- |
| 0 | `lmacProcessTxSuccess` | Done |
| 1 | `lmacProcessTxRtsError` | RTS failed (RTS is not used here) |
| 2 | `lmacProcessCtsTimeout` | Same |
| 4 | `lmacProcessTxError`, code in bits 7:0 | 0: CTS timeout; 1, 3, 4, 5: collision, sent again; 192: key not found, not sent again; others: ACK timeout |
| 5 | `lmacProcessAckTimeout` | No ACK, sent again |

Other reasons stop the vendor library with an error message.

The final `+D6C` value uses `0x00200000` for a legacy frame:
`mac_tx_set_txop_q` clears bit 22 again for ordinary frames. An HT frame uses
`0x00600000`. ACK policy is 0 for broadcast and 1 for unicast.

A lifetime expiry or a collision ends only that frame. An expired frame is
withdrawn the way `lmacDisableTransmit` does it: force CCA at `+C5C[31:30]`
for 16 us, sample and clear the queue-valid bit 30 of `+D6C`, restore CCA. A
frame that already has medium access keeps its buffer until its normal
completion. The engine reports `WIFI_MAC_TX_LIFETIME` (`8000F001`) or
`WIFI_MAC_TX_COLLISION` (`8000F002`) and keeps RX and the keys. It does not
reset the MAC and does not send the frame again.

The station sends a failed frame again (`wifi_sta_frame_esp32c6.cpp`), as the
vendor does: the same frame with the Retry bit, the same sequence number and
the same CCMP packet number, up to seven transmissions in all, the 802.11 short
retry limit. It does not send it again after a lifetime expiry or a key not
found. If the pairwise key changes between two transmissions, the frame takes
a packet number of the new key: a packet number of the old key is never used
with the new key.

The vendor library draws the backoff of each transmission in software
(`lmacTxFrame`: `hal_random` masked by the contention window, `2^n - 1`) and
writes it to `+D68`; each retry raises `n` up to its maximum. `lmacSetAcParam`
keeps AIFSN, ECWmin and ECWmax of each access category as given, and
`hal_mac_tx_config_edca` writes that AIFSN to `+D68` bits 27:24 (2 for DCF).
The station does the same: AIFSN and a window of `2^ECWmin - 1` slots for the
first transmission of a frame, doubled for each one after it, up to
`2^ECWmax - 1`, from the AP's WMM parameters (AC_BE for data, AC_VO for
management), or AIFSN 2 and 15 to 1023 slots without WMM. The packet test and
scan probe requests use AIFSN 2 and a fixed 7 slots.
The rate and the duration field are set for each transmission
(`docs/networking.md`, supported station profile).

## Hardware CCMP

| Register | Use |
| --- | --- |
| `0x600A4800` | Interface 0 cipher control: `0x00030103` for CCMP (`hal_crypto_enable`); bit 17 enables protected management RX |
| `0x600A4810` | Clear mask `0x003FFFC0` when enabling CCMP (`hal_crypto_enable`) |
| `0x600A4814` | Key-valid bitmap, written after the entry has been read back |
| `0x600A5800 + 40 * slot` | Key entry (`hal_crypto_set_key_entry`): BSSID, second word below, 16-byte key, rest zero |
| `0x600A5488` (`+1488`) | TX key selector in bits 24:17: slot, and interface in the two upper bits. PTK slot 4 on interface 0 is `4 << 17` |

Second word of a key entry: low half the last two BSSID bytes, upper half:

| Bits | Field |
| --- | --- |
| 31:30 | Key ID |
| 27 | Set when the key ID is not 3 |
| 25:24 | Interface |
| 23:21 | Entry type: 3 pairwise, 6 group, 7 only for WEP keys |
| 20:18 | Cipher, 3 for CCMP |

The station uses slots 0..3 for the group keys, by key ID, and slot 4 for the
pairwise key. For interface 0 and CCMP the upper halves are `08CC`, `48CC`,
`88CC`, `C0CC` and `086C`. These are the values the reference
`hal_crypto_set_key_entry` produces when it is executed. With entry type 7 on
the pairwise entry the board associated and received group frames, but no
frame protected by the pairwise key passed in either direction.

Receive: the MAC decrypts the frame, leaves the 8-byte CCMP header in DMA and
removes the 8-byte MIC, while the metadata length still counts the MIC. The
parser subtracts it. A protected frame is used only when the interface match
bit is set, the RX state and end state are zero, CCMP is enabled and the key
slot is valid. The station checks the packet number from the retained header,
per TID.

Transmit: the station writes the CCMP header with the next packet number when
the frame is given to the MAC, not when it is queued, so a key change never
reuses a number. The buffer reserves 8 bytes for the MIC and 4 for the FCS.

Key changes: the MAC owner waits for the current transmission, stops RX,
writes the entry, reads it back and then sets its valid bit. Completed RX
descriptors are dropped at that point so that frames of the old key cannot
advance the new key's replay state. Installing the same key again keeps its
packet numbers and does not touch the entry. Disconnect, close, channel
initialization and a MAC failure clear the entries. BIP for group management
frames is computed in software.

## Confirmed on the board

ESP32-C6-DevKitC-1-N8.

- `WifiMacPacketTest`: beacon reception, RX list exhaustion and recovery,
  broadcast transmission, directed transmission with ACK, probe response.
- `WifiStationDemo`, 2026-12-21: scan, association, WPA2-Personal 4-way
  handshake with the IOsonata key exchange, CCMP in both directions with the
  MAC (62 of 62 protected frames delivered, no drop), DHCP.
- `WifiMacPacketTest` rate sweep, 2026-12-21, access point on channel 5 at
  -56 to -60 dBm: two directed probe requests per rate, both acknowledged at
  1, 2, 5.5 and 11 Mbps with the long and the short preamble and at 6, 9, 12,
  18 and 24 Mbps; one at 36 and 54 Mbps, none at 48 Mbps (14 of 15 rates).
  The rate field of `+1488`, the response rate of `+14BC`, the power word
  `+14AC` and the durations work at every rate. Two requests per rate do not
  tell whether 36, 48 and 54 Mbps failed on the radio link or otherwise.
- `WifiMacPacketTest` rate sweep with HT, 2026-12-21, the same access point on
  channel 5 at -53 dBm: ACK at all 23 rates. Two of two at MCS 0 to 6, one at
  MCS 7; one of two also at 11 Mbps short preamble, 48 and 54 Mbps. HT
  format and rate in `+1488`, HT-SIG in `+1494`, `+14B0`, `+14B8` and `+14BC`
  with 1 in bits 23:22, both power bytes in `+14AC`, bit 22 of `+D6C` and the
  OFDM response rates of MCS 0 to 7 work. Final words after MCS 7:
  `+1488` `02017000`, `+14AC` `14141212`, `+14BC` `00400244`, `+D6C`
  `016150DC`.
- `WifiHttpServer`, 2026-12-22, access point on channel 11: associated with
  HT and WMM (`Wi-Fi associated: AID=20 HT 20 MHz, WMM`), key exchange and
  DHCP over QoS data, CCMP of QoS data by the MAC in both directions.
  `ping -c 100 -s 1400`: 100 of 100 replies, 5.1 to 16.2 ms, average
  10.0 ms (5.3 to 23.1 ms, average 10.8 ms, with 802.11b/g rates). The
  console does not show the rate of received frames, so the ping does not
  tell at which rate the access point sent.
- The same, 2026-12-22, after received frames that fit in one DMA buffer
  were read in place and transmit stopped zeroing the whole DMA buffer:
  page and LED button work, `ping -c 100 -s 1400` 100 of 100, 5.4 to
  21.6 ms, average 10.7 ms.
- The same, 2026-12-22, with the access point's WMM channel access: HT and
  WMM association, DHCP; `ping -c 100 -s 1400` 100 of 100, 5.1 to 101 ms
  (one reply at 101 ms, the others at most 25 ms), average 11.1 ms;
  `ping -i 0.01 -c 1000 -s 1400` (100 per second) 1000 of 1000, 4.4 to
  22.5 ms, average 6.3 ms, median 5.7 ms. At this rate a frame arrives every
  10 ms and the board answers within about 1 ms, so the receive buffers
  hold one or two frames, not eight.
- The same, 2026-12-22, `ping -l 8 -i 0.01 -c 1000 -s 1400` (8 requests at
  once, then 100 per second). Before 48c3d80c, with 3 places for data frames
  in the transmit queue: 992 of 1000, the first 3 of the 8 answered and seq 3
  to 7 lost, and seq 634, 638 and 639 lost while replies took 27 to 62 ms.
  With the transmit queue on a CFIFO of 8 frames (48c3d80c), clean build:
  1000 of 1000, 4.3 to 32.8 ms, average 6.8 ms; the replies to the first 8
  come 18 to 33 ms after the requests, about 2 ms apart. One run of the same
  change right after flashing lost seq 0 to 5 and nothing after them. lwIP
  keeps only the newest outgoing packet per address while it waits for the
  ARP reply (`ARP_QUEUEING` 0), which gives that pattern when the next hop
  is not yet resolved; it was not seen again.
- `WifiHttpServer`, 2026-12-21: DHCP, page and status in a browser, ping with
  small and 1400-byte payloads. With the transmit rate following the ACKs and
  the backoff drawn from the contention window, `ping -c 100 -s 1400`: 100 of
  100 replies, 5.3 to 23.1 ms, average 10.8 ms, against 16.0 to 31.8 ms,
  average 21.8 ms, when every frame went at 1 Mbps.
- `WifiStationDemo`, 2026-12-21, scan list keeping the strongest: 24 access
  points on channels 1 to 11, the access point on channel 11 among them;
  connected to it from the list and got its address.
- Not yet run: disconnect and reconnect, key renewal, management frame
  protection, PSK-SHA256, a second access point.
