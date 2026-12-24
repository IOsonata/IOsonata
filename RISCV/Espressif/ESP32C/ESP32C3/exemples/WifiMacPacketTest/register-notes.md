# ESP32-C3 Wi-Fi MAC register notes

The C3 Wi-Fi MAC, at `0x60033000`, is of an older generation than the C6 one:
it has no HE, no TX power words and no MPDU count register. The packet engine
(`RISCV/Espressif/src/wifi_mac_packet_esp32c6.cpp`) keeps the logic it has
on the C6 and takes the C3 offsets, values and setup table from
`ESP32C3/lib/include/wifi_mac_reg_esp32c3.h`. Where the C3 MAC needs other
steps (TX words, BSSID and own address, block ack window), the engine has a
C3 branch selected by the macros of that header. None of this has been
confirmed on a C3 board yet.

The C3 values were found by comparing the C3 and C6 vendor libraries function
by function and by running the vendor functions of both chips on an RV32
emulator, with the MAC registers starting at zero and at all ones.

## References

| File | Revision | Use |
| --- | --- | --- |
| `esp32c3/libpp.a`, SHA-256 `4d32ce5fb744c6222577d7f177968e0906ebe1a15f8fc0ef00883fa9a694dd4a` | [esp32-wifi-lib `c1f74dcf`](https://github.com/espressif/esp32-wifi-lib/tree/c1f74dcf9151ae21b7a3850b90952796a2806358/esp32c3) | Read as a reference for register use. Not linked. |
| `esp32c3/libnet80211.a`, SHA-256 `de6a4ff093f56d87665acf10256fe184de2dc0b57f73dd0c9e46604b3046c199` | Same revision | Read as a reference. Not linked. |
| `esp32c3/libphy.a`, SHA-256 `e075b99c443920d13ed552d2e31bac76e98dc9ac21e038da313573363894c937` | [esp-phy-lib `45ce2703`](https://github.com/espressif/esp-phy-lib/tree/45ce2703403784b4c3983a52e453988d61eb0e9d) | Linked, as for Bluetooth LE. Installed by `Installer/install_esp32_ble.py --target esp32c3`. |
| ESP-IDF v5.5.1 | [`fcae3288`](https://github.com/espressif/esp-idf/tree/fcae32885b0296b32044cb99ecbdc50d98dddb83) | esp32c3 `system_reg.h`, `rtc_cntl_reg.h`, `clk_gate_ll.h`. |

The C3 PHY library has `chip_v7_set_chan`, `phy_wifi_enable_set` and
`phy_disable_low_rate`, as the C6, and no `phy_get_max_pwr`.

## Same as the C6

- Key table entries of 40 bytes with the C6 layout (at `+1400`, `+1800` on
  the C6), key valid bits in `+814`, crypto control `+800` and the CCMP
  enable value.
- Interrupt bits: TX 7, collision 8, lifetime 19, received frame 14. The C3
  also takes bit 24 as a received frame (`wDev_ProcessFiq`); the engine
  enables and clears both.
- Block busy mask `0x6000` and stop mask `0x00FF1000`, receive filters at
  `+120`, `+13C`, `+158` and `+11C`, RX enable bit 31 and reload bit 0.
- DMA descriptor layout (owner, EOF, size, length, buffer, next), with
  the 20 low address bits in the queue word and the list registers.
- Descriptor bits 19:0, bit 21 and the response field (bits 26:24) of the
  queue word.

## Differences from the C6

| Use | C6 | C3 |
| --- | --- | --- |
| RX setup, control, list base, next, last | `+07C`, `+080`, `+084`, `+088`, `+08C` | `+080`, `+084`, `+088`, `+08C`, `+090` |
| Receive policy | `+098` | `+09C`, CSI capture enable bit 23 |
| Interrupt enable, raw, status, clear | `+C40` to `+C4C` | `+C34` to `+C40` |
| Second interrupt enable | `+C30` | `+C24` |
| CCA control | `+C5C` | `+C50` |
| DMA address high bits | `+C70` | `+C64` (`0x3FC`) |
| Block control | `+CA8` | `+CA0` |
| TX error clear, errors | `+CAC`, `+CB0` | `+CA4`, `+CA8`: collision bits 10:0, lifetime bits 23:16; the clear writes the queue bits into both fields |
| TX done clear, done | `+CB4`, `+CB8` | `+CAC`, `+CB0` |
| Queue 0 EDCA, queue word | `+D68`, `+D6C` | `+D04`, `+D08` (queue n 8 bytes lower) |
| Ready | `+DDC` | `+D14` |
| RTS before the frame | `+D60` bit 31 | Queue word bit 27 (no HT bit 22 in it) |
| TX slot of queue 0 | PLCP `+1488` ... result `+14E8`, stride 116 | PLCP `+12F8`, priority `+12FC`, HT-SIG `+1300`, length `+1310`, RTS `+1314`, duration `+1318`, result `+1320`, stride 76 |
| Block ack read back | `+14DC`, `+14D8`, `+14D4` | `+1334` (SSN bits 11:0), `+1328`, `+1324` |
| Receive block ack agreements | `+290` ..., stride 40, window with the peer address, used bitmap `+2B4` | `+274` ..., stride 36, window in bits 19:13 of the SSN word, no used bitmap |
| Own address | `+05C`, `+060`, enable `+060` bit 16 | `+040`, `+044`, mask `+060`, `+064`, enable `+064` bit 16 |
| BSSID enable | `+004` bit 31 | `+024` bit 16, mask `+020` and `+024` bits 15:0 |
| Sniffer | `+0E4` on `0x20000`, off `0x38F` | `+0E4` on: set bit 15 and bits 7:5, clear bits 3:0 |
| Queue policy bits of policy 2 | `0x410` | `0x110` |
| Antenna, RX PTI | `+2CC`, `+2FC` | `+2A8`, `+2AC` |
| Coexistence PTI, default PTI | `+DD8` | `0x60035084` bit 1, `0x60035094` bits 11:8 |
| RTC conversion | `0x600AD030` bit 27 | `0x60035024` bit 25 |
| MAC SRAM window | `[0x40810000, 0x40880000)` | `[0x3FC80000, 0x3FCE0000)` |

`hal_init` also writes `+418`, `+40C` (`0x19191919`) and sets `0x19` in
`+840`; the engine table does the same.

## Receive metadata

44 bytes (ESP-IDF `wifi_pkt_rx_ctrl_t` of the C3), then the CSI data, whose
length is bits 17:8 of the word at 28 rounded up to four bytes
(`wdev_csi_len_align`; the engine keeps CSI capture off), then a four-byte
trailer: frame length in bits 11:0, RX state in byte 3
(`wDev_ProcessRxSucData`). The frame follows. RSSI is byte 0, the interface
match bits 29:28 of word 0 and the end state byte 8, as on the C6. The DMA
descriptor size and length fields are 12 bits (`wDev_AppendRxBlocks`), the
length in bits 23:12.

## Transmit words

From `hal_mac_tx_set_ppdu` and the functions it calls:

- PLCP (`+12F8`): length bits 11:0 (for HT too), rate code bits 16:12, key
  selector bits 24:17, HT bit 25. HT rate codes are `0x10` to `0x17` with the
  long guard interval and `0x18` to `0x1F` with the short one.
- HT-SIG (`+1300`), HT only: MCS, length bits 23:8, bits 26:24 set,
  aggregation bit 27, short guard interval bit 31.
- Length (`+1310`), every frame: rate code bits 2:0 in bits 30:28, 1 in bits
  23:22, length bits 18:0 (A-MPDU: the whole length).
- RTS (`+1314`): rate of the RTS field in bits 13:6: a DSSS or CCK rate
  itself, 6 Mbit/s for OFDM and for MCS 0 to 2, 24 Mbit/s for MCS 3 to 7
  (`mac_tx_set_plcp1`; the C3 has no `mac_tx_get_rts_rate`). Under
  protection the engine puts the protection rate there, as on the C6.
- Queue word (`+D08`): descriptor bits 19:0, bit 21, response bits 26:24,
  RTS bit 27; start with bits 31:30.
- Priority (`+12FC`) `0x00011110` and EDCA PTI 1, as `mac_tx_set_pti` with
  priority 1.
- No power word, no MPDU count and no smallest A-MPDU subframe register; the
  DMA header of an A-MPDU subframe has no sequence byte
  (`ppProcTxSecFrame`).

## Clocks, reset and random numbers

The C3 Wi-Fi MAC has no clock of its own: it runs on the clocks shared with
Bluetooth (`SYSTEM_WIFI_CLK_WIFI_BT_COMMON_M`, `0x78078F` in SYSCON
`WIFI_CLK_EN`). The radio domain power and isolation are in RTC_CNTL
`DIG_PWC` and `DIG_ISO`. `system_esp32_system.c` counts the radio users
(Bluetooth, Wi-Fi MAC, Wi-Fi PHY): the first saves these fields and the last
restores them. When Bluetooth stops while Wi-Fi runs, only the Bluetooth
clocks go back. The Wi-Fi MAC reset is SYSCON `WIFI_RST_EN` bit 2. The MAC
interrupt is source 0. The random number generator is read through SYSCON,
with its clock in bit 15 of `WIFI_CLK_EN`; the slow clock period is in
RTC_CNTL `STORE1`.

## Check of the engine against the vendor

- Run in the packet model, the engine channel setup leaves the registers the
  vendor `hal_init` also writes at the vendor values, from registers at zero
  and at all ones, except for those the engine sets differently on the
  board-tested C6 too (RX DMA, interrupt enable, ready, sniffer, own address,
  RTC conversion off, default PTI 1) and the CSI capture enable it clears.
- For every rate, two lengths, with and without ack and with raw protected
  frames, the engine `WifiMacPacketTx` writes the PLCP, HT-SIG, length, RTS
  and queue words that the vendor `hal_mac_tx_set_ppdu` writes for the same
  frame, from registers at zero and at all ones (496 cases). For A-MPDUs of
  MCS 0 to 7 with either guard interval, with txinfo bits 22 and 19, the words
  are those of the vendor too (64 cases).
- The block ack agreement and BSSID writes were compared with the vendor
  `hal_agreement_add_rx_ba` and `hal_mac_set_bssid` by reading their code.
