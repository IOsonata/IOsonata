# ESP32-C61 Wi-Fi MAC register notes

How the C61 differs from the C6 for what
`RISCV/Espressif/src/wifi_mac_packet_esp32c6.cpp` uses. The C61 and C5 values
are in `ESP32C61/lib/include/wifi_mac_reg_esp32c61.h`, the C6 ones in
`ESP32C6/lib/include/wifi_mac_reg_esp32c6.h`. Everything not listed
here is as in the [C6 register notes](../../../ESP32C6/exemples/WifiMacPacketTest/register-notes.md).
None of this has been confirmed on a C61 board yet.

ESP-IDF v5.5.1 `soc_caps.h` gives `SOC_WIFI_MAC_VERSION_NUM` 2 for the C6 and
3 for the C61 and the C5. The C61 values below were found by comparing the C6
and C61 vendor libraries function by function, and by running the vendor
functions of both chips on an RV32 emulator and comparing the register writes
(after the address changes, the C6 run reproduces the C6 engine setting
tables entry for entry).

## References

| File | Revision | Use |
| --- | --- | --- |
| `esp32c61/libpp.a`, SHA-256 `a9af2a89ddce0675de2c0158ebce990f7d2fbb48717be6061d180d85eae5fdbd` | [esp32-wifi-lib `c1f74dcf`](https://github.com/espressif/esp32-wifi-lib/tree/c1f74dcf9151ae21b7a3850b90952796a2806358/esp32c61) | Read as a reference for register use. Not linked. |
| `esp32c61/libnet80211.a`, SHA-256 `6de533fdc55db85c44887a1563ee19630f70825ad8535e13f5c6bdc1cbeecc89` | Same revision | Read as a reference. Not linked. |
| `esp32c61/libphy.a`, SHA-256 `846ad6473d313978413ea0707274ca055fbdad4921937c0b6e7a9bcb76575d46` | [esp-phy-lib `45ce2703`](https://github.com/espressif/esp-phy-lib/tree/45ce2703403784b4c3983a52e453988d61eb0e9d) | Linked. Installed by `Installer/install_esp32_ble.py --target esp32c61`. |
| ESP-IDF v5.5.1 | [`fcae3288`](https://github.com/espressif/esp-idf/tree/fcae32885b0296b32044cb99ecbdc50d98dddb83) | `modem_syscon_ll.h`, `esp_wifi_he_types.h`, `wdev_reg.h`, `reg_base.h`. |

The C61 PHY library has no `chip_v7_set_chan`. `phy_chip_set_chan(uint16_t,
uint8_t)` takes its place, with the same callers. `phy_wifi_enable_set`,
`phy_get_max_pwr` and `phy_disable_low_rate` are in the C61 library.

## Clocks, reset and memory

- Modem syscon is at `0x600A9C00` (C6 `0x600A9800`); the low-power modem
  control at `0x600AF000` is unchanged, with the WIFIPWR bits of the C6.
- Wi-Fi clocks in syscon `clk_conf1`: `0x3FB` (C6 `0x7FF`). Bit 2 (baseband
  44 MHz) and bit 10 (APB) belong to the radio front end, which holds them for
  Bluetooth too. The Wi-Fi MAC reset is bit 9 of `modem_rst_conf` (C6 bit 10).
- The MAC reaches SRAM `[0x40808000, 0x40850000)` (C6 `[0x40810000,
  0x40880000)`). The C61 images keep all RAM below `0x4083C000`.
- The bit the engine clears to stay awake is bit 27 of `0x600AD830` (C6
  `0x600AD030`).

## Moved registers (MAC base `0x600A4000` on both)

| Use | C6 | C61 |
| --- | --- | --- |
| Frame filters (6 entries) | `0x120`, `0x13C`, `0x158` | `0x124`, `0x140`, `0x15C` |
| Filter enables | `0x11C` | `0x120` |
| Setup block `0x0F8..0x114` | | +4 |
| ACK rates | `0x440`, `0x444`, `0x44C`, `0x450` | `0x44C`, `0x450`, `0x458`, `0x45C` |
| TX slot 0: PLCP, priority | `0x1488`, `0x1490` | `0x14B0`, `0x14B8` |
| TX slot 0: HT-SIG, power, A-MPDU count, length, response rate, duration | `0x1494`, `0x14AC`, `0x14B0`, `0x14B8`, `0x14BC`, `0x14C0` | `0x14C0`, `0x14D8`, `0x14DC`, `0x14E4`, `0x14E8`, `0x14EC` |
| TX slot 0: block ack high, low, sequence; result | `0x14D4`, `0x14D8`, `0x14DC`; `0x14E8` | `0x1500`, `0x1504`, `0x1508`; `0x1514` |
| TX slot stride (slots descend) | 116 | 120 |
| RX block ack entry 0: config, peer high, peer low, SSN, clears | `0x290`, `0x294`, `0x298`, `0x2A0`, `0x2A8`, `0x2B0` | `0x274`, `0x278`, `0x27C`, `0x284`, `0x28C`, `0x294` |
| RX block ack used mask | `0x2B4` | `0x298` |
| RX block ack entry stride (entries descend) | 40 | 36 |
| Slot setup register | `0x2CC` | `0x2B0` |
| Other setup registers | `0x10C`, `0x470`, `0x474`, `0x2D4`, `0xDF8` | `0x110`, `0x47C`, `0x480`, `0x2B8`, `0xE00` |
| RX counters from `0x354` on | | +12 |

Unchanged: RX DMA `0x080..0x08C`, interrupts `0xC40..0xC4C`, crypto control
and key valid `0x800..0x814`, key table `0x1800` (stride 40, same entry
format), block control and TX status `0xCA8..0xCB8`, TX queue `0xD6C`, EDCA
`0xD68`, `0xD60`, ready `0xDDC`.

## Values that differ

- Block busy mask in `0xCA8`: `0xE000` (C6 `0x6000`).
- RX block ack config: `0xC0000001 | TID << 12` (C6 `0xC0000005`). The delete
  sequence is the same.
- MAC delays (`hal_he_set_mac_delay`): `0xC58` bits 20:10 `0x3B9` and bits
  9:0 `0xF5` (C6 `0x48D`, `0xA0`); `0xC54` bits 30:21 `0xFA` (C6 `0xA0`).
- `0xC1C` bits 11:0 `0x0F` (C6 `0x11`). `0x048`: the same 0x3C, one bit higher
  (mask `0x1F8`). `0xC2C` bit 12 set.
- Beamforming report rates: `0x464 = 0x00804020`, three fields (C6 `0x458`,
  four fields).
- C61 only: `0xC78` bit 25 set, `0x404 = 0x80808080`, `0x10C` bit 0 cleared,
  `0xC7C` bit 18 cleared. The C6 `0x438` writes, the interface 1 entries
  (`0x0E0`, `0x02C`, `0x034`) and the baseband write to `0x600A7128` have no
  C61 counterpart.
- `0xDE0`: bits 31:20 set to `0x016`. `0xDD8` also gets bit 4.
- TX power init writes 10 entries (C6 12).
- TX words for legacy rates and HT MCS 0 to 7 (one frame): the same as the C6
  after the address changes. Not traced on the C61: A-MPDU, block ack
  request and protection; the engine writes the C6 values there.

## Receive metadata

56 bytes (C6 84), then the 8-byte trailer: `sig_len` at +0, RX state at +4.
RSSI at byte 0, match at byte 3 bits 7:4 and end state at byte 8 are
unchanged. The vendor C61 `get_sublen_offset` puts HE-SIG-B data first when
byte 43 bit 7 is set: (byte 43 bits 6:0, plus one when byte 42 bits 7:5 are
not zero), rounded up to 4. It counts the channel estimate (length at bytes
38/39, C6 33/34) only when CSI capture is on (bit 23 of `0x098`, vendor
`hal_mac_set_csi`); the C61 engine keeps that bit clear and the parser counts
no channel estimate.
