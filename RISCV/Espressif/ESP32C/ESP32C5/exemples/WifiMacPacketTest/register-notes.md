# ESP32-C5 Wi-Fi MAC register notes

The C5 Wi-Fi MAC is version 3, as the C61 (ESP-IDF v5.5.1 `soc_caps.h`). What
`RISCV/Espressif/src/wifi_mac_packet_esp32c6.cpp` uses is as in the
[C61 register notes](../../../ESP32C61/exemples/WifiMacPacketTest/register-notes.md),
except for what is listed here; both chips take
`ESP32C61/lib/include/wifi_mac_reg_esp32c61.h`, where `MAC_C61_C5` selects
these C5 values. Only the 2.4 GHz band is used. None of this
has been confirmed on a C5 board yet.

The C5 values were found as for the C61: comparing the C61 and C5 vendor
libraries function by function, and running the vendor functions of both
chips on an RV32 emulator. The vendor C5 `hal_init` makes the same register
writes as the C61 one except for the MAC delays and the beamforming setup
(below). The TX words of
`hal_mac_tx_set_ppdu` for legacy rates and HT MCS 0 to 7 are the same as on
the C61. The block ack agreement, crypto, RX DMA, receive metadata
(`get_sublen_offset`, `wdev_csi_len_align`) and MAC stop functions are the
same code. The other differences are offsets of software structures.

## References

| File | Revision | Use |
| --- | --- | --- |
| `esp32c5/libpp.a`, SHA-256 `3d8afcfa732a70fe5777abfabdbe25b910e7a28e6af949ec6e019262ba091f4a` | [esp32-wifi-lib `c1f74dcf`](https://github.com/espressif/esp32-wifi-lib/tree/c1f74dcf9151ae21b7a3850b90952796a2806358/esp32c5) | Read as a reference for register use. Not linked. |
| `esp32c5/libnet80211.a`, SHA-256 `29fd4528054de19324ae6711f00ca144385237fbd039b44a3da737c35e3f15b1` | Same revision | Read as a reference. Not linked. |
| `esp32c5/libphy.a`, SHA-256 `ff2f14dcd234050f39d0553f59486615b5aa7c3762d0ba96fa0bebe82a5959bf` | [esp-phy-lib `45ce2703`](https://github.com/espressif/esp-phy-lib/tree/45ce2703403784b4c3983a52e453988d61eb0e9d) | Linked. Installed by `Installer/install_esp32_ble.py --target esp32c5`. |
| ESP-IDF v5.5.1 | [`fcae3288`](https://github.com/espressif/esp-idf/tree/fcae32885b0296b32044cb99ecbdc50d98dddb83) | `modem_syscon_struct.h`, `modem_lpcon_reg.h`, `reg_base.h`, `esp_hw_support/port/esp32c5/systimer.c`. |

The C5 PHY library has `phy_chip_set_chan` (channel number, second argument
zero for 20 MHz), as the C61, and `phy_wifi_enable_set`, `phy_disable_low_rate` and
`phy_get_max_pwr`.

## Differences from the C61

- MAC delays (`hal_he_set_mac_delay`): `0xC58` bits 20:10 `0x3C0` and bits
  9:0 `0x100`, `0xC54` bits 30:21 `0x101` (C61 `0x3B9`, `0xF5`, `0xFA`). On
  both chips the vendor adds a random 0 to 10 to the last two; the engine adds
  zero.
- `hal_init_bf`: `0xC78` bit 26 set and bits 28:27 cleared; `0xDE0` bits
  31:20 `0x690` (C61 `0x016`).
- TX power: `phy_get_max_pwr` fills three bytes per rate (two on the C6 and
  C61). The trigger based table (`0x430..0x438`) and the HT response entries
  (`0x420..0x42C`) take the third byte (`hal_get_tx_pwr` with its second
  argument set). The TX words of the frames the engine sends take the first
  two, as on the C61.
- MAC SRAM window `[0x40808000, 0x40860000)` (C61 `0x40850000`).
- Crystal: 40 or 48 MHz. The engine accepts both. The library default
  descriptor takes the one the chip detected (`PCR_SYSCLK_CONF` bits 30:24);
  the PHY refuses a board crystal that differs from it.
- The C5 MAC interrupt has an RX EVM event the vendor clears. The engine does
  not enable it.

Unchanged from the C61: modem syscon at `0x600A9C00` (Wi-Fi clocks `0x3FB`,
Wi-Fi MAC reset bit 9), low-power modem control at `0x600AF000`, systimer at
16 MHz with either crystal, the random number generator at `0x600B2828`.

## Check of the engine against the vendor

Run in the packet model, the engine channel setup leaves the registers that
the vendor `hal_init` also writes with the vendor values, from registers
reset to zero and to all ones, except for the registers the engine sets
differently on the board-tested C6 too (RX DMA, interrupt enable, ready,
sniffer, stay-awake bit, power tables written later) and the CSI capture
enable it clears.
