# C6 packet-engine implementation references

The initial packet implementation uses hardware operations checked in Espressif's
C6 `libpp.a` at
[`c1f74dcf9151ae21b7a3850b90952796a2806358`](https://github.com/espressif/esp32-wifi-lib/tree/c1f74dcf9151ae21b7a3850b90952796a2806358/esp32c6),
SHA-256 `bab079bb63fa65e3b54e95ad4dce608daca0d55cc198fc7ef95716847687ab02`.
The archive is a reference only; it is absent from the linked test image. The
public C6 TRM and ROM symbol maps do not specify the complete Wi-Fi packet engine.
These observations must therefore be confirmed by the independent board test.

Retained C6 `libphy.a`: Espressif `esp-phy-lib` commit
[`45ce2703403784b4c3983a52e453988d61eb0e9d`](https://github.com/espressif/esp-phy-lib/tree/45ce2703403784b4c3983a52e453988d61eb0e9d),
SHA-256 `69d43dbc33da2b72abd7c251c0b61e7f1ace000884a448e0b8790704cad368b7`.
The existing IOsonata shared PHY performs calibration and RF release. Additional
retained PHY calls are `phy_wifi_enable_set(uint8_t)`,
`chip_v7_set_chan(uint16_t, uint8_t)`, `phy_get_max_pwr(uint8_t, int8_t[2])` and
`phy_disable_low_rate()`. The second channel argument is zero for 20 MHz.
The standard legacy rates remain enabled; the last call disables the separate
vendor low-rate mode.

## Initialization map

All offsets in this document are relative to `0x600A4000` unless stated otherwise.
Settings are grouped by hardware responsibility in the source, with mask/value
tables for common controls. Physical-chip timing is used; emulator-specific
branches are not used to select register values.

| Local operation | Pinned reference functions | Relevant state |
| --- | --- | --- |
| Ready, disable/restart | `hal_init`, MAC enable/disable helpers | `+DDC` request bit1, ready bit0; `+C00` bits7:4 stop MAC; `+080` bit31 controls RX |
| Active MAC blocks | `hal_mac_init`, `hal_mac_deinit`, `pm_get_tx_blocks_retention_mask` | Clear `+CA8` mask `0x00FF1000` when no TX blocks are retained for sleep; check readback before RX starts |
| Common timing/rates | `mac_txrx_init`, `hal_he_set_mac_delay`, `hal_he_set_bbrxhung_time` | `+C54/+C58` physical timing; `+C1C/+C20/+C24` RX watchdog; `+440/+444/+44C/+450` response rate map |
| HE-capable engine defaults | `hal_he_init`, `hal_init_bf`, `hal_init_tb_tx`, multi-BSSID/cohost helpers | Common HE/BF state, RU/UORA defaults, inactive secondary interfaces, cleared queue-memory area `+15F0..+17CC` |
| Calibrated power | `hal_init_tx_pwr`, `hal_init_tb_power`, `hal_init_imrsp_power` | Two calibrated bytes per rate from PHY; common response power tables; legacy queue0 power at `+14AC` |
| RX policy/last buffer | `hal_mac_rx_set_policy`, `mac_last_rxbuf_init`, `hal_sniffer_enable` | Management/data capture policy; no promiscuous control-frame mask; factory interface0 MAC at `+05C/+060` |
| Antenna/key defaults | `hal_attenna_init`, `hal_crypto_init` | Default antenna, no keys selected for discovery frames |
| Awake radio priorities | `hal_coex_pti_init`, `hal_set_rx_active_pti`, `hal_set_rx_ack_pti`, `hal_set_default_wifi_pti` | Wi-Fi-only priorities; no Bluetooth arbitration schedule |
| RTC update disabled | `hal_timer_update_by_rtc(0, ...)` | Clear bit27 at absolute `0x600AD030`; the test stays awake and does not use RTC conversion |

The full station initialization contains features outside this test: sleeping
station state, association/BSSID filtering, key installation, aggregates, HT/HE
transmission and coexistence scheduling. The test initializes the common engine
state needed for legacy discovery without presenting those features as complete.

### Ready ordering established by the first board runs

WifiMacProbe passed the ready request with `+C00 = 0` and `+080 = 0x80000000`,
with reset before PHY calibration and no intervening reset. The first packet
test instead stopped MAC/RX before ready and reset again after calibration; its
ready request timed out. The supplied [failure log](results/c6-packet-ready-failure-2026-12-20.txt)
does not isolate which changed operation caused the timeout. The pinned
`hal_init` also requests ready before `mac_txrx_init` disables RX.

The corrected first-channel order preserves the passing probe sequence. No
descriptor has been bound at that point. After the ready acknowledgement,
RX/MAC are stopped, PHY Wi-Fi is enabled, channel/settings are applied, and the
descriptor list is bound before RX/MAC restart. Subsequent channel changes keep
the reset that terminates old DMA, leave the reset controls untouched through
ready, then stop RX/MAC for configuration. The subsequent board run below
confirms this sequence on the first channel and repeated channel changes.

The [next board run](results/c6-packet-no-rx-2026-12-20.txt), reported after
`77da0b6`, confirms ready on every channel 1..11 and successful cleanup. It shows
no RX interrupt, descriptor completion or received frame; TX is skipped. This
log does not include SRAM policy or `+CA8`, so it does not isolate the remaining
cause. The following omissions were identified by reading the existing C6 code
and pinned reference, and are corrected for the next hardware run.

### Modem SRAM and active block setup

The C6 System Core already implements `Esp32C6ModemRamEnable(Start, Size)` and
`Esp32C6ModemRamDisable()`. The existing C6 Bluetooth controller uses these for
its static radio allocation. The packet test had only checked CPU SRAM addresses
and had never requested modem access. It now follows that existing pattern with
one 16,784-byte allocation containing all packet DMA descriptors and buffers.
The existing service accepts `[0x40810000, 0x40880000)`, manages the modem master
and HP_APM region, and refuses to repurpose another user's memory policy. The
test does not write those registers or change the service. It reads the master,
region, attributes and path state for diagnostics and restoration checks.

The pinned `wifi_hw_start` calls `ic_mac_init` after MAC reset; the pinned
channel-change path calls it after PHY channel selection. `ic_mac_init` calls
`hal_mac_init`, which clears `0x00FF0000 & retention_mask`, plus bit12, at `+CA8`.
`pm_get_tx_blocks_retention_mask` returns all ones when no sleep blocks are being
retained, giving the `0x00FF1000` mask used by this awake test. This operation was
missing. The corrected test applies it after the DMA list is bound, checks the
stop bits cleared, then performs the existing MAC/RX restart. It does not add
vendor MAC functions to the image.

SRAM policy and `+CA8` are included in fault/final snapshots. Channel changes
also print raw event, next/last descriptor, first descriptor control and block
control, so an absent interrupt can be distinguished from an untouched RX list.

## RX ownership and metadata

`wDev_Rxbuf_Init`, `wdevProcessRxSucDataAll`, `wDev_ProcessRxSucData` and
`wDev_AppendRxBlocks` establish the C6 format:

| Item | C6 format |
| --- | --- |
| Descriptor | 12 bytes: control, full buffer address, full next address |
| Capacity | Control bits13:0 |
| DMA length | Control bits27:14 |
| Submission | Bit31 set, bits30/29 clear, length initially equals capacity |
| Frame boundary | Bit30 marks EOF; completion is bounded by hardware last descriptor, not inferred solely from owner bit31 |
| RX base | `+084`, full pointer |
| RX last | `(+08C & 0xFFFFF) \| (+C70 & 0xFFF00000)` |
| RX next | `+088`, zero indicates no next descriptor |
| Reload | Set `+080` bit0 after linking the new tail; wait with a deadline |
| Frame metadata | 84 bytes, then CSI byte count from byte33 and byte34 bits1:0 |
| Trailer | Eight bytes after CSI; low14 bits of its first word give frame length; byte4 gives RX state |
| Frame bytes | At `92 + CSI`, length includes FCS |

RX metadata is parsed only after EOF and after all completed descriptor bytes
have been copied into the fixed assembly buffer. This diagnostic accepts state
zero; nonzero hardware states are counted and rejected. CRC and information-
element checks happen in the application packet parser.

The foreground is the sole descriptor-list owner. It detaches only complete
frames, validates links and guards, prepares returned descriptors, fences memory,
appends the list and requests reload. If hardware ran out at the old tail, the
reference's `RX_NEXT == 0` recovery rebinds the next full pointer. An empty active
list binds the returned head directly. Partial frames remain attached; oversize
complete frames are dropped. A fully exhausted list without any EOF fails with
an automatic descriptor dump.

The stop/channel-change path resets MAC before replacing descriptors. Clearing
RX enable alone is never treated as a DMA drain guarantee. Fault diagnostics
capture hardware state, reset MAC promptly, then print the snapshot.

## Legacy transmit queue0

`ppProcTxSecFrame` establishes an eight-byte DMA prefix and a four-byte hardware
FCS reservation. The prefix's low14 bits contain on-air length including FCS;
the prefix itself is excluded from the transmitted frame. A single TX descriptor
sets owner31/EOF30, clears bit29 and supplies the complete DMA length at bits27:14.

| Offset | Queue0 operation | Pinned reference |
| --- | --- | --- |
| `+D68` | Lifetime, initial backoff, AIFSN and PTI; use normal channel contention | `hal_mac_tx_config_timeout`, `hal_mac_tx_config_edca`, `hal_set_tx_pti` |
| `+D6C` | Low20 descriptor address; bit21; ACK policy at bits26:24; bits31:30 start queue | `mac_tx_set_plcp0`, `mac_tx_set_txop_q`, `hal_mac_txq_enable` |
| `+1488` | Legacy on-air length plus rate code0 (1 Mbps, long preamble) | `mac_tx_set_plcp1` |
| `+1490` | Wi-Fi-only priorities | `hal_set_tx_pti` |
| `+14AC` | Calibrated legacy/response power bytes | `hal_mac_tx_set_ppdu` |
| `+14BC` | Legacy length/rate control, no aggregate/TXOP chain | `mac_tx_set_len`, `mac_tx_set_txop_q` |
| `+14C0` | Duration copied to both halves; directed probe reserves 314 us for SIFS/ACK | `mac_tx_set_duration` |
| `+CB8/+CB4` | Queue completion bitmap / clear | `hal_mac_get_txq_state`, `hal_mac_clr_txq_state` |
| `+CB0/+CAC` | Queue error status / clear | Same helpers |
| `+14E8` | Completion reason at bits15:12; zero is success for this non-TB legacy case | `hal_mac_get_txq_complete`, `lmacProcessTxComplete` |

`mac_tx_set_plcp0` initially sets bit22 as well as bit21. The later
`mac_tx_set_txop_q` clears bit22 for ordinary frames; the final queue value here
therefore uses `0x00200000`, not `0x00600000`. ACK policy is zero for broadcast,
one for directed unicast. Each request uses a new sequence number. There is no
automatic software retransmission of the same descriptor.

MAC event bit14 is RX completion and bit7 is TX completion. Only these implemented
events are enabled. Queue status and descriptor registers are included in
failure/final snapshots; a finite TX deadline also detects missing IRQ delivery.
MAC IRQ masking is local to its event register, with CPU1 routed through the
existing IOsonata interrupt service. UART0 continues on CPU2. No validated
interrupt, UART, clock, timer, PHY or NVM implementation is changed.
