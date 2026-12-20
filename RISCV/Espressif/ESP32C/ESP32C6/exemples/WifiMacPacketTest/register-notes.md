# C6 packet-engine implementation references

The initial packet implementation uses hardware operations checked in Espressif's
C6 `libpp.a` at
[`c1f74dcf9151ae21b7a3850b90952796a2806358`](https://github.com/espressif/esp32-wifi-lib/tree/c1f74dcf9151ae21b7a3850b90952796a2806358/esp32c6),
SHA-256 `bab079bb63fa65e3b54e95ad4dce608daca0d55cc198fc7ef95716847687ab02`.
The archive is a reference only; it is absent from the linked test image. The
public C6 TRM and ROM symbol maps do not specify the complete Wi-Fi packet engine.
These observations require independent board evidence. The packet block now
has a passing maintainer run after `ecbc3f58`; see the
[hardware result](#hardware-packet-block-pass-after-ecbc3f58) below for its scope.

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

The first ready-order correction preserved the passing probe sequence. No
descriptor had been bound at that point. After the ready acknowledgement,
RX/MAC were stopped, PHY Wi-Fi was enabled, channel/settings were applied, and
the descriptor list was bound before RX/MAC restart. Subsequent channel changes
kept the reset that terminates old DMA and requested ready before applying the
stop bits again. The subsequent board run below confirms ready with this sequence
on the first channel and repeated channel changes. Later corrections place PHY
tuning before that handshake and remove the whole-MAC halt during configuration.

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
stop bits cleared, then enables RX. It does not add
vendor MAC functions to the image.

SRAM policy and `+CA8` are included in fault/final snapshots. Channel changes
also print raw event, next/last descriptor, first descriptor control and block
control, so an absent interrupt can be distinguished from an untouched RX list.

### Receiver-start audit

The [run reported after 6cdc5a9](results/c6-packet-sram-no-rx-2026-12-20.txt)
confirms the SRAM region, attributes, master assignment and restoration.
`+CA8` was zero before and after the clear on all eleven channels. There were
still no RX events, descriptor completions or frames. The AP band/channel was
not confirmed at that time. Neither the SRAM request nor the block clear can be
described as a demonstrated reception fix.

The pinned `libnet80211.a` (same Wi-Fi revision, SHA-256
`8e3458bd0d3f3f2c3cf950eb3aedcf22f8939b0103e8a12defd96a845df4e8f7`)
shows `wifi_hw_start` calling `chm_init` before `ic_set_interrupt_handler`.
`chm_init` selects the current channel through `chm_set_current_channel` and
`chm_phy_change_channel.constprop.0`. `ic_set_interrupt_handler` then calls
`hal_init`, whose first operation is the ready request. In retained `libphy.a`,
`chip_v7_set_chan` disables AGC, forces TX/RX off, tunes the RF, releases that
force and enables AGC. The packet test had performed this after ready. It now
finishes PHY channel selection before requesting ready. RX is disabled only
after ready, and old DMA is still reset before channel reuse.
No archive MAC routine is called. Whether this order difference caused the
missing RX remains a hardware question.

The active clock masks were checked against ESP-IDF v5.5.1's C6
`modem_syscon_struct.h`, `modem_syscon_ll.h` and `modem_clock_hal.c`. The current
System Core requests Wi-Fi BB/MAC/APB bits `0x7FF` and FE bits `0x1E000`, matching
those documented operations. This audit provides no basis to alter that driver.
`phy_init_param_set(1)` also matches `components/esp_phy/src/phy_init.c`.

The test now reads the following counters used by pinned `dbg_read_rx_count`
and `esp_test_get_hw_rx_statistics`. It neither calls vendor diagnostics nor
clears counters. Values are raw hardware counts at channel exit, not software
frame counts or guaranteed monotonic totals across MAC resets or counter wraps.

| Log field | MAC offset | Field width |
| --- | --- | --- |
| MPDU / receive end / data success | `+30C` / `+380` / `+37C` | Low 16 bits |
| FCS error / abort | `+358` / `+354` | Low 16 bits |
| Buffer full / FIFO overflow | `+360` / `+35C` | Low 16 bits |
| BT block / frequency-hop error | `+384` / `+388` | Low 16 bits |
| CCK AGC / OFDM receive error | `+310` / `+318` | Low 10 bits |
| OFDM AGC exit / BB off | `+320` / `+324` | Low 10 bits |

These counts can distinguish hardware receive errors from the absence of DMA
completion. All-zero counts alone do not prove an empty channel or working RF.
`BT-block` names the hardware error counter; it does not assert Bluetooth is
running. Final/fault snapshots capture the counters before reset.

Read-only radio snapshots include absolute addresses `0x600A9814` (clock gates),
`0x600A980C` (clock-state map), `0x600A9810` (reset), `0x600A9818` (forced clocks),
`0x600A981C` (PHY Wi-Fi enable), `0x600A0910` (TX/RX force control), `0x600AF018`
(LP clocks) and `0x600AF020` (LP clock-state map). The PHY functions above identify
Wi-Fi enable at bit1 of `0x600A981C` and the TX/RX force field at bits11:8 of
`0x600A0910`. Register readback is diagnostic evidence, not proof of radio clocks
or over-the-air reception. No production implementation changes accompany it.

### Configuration sequence audit after 212e63d

The [run reported after 212e63d](results/c6-packet-rx-start-no-rx-2026-12-20.txt)
has zero hardware RX/error counters, unchanged descriptors and no RX interrupts
on channels 1..11. PHY channel selection before ready did not establish reception.
The maintainer subsequently confirmed a nearby 2.4 GHz, 20 MHz AP on channel 11,
with -75 dBm at the Mac. This does not measure the signal at the C6. The binary
hash was not supplied, and the supplied log is preserved without alteration.

Every channel acknowledges `+DDC` bit0, but that bit is zero by the later
`MAC active` print. The available reference does not establish that it should
remain set. The new startup snapshots record the transition without making its
later value a pass/fail condition.

`hal_init` requests ready, masks/clears MAC events and calls `mac_txrx_init`.
That operation disables RX, but neither it nor `hal_init` sets the whole-MAC
halt mask `+C00[7:4]` during configuration. The test had added that halt after
ready and cleared it before RX enable. This revision removes that pair; only
RX is disabled while settings and the new descriptor list are applied. The
old-DMA channel-change and shutdown stop/reset paths remain intact. The reference
uses MAC halt helpers in other paths, so this is startup sequence alignment,
not proof that halting always prevents reception or that this change fixes RX.

Eight `START` snapshots record `+DDC`, `+C00`, `+080` and absolute `0x600A7030`
after PHY tuning, ready, RX disable, common settings, HE settings, policy,
descriptor binding and RX enable. They use 128 bytes of static storage and are
printed after RX starts. The reads add no intervening UART waits or PHY writes.

The AGC address and bit meaning were checked in Espressif's official
[ROM ELF release 20241011](https://github.com/espressif/esp-rom-elfs/releases/tag/20241011):
archive SHA-256 `921f000164a421c7628fbfee55b173384aafaa51883adc65cd27bf9b0af9e9a9`,
`esp32c6_rev0_rom.elf` SHA-256
`788e1d38724aeb8fd974fa10c4a7b089c02627d35342ce84b9e0b12b239f3551`.
In that image, `disable_agc` sets bit29 at `0x600A7030`; `enable_agc` clears it
and pulses bit23 at `0x600A702C`. The diagnostic reads only `0x600A7030` and
does not invoke either routine or link code from the ROM ELF. The reported chip
revision is 1, so these reference observations still require comparison with
the board output. AGC control readback alone does not demonstrate reception.

### Board result reported after d55e076

The [next complete log](results/c6-packet-running-mac-no-rx-2026-12-20.txt)
contains 88 startup snapshots over channels 1..11. After each ready request,
`+DDC = 1` remains unchanged through RX enable. All snapshots have `+C00 = 0`
and AGC-disable bit29 clear. `+088 = 0x0001167c` matches the low 20 bits of the
first descriptor at `0x4081167c`; `+08C` remains zero. This is a changed RX
pointer readback, not proof that DMA fetched or completed a packet.

All eight descriptor controls remain `0x82000800`. There are zero RX events,
frames and hardware RX/error counts on all eleven channels. No beacon is
selected, so TX is skipped. Guards, the post-reset DMA quiet check, clock/CPU/
interrupt state and SRAM policy restoration all pass. This run therefore
remains `PACKET BLOCK INCOMPLETE`.

The supplied file is preserved without alteration. Its SHA-256 is
`e94a9d1f5e3c7e33fdb4b3835133dd3e3af7ff36dc864dd7f2fa6ed482ed3fe0`.
It was reported after `d55e0766113632d2f5a10ae483c2299e322ddb23`; the flashed
image hash was not supplied. No new image is built for this evidence update.

Further comparison with the pinned PHY and MAC reference did not identify a
confirmed correction. The retained calibration calls `bb_init`, which performs
baseband/RX calibration and register initialization. Its combo-mode exit clears
Wi-Fi enable; the test explicitly sets it before channel selection. The retained
channel operation releases TX/RX force and enables AGC. The test's common setup
sets `+308` bit1 as in `mac_txrx_init`; the reference's hardware-statistics clear
operation pulses bit0 separately. The optional RX statistics API allocates
software records and does not provide another hardware counter-enable step.
None of these comparisons establishes RF reception from the zero counters.

The compatible channel-11 AP is already confirmed. The maintainer subsequently
confirmed ESP32-C6-DevKitC-1-N8, with the ESP32-C6-WROOM-1 PCB antenna and no
external antenna switch. The board's schematic does not justify an antenna
GPIO change. Its signal level has not been measured.

## WIFIPWR clock omission

The earlier clock comparison covered `MODEM_SYSCON` MAC/baseband/front-end
gates and overlooked the separate WIFIPWR gate in `MODEM_LPCON`. The most
recent hardware log supplies the actual disabled state:

| Register | Captured | Missing clock field |
| --- | --- | --- |
| `0x600AF018` | `0x00000006` | Bit0, WIFIPWR enable |
| `0x600AF020` | `0x44400000` | Bit18, WIFIPWR ungated in PMU active state |

Primary source comparison:

- ESP-IDF v5.5.1, pinned at
  [`fcae32885b0296b32044cb99ecbdc50d98dddb83`](https://github.com/espressif/esp-idf/tree/fcae32885b0296b32044cb99ecbdc50d98dddb83):
  [`esp_perip_clk_init`](https://github.com/espressif/esp-idf/blob/fcae32885b0296b32044cb99ecbdc50d98dddb83/components/esp_system/port/soc/esp32c6/clk.c)
  calls `modem_clock_select_lp_clock_source(PERIPH_WIFI_MODULE, ...)` before
  the radio starts. That function in
  [`modem_clock.c`](https://github.com/espressif/esp-idf/blob/fcae32885b0296b32044cb99ecbdc50d98dddb83/components/esp_hw_support/modem_clock.c)
  enables WIFIPWR separately from the MAC/BB gates. The same source documents
  the ECO1 BLE dependency on this gate.
- Espressif's Rust port, pinned at
  [`e985953ba69e9c3f10d237aa27df217d6da9bc7b`](https://github.com/esp-rs/esp-hal/tree/e985953ba69e9c3f10d237aa27df217d6da9bc7b):
  [`rtc/esp32c6.rs`](https://github.com/esp-rs/esp-hal/blob/e985953ba69e9c3f10d237aa27df217d6da9bc7b/esp-hal/src/rtc_cntl/rtc/esp32c6.rs)
  enables the WIFIPWR gate and its active-state map during initialization.
  Its radio-specific `enable_wifi` function therefore assumes this earlier
  clock setup; copying only its MAC/BB gate mask misses that dependency.

The correction belongs in the existing C6 System Core modem clock service:
`Esp32C6WifiClockEnable()` adds the gate and active-state bit. Final modem
release restores the saved gate and map. The BLE release path must preserve
that gate while Wi-Fi holds it. This is the only production implementation
changed. No shared API, interrupt masking, timeout timer or callback is added.
The awake-only test still clears the RTC-conversion enable at `0x600AD030`;
sleep-clock source/divider selection is outside this correction.

The bench reads and checks both enabled bits before PHY calibration and now
compares the LP clock map during shutdown. Existing register ownership checks
cover both acquire/release orders with an ECO0/ECO1 BLE timer running and with
pre-existing register state. They establish ownership and restoration only;
their MMIO model cannot establish clock oscillation or radio reception.

The board run after `f9185db7` confirms WIFIPWR enabled, advancing hardware RX
counters and eight completed descriptors. The clock gate and map return to
their initial state on shutdown. Software still delivered no frames because
of the event-loss bug described below. That earlier run did not establish a
complete packet-block PASS.

## Masked MAC status and deferred completion

The pinned C6 `hal_debug.o:print_isr_regs` reads and labels these registers:

| Offset | C6 reference name | Use |
| --- | --- | --- |
| `+C40` | `INT_ENA_WDEV` | Event enable mask |
| `+C44` | `INT_RAW_WDEV` | Latched event bits before masking |
| `+C48` | `INT_ST_WDEV` | Enabled event bits |
| `+C4C` | Clear register | Write captured event bits to acknowledge them |

`hal_mac_interrupt_get_event` reads `+C48` and
`hal_mac_interrupt_clr_event` writes `+C4C`. `wDev_ProcessFiq` retains the
get-event result in a local value, acknowledges that value, and dispatches
from it. These operations are reference evidence, not linked vendor code.

The independent ISR read `+C48`, wrote zero to `+C40` to defer its bounded
work, and retained only a boolean. Its foreground handler then reread `+C48`,
which was zero under that mask, instead of retaining the captured RX/TX bits.
It cleared zero, skipped RX and reenabled the original pending event. The
board log after `f9185db7` shows the resulting repeated interrupts: 1,232,564
RX IRQs, zero processed/recycled frames, and eight filled descriptors.

The correction retains the ISR snapshot in private packet state. Foreground
acknowledges that snapshot before reading completed descriptors, then rearms
through the existing status hook. Queue refusal and the explicit RX hold do
not clear the snapshot. The peripheral source remains disabled during that
handoff, so no global interrupt mask or extra critical section is needed.
New events after acknowledgement remain latched for the next rearm. Channel
diagnostics show raw, masked and retained events; final/fault snapshots include
raw and masked status.

Regression replay uses the real managed ELF instructions, the board's eight
descriptor control words and synthetic packet data. Its MMIO model separates
raw, enable and masked status. The old Debug/Release images reproduce the
zero-processing loop; the corrected images must acknowledge events, deliver
bytes and restore all eight descriptors. This does not emulate PHY or establish
real beacon decoding, RX recovery or TX completion; those remain board checks.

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
| Frame bytes | At `92 + CSI`; discovery length is trailer `sig_len - 4`. Matched hardware-CCMP frames additionally omit the eight-byte MIC. DMA padding is not frame data. |

RX metadata is parsed only after EOF and after all completed descriptor bytes
have been copied into the fixed assembly buffer. This diagnostic accepts state
zero; nonzero hardware states are counted and rejected. Information-element
checks happen in the application packet parser. FCS is absent from DMA, so
software does not attempt a second CRC check or label it as a software PASS.

The foreground is the sole descriptor-list owner. It detaches only complete
frames, validates links and guards, prepares returned descriptors, fences memory,
appends the list and requests reload. If hardware ran out at the old tail, the
reference's `RX_NEXT == 0` recovery rebinds the next full pointer. An empty active
list uses the checked idle/rebind operation described below. Partial frames
remain attached; oversize complete frames are dropped. A fully exhausted list
without any EOF fails with an automatic descriptor dump.

The stop/channel-change path resets MAC before replacing descriptors. Clearing
RX enable alone is never treated as a DMA drain guarantee. Fault diagnostics
capture hardware state, reset MAC promptly, then print the snapshot.

## RX format and busy-block evidence after cd8588b4

The [new log](results/c6-packet-metadata-rejected-2026-12-20.txt) has 245 software
frames, 245 recycled descriptors, 245 reloads and 248 RX interrupts. The
interrupt-storm correction is observed on hardware. Every frame is rejected by
`WifiMacRxView`, before the application sees it. Three dumped prefixes have
CSI length zero, RX state zero and beacon frame-control `80 00` at offset 92.

The first two trailer lengths are 272 and 372, while their DMA lengths are 360
and 460: only 268 and 368 bytes remain after offset 92. The third has trailer
length 313, DMA length 404 and room for 312 bytes. Removing the four stripped
FCS bytes yields 309 frame bytes and three alignment bytes. The old bound used
the on-air length directly, rejecting all three. Merely relaxing that bound
would read beyond valid frame data and leave the advertisement parser checking
four nonexistent FCS bytes; both private format functions are corrected.

Primary reference cross-checks:

- Espressif's [sniffer source](https://docs.espressif.com/projects/rust/esp-radio/main/esp32c6/src/esp_radio/wifi/sniffer.rs.html)
  documents payload without FCS and subtracts four from `sig_len` for successful
  non-MISC frames. Its linked
  [ESP-IDF example](https://github.com/espressif/esp-idf/blob/4dbfecac7e3/examples/network/simple_sniffer/main/cmd_sniffer.c)
  does the same subtraction before copying the payload.
- The pinned C6 `wDev_SnifferRxData` copies bytes bounded by completed descriptor
  lengths. For a single descriptor it copies the 84-byte metadata, then the
  eight-byte trailer and frame bytes after any CSI. It does not subtract four
  during this copy. Together with the actual DMA dumps, this locates the FCS
  omission before the application callback, in the received DMA layout.
- `wDev_ProcessRxSucData` obtains the frame at `92 + CSI` and the state byte at
  `88 + CSI`. The independent code continues to admit only state zero.

The full payloads were not captured. Regression vectors preserve the 96 logged
bytes exactly and use filler only for unknown bytes to check the length bounds.
They cannot establish the AP's SSID or validate a complete received beacon.
The synthetic ELF-replay payloads were wrong to include FCS; they now follow the
captured layout, including explicit padding cases. Production drivers are not
modified for that model correction.

Separately, channels 2, 3, 5 and 10 have no completed RX descriptor and no next
pointer. Their buffer-drop counts equal their MPDU counts (1259, 1173, 1349 and
1012). Their post-bind block-control snapshots show bit14 set. The old sequence
only cleared RX-enable and immediately proceeded to configure the packet engine
and bind its list. A ready MAC can receive before that point.

In the same pinned `libpp.a`, `hal_mac_deinit` sets `+CA8` mask `0x00FF1000`,
waits 20 us, waits for `+CA8 & 0x6000` to become zero, then waits 5 us. The pinned
`chm_phy_change_channel.constprop.0` uses that operation through `ic_mac_deinit`
and later releases the blocks through `ic_mac_init`. The private test now uses
the block stop/idle handshake after ready, before packet settings and RX_BASE.
It uses the existing bounded `MacWait`; timeout triggers the existing capture,
reset and automatic fault report. The later block release remains in place.
It does not set the whole-MAC `+C00` halt bits during startup and does not change
CPU interrupt enable, the IOsonata interrupt service, delay implementation or
PHY code. Old DMA is still terminated by reset before any descriptor reuse.

This corrects an omitted idle check. The subsequent run after `976c93a6` has
hardware RX success on every scanned channel and zero metadata errors. The
earlier all-packet buffer drops do not recur during channel setup in that run.
Emulation checks ordering and timeout behavior, not internal packet-engine
timing or RF. Exhausted-list recovery was still incomplete in that run; the
following sections record its correction and subsequent hardware PASS.

## Exhausted-list rebind after 976c93a6

The [new board log](results/c6-packet-beacon-tx-no-recovery-2026-12-20.txt) confirms
the preceding format and startup corrections: 401 frames processed/recycled,
164 beacons decoded, and zero bad-header, bad-state or bad-advertisement counts.
Every scanned channel has hardware RX successes. All three TX requests complete
with reason zero, including two with directed ACK policy. This establishes
beacon reception, broadcast completion and directed ACKs for that run.

The remaining failure is isolated by the deliberate hold:

| Evidence | Held | Final |
| --- | --- | --- |
| RX_NEXT | 0 | 0 |
| RX_LAST | `0x010116d8`, eighth descriptor | Same |
| Descriptor controls | All EOF, owner still set | All reset to `0x82000800` |
| Hardware RX success | 8 | 8 |
| Buffer drops | 2527 | 12510 |
| Probe responses | Not yet requested | 0 |

All held frames are processed, but the base write in the empty-list branch of
`MacRxRecycle` does not restore hardware progress. The log therefore establishes
a real exhausted-list restart defect, not a metadata or application timeout.
It does not prove which internal hardware timing condition loses the rebind.
Raw event bit26 remains set, but the pinned normal interrupt-enable mask excludes
that bit and `wDev_ProcessFiq` has no dedicated handling for it. No unsupported
bit-clear recovery is added on that evidence.

The pinned `wdevProcessRxSucDataAll` calls `wDev_ProcessRxSucData` at each EOF;
its sniffer/discard path calls `wDev_DiscardFrame`, which detaches that one frame
and immediately calls `wDev_AppendRxBlocks`. With eight one-descriptor frames,
that first append still has seven descriptors on the old software list and
uses reload through the old tail. The independent foreground implementation
instead recycles a bounded batch together and reaches an empty list after the
hold. Thus copying the reference's bare empty-list base write did not establish
correct restart for this batch transition. The ordinary partial-list append/
reload sequence has already worked on the board and is retained.

The independent empty-list path now disables RX, uses the same block-stop/idle
handshake as channel initialization, fences prepared descriptors and writes the
head to RX_BASE. It restores the prior stop-mask and RX-enable fields without
resetting MAC, retuning PHY, clearing pending events or changing queue0. The
existing handshake is factored into a private helper; its sequence is unchanged.
It remains a bounded foreground operation with CPU interrupt enable preserved.

Attachment must then be observed within a bounded wait: either RX_NEXT is
nonzero, or the prepared tail obtains a new EOF because hardware has already
consumed the entire list again. The old tail EOF is cleared before binding.
Failure reports an explicit fault through the existing capture/reset path.
Successful attachment increments `RxRestarts` and prints the next/last pointers
for the first three restarts. The acceptance bench still excludes the held
frames and requires a later beacon before declaring recovery PASS.

The replay model previously started an injected DMA batch from the software
head, which allowed reception even with hardware RX_NEXT zero. It now uses
RX_NEXT and refuses DMA when no hardware descriptor exists. The observed lost
active rebind is injected as a regression condition; it is not presented as a
complete physical MAC model. Both old managed images reproduce eight processed/
recycled frames with RX_NEXT still zero. The corrected images exercise idle
restart and verify bounded failures if either idle or attachment is denied.
Additional cases cover repeated exhaustion, a full refill before the acceptance
check and a TX event arriving during restart. Normal restart performs no reset
and leaves the pending queue configuration and event intact in those checks.

The [build record](results/managed-rx-restart-2026-12-20.json) records the checks
and pending hardware result at the time of that build. The failed preceding
log SHA-256 is
`dbc8b823cea5a6aaefcf96a40fb5497077b3690abb99dd1e83402ed602666573`.
The next board run, described below, confirms the correction.

## Hardware packet-block PASS after ecbc3f58

The [complete maintainer log](results/c6-packet-pass-2026-12-20.txt) reports
`PACKET BLOCK PASS`. It contains 536 processed/recycled frames, 212 beacons,
zero metadata/state/oversize/advertisement errors, three successful TX
completions, two directed ACKs and nine matching probe responses.

The deliberate 1500 ms hold again fills all eight descriptors. At that point
RX_NEXT is zero and the selected channel has eight hardware RX successes.
After returning the buffers, `RX RESTART` reports NEXT `0x00011688` and LAST
`0x010116dc`. The bench then observes a later beacon and prints
`PASS RX after recycle`; held-frame callbacks alone cannot satisfy that check.
The final hardware RX success count is 176, with 1 exhaustion, 1 restart and
`resumed=1`. Buffer drops rise from 2081 during the hold to 2114 at the end,
instead of the continuously stalled receiver in the preceding run.

The selected AP is `E2-04 Master`, BSSID `c4:27:28:5e:53:e4`, channel 4.
All three probe requests complete with reason zero. Both directed requests
report ACK received. Nine valid probe responses from that AP are addressed
to factory MAC `f0:f5:bd:27:4a:c8`. Final DMA guards, the 10 ms quiet interval
after reset, modem clocks, CPU frequency/interrupt state and SRAM policy
restoration all pass.

This validates the independent legacy packet block for the reported run. It
does not establish station association/security, IP integration, coexistence,
sleep, repeated cold boots or sustained throughput. The console does not embed
an image hash; the result is associated with the supplied `ecbc3f58` revision,
without claiming a separately verified flashed binary/configuration.

The [structured result](results/hardware-packet-pass-2026-12-20.json) retains
these counts and limits. The original log SHA-256 is
`12fd715c16a8f694716cbbbcdf20677abab9b6472b369cb0be546e99203e3c2b`.
No implementation, managed project or validated driver changes accompany this
evidence update; the tested firmware is retained.

## Legacy transmit queue0

`ppProcTxSecFrame` establishes an eight-byte DMA prefix and a four-byte hardware
FCS reservation. The prefix's low14 bits contain on-air length including FCS;
the prefix itself is excluded from the transmitted frame. A single TX descriptor
sets owner31/EOF30, clears bit29 and supplies the complete DMA length at bits27:14.

| Offset | Queue0 operation | Pinned reference |
| --- | --- | --- |
| `+D68` | Lifetime, initial backoff, AIFSN and PTI; use normal channel contention | `hal_mac_tx_config_timeout`, `hal_mac_tx_config_edca`, `hal_set_tx_pti` |
| `+D6C` | Low20 descriptor address; bit21; ACK policy at bits26:24; bits31:30 start queue | `mac_tx_set_plcp0`, `mac_tx_set_txop_q`, `hal_mac_txq_enable` |
| `+1488` | Legacy on-air length, rate code0 (1 Mbps, long preamble), and key selector at bits24:17 | `mac_tx_set_plcp1` |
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

MAC event bit14 is RX completion and bit7 is TX completion. The lifetime/collision
correction below also enables bits19 and 8. Queue status and descriptor registers are included in
failure/final snapshots; a finite TX deadline also detects missing IRQ delivery.
MAC IRQ masking is local to its event register, with CPU1 routed through the
existing IOsonata interrupt service. UART0 continues on CPU2. Interrupt, UART,
timer, PHY and NVM implementations are unchanged. The C6 System Core clock
correction above supplies the omitted WIFIPWR domain through its existing owner.

## Station receive observations

The station's bounded reports read the counters decoded by the pinned C6
`dbg_read_rx_count`, without resetting them or changing the receive policy.
Except for the two halves of `+354`, these are the low 16 bits. They can wrap
and include traffic outside the associated station; differences alone do not
identify which frame was discarded.

| Offset | Pinned counter name |
| --- | --- |
| `+30C` | `WDEVRX_MPDU` |
| `+358` | `WDEVRX_FCS_ERR` |
| `+354` low / high | `WDEVRX_ABORT` / `WDEVRX_ABORT_FCS_PASS` |
| `+364` | `WDEVRX_OTHER_UCAST` |
| `+380` | `WDEVRX_END_CNT` |
| `+37C` | `WDEVRX_DATASUC` |
| `+360` | `WDEVRX_BUF_FULLCNT` |
| `+35C` | `WDEVRX_FIFO_OVFCNT` |

The same report reads interface 0 receive policy (`+0D8`), unmatched-frame
policy (`+0E4`) and interface 0 security configuration (`+800`). It never reads
key material. The policy decode in `dbg_read_rx_misc` shows that `+0D8` bits
1 and 8 are unicast BSSID checks for dump and receive respectively; their
pairing in `hal_mac_set_rxq_policy` is not evidence of a second DMA queue.

## Earlier software-protected station transmit selector

This records the software-CCMP station path before the
[hardware CCMP integration](../WifiStationDemo/hardware-crypto.md). Raw
software-protected packet tests retain this selector; the current station uses
interface 0, PTK slot 4 and the MAC hardware MIC reservation instead.

The pinned C6 `libnet80211.a` provides a separate software-CCMP transmit path.
In `ieee80211_ccmp_encrypt`, after the callback succeeds and its complete frame
is copied back, the code at offsets `+F8..+102` clears the low 12 bits of the
TX metadata word at offset 16 and sets `0xC0`. This leaves cipher type zero
and selects interface 3, key entry 0. In pinned `libpp.a`,
`mac_tx_set_plcp1` reads that selector byte and places it at `+1488[24:17]`.
`dbg_read_key_entry` independently decodes the upper two selector bits as
`bssid_sel` and the lower six as `key_entry_idx`.

The earlier native station produced complete CCMP frames through `Crypto`,
but its packet transmitter wrote only length/rate to `+1488`, leaving selector
zero. The correction used `0xC0 << 17` (`0x01800000`) in that register,
following the C6 software-protected path. Cleartext discovery and EAPOL frames
keep their existing selector. The packet bytes, DMA prefix, FCS reservation,
rate, ACK policy, queues and receive configuration are unchanged. No MAC key
was installed, and software authentication/replay validation was retained.

The board log reported after `9b0ce68` passed the CCM encrypt/decrypt/bad-tag
checks and completed WPA2 authorization, but only the two cleartext EAPOL data
frames reached station framing. Five DHCP DISCOVER frames received radio ACKs,
with no DHCP reply. This log establishes the missing protected receive traffic;
it does not prove that the selector mismatch caused that loss. The corrected
image still requires association, DHCP and ping on the physical board.

`tests/esp32/run_wifi_mac_tx.py` checks the actual managed station or packet-test
ELF. It reproduces selector zero in the previous image, then verifies the new
selector and unchanged frame/DMA contents for protected data and management
frames at several lengths, alternating with cleartext frames. An independent
AES-CCM implementation authenticates the test payload copied into the DMA
buffer. This checks the transmitted buffer and register programming, not the
physical MAC's over-the-air behavior or an AP's acceptance.

## Transmit lifetime and collision completion

A maintainer reconnect run after `25b6c54` failed during authentication with
queue0 `+D6C = c1256204`, `+CB0 = 00010000`, `+CB8 = 0` and `+1488 = 22`.
The latter is the 34-byte authentication MPDU length including FCS. The old
packet owner classified either queue-status bit as a fatal hardware error,
reset the MAC and cleared its keys. The captured upper bit is instead an
ordinary transmit-lifetime outcome; it does not establish DMA corruption.

The following mapping is from the same pinned C6 archive, not older ESP32
register layouts:

| Source | Observation |
| --- | --- |
| `wDev_ProcessFiq` | Event bit19 calls `lmacProcessAllTxTimeout`; bit8 calls `lmacProcessCollisions`; bit7 posts normal TX completion. |
| `hal_mac_get_txq_state` | Argument 0 reads collision bits from `+CB0[10:0]`; argument 1 reads lifetime bits from `+CB0[23:16]`; argument 2 reads completed queues at `+CB8`. Queue0 uses bit0 in each bitmap. |
| `hal_mac_clr_txq_state` | Write the corresponding collision/lifetime bits to `+CAC`; use `+CB4` for normal completion. |
| `lmacProcessTxTimeout`, `lmacDisableTransmit` | Withdraw an expired pending queue while forcing CCA at `+C5C[31:30]` to 3 for 16 us. Sample and clear queue-valid bit30, then release CCA. An already granted queue keeps its DMA until normal completion. |
| `lmacProcessCollisions_task`, `hal_mac_txq_disable` | Disable the collided queue at `+D6C[31:30]`, clear its collision status and report the unsuccessful transfer. |

The private foreground owner now enables these two outcome events, withdraws
an expired pending transfer using that C6 sequence, and completes only the
affected frame. It restores the prior CCA override field, keeps RX and keys,
and leaves retries to the existing station/WPA/IP owners. It neither resets
the MAC nor retransmits the same descriptor itself. An expired transfer that
already won radio access retains its buffer until its completion interrupt.
The existing finite missing-completion deadline still reports a fatal fault
when DMA ownership cannot be established.

Local completion values `WIFI_MAC_TX_LIFETIME = 8000F001` and
`WIFI_MAC_TX_COLLISION = 8000F002` are distinguished from hardware results.
Their nonzero bits15:12 preserve existing failure handling. Status is cleared
before the callback can submit another frame. Stale queue outcomes without
an owned transfer are cleared without creating another callback. No global
interrupt mask, timer, shared driver change or new retry mechanism is added.

`tests/esp32/run_wifi_mac_tx_status.py --reproduce` reproduces the captured
fatal outcome in the shipped `25b6c54` Release ELF. The updated model covers
lifetime/collision interrupts without RX, simultaneous RX, already granted
DMA, coincident normal completion, stale status, subsequent TX and pending
key replacement. These are execution checks against managed ELFs, not radio
or timing validation. Board reconnect and DHCP remain separate acceptance
checks; this correction does not claim to resolve missing DHCP replies.
