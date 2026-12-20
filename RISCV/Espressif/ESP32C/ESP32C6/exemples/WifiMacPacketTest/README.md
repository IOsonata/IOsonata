# WifiMacPacketTest - ESP32-C6

Independent C6 packet initialization, beacon receive and frame transmit hardware
acceptance block. This managed IOcomposer project links IOsonata and the retained
Espressif PHY archive. It does not link `libpp.a`, `libnet80211.a`, `libcore.a`,
`libespnow.a` or `libmesh.a`, and does not call their MAC functions.

**Status: PACKET BLOCK PASS on the maintainer's ESP32-C6-DevKitC-1-N8,
revision 1.** The [complete hardware log](results/c6-packet-pass-2026-12-20.txt),
reported after `ecbc3f58`, confirms beacon reception, exhausted-list recovery, broadcast and
directed TX, matching probe responses and successful cleanup.

| Check | Observed result |
| --- | --- |
| Beacon RX | 212 beacons; at least one decoded on every scanned channel 1..11 |
| Received/recycled frames | 536 / 536; zero metadata, state, oversize or advertisement errors |
| Deliberate eight-buffer exhaustion | 1 exhaustion, 1 accepted restart, new beacon after recycling; recovery PASS |
| Transmit | All 3 complete, 0 failures; 1 broadcast completion and 2 directed ACKs |
| Probe-response round trip | 9 matching responses from the selected AP to the factory MAC |
| Interrupt delivery | 533 RX and 3 TX interrupts; 1 application-queue retry |
| Release | DMA guards, 10 ms post-reset quiet interval, clocks, CPU frequency/interrupt state and SRAM policy all PASS |

`E2-04` is received on channel 11. `E2-04 Master` is received and selected on
channel 4, BSSID `c4:27:28:5e:53:e4`, with logged beacon/response RSSI -61 dBm.
The log shows `RX RESTART count=1 next=00011688`, followed by
`PASS RX after recycle` and probe responses. Hardware RX successes on the
selected channel increase from 8 at the hold snapshot to 176 at the final
snapshot. This confirms resumed reception after the held frames were processed.

The [hardware result record](results/hardware-packet-pass-2026-12-20.json)
keeps the observed counts and acceptance scope separate from the earlier
managed-build checks. The exact flashed image hash/configuration was not
supplied. The original log is preserved byte for byte; SHA-256:
`12fd715c16a8f694716cbbbcdf20677abab9b6472b369cb0be546e99203e3c2b`.

This is one complete packet-block run. Station authentication/association,
WPA, IP traffic, coexistence, sleep and sustained operation are outside this
test. Recording the result changes no firmware or validated driver.

## Exhausted RX-list restart correction

The partial-list recycle path appends returned buffers and requests descriptor
reload. The fully exhausted path instead detached the complete list, prepared
all eight buffers, wrote RX_BASE while the receiver was still active, and
assumed attachment succeeded. That path failed in the
[preceding run](results/c6-packet-beacon-tx-no-recovery-2026-12-20.txt): 401 frames
were recycled, but RX_NEXT remained zero after the hold and the hardware
success count stayed at eight.

The empty-list path now reuses the existing packet-block idle handshake before
writing RX_BASE, then restores the prior RX-enable and block-stop state. It
preserves the TX queue and pending events; normal recovery does not reset MAC
or retune PHY. The ordinary append/reload path is unchanged. Processing still
belongs to the existing foreground application queue and remains bounded.

After rebinding, the code waits for RX_NEXT to name a descriptor or for a fresh
EOF at the returned tail if hardware has already filled the whole list again.
The tail's old EOF was cleared during preparation. Each wait is bounded. A
failure to reach idle or attach the list invokes the existing automatic fault
capture/reset path. `RX RESTART` reports the accepted restart, and `restarts`
is included in the summary. Exhaustion and recovery are now reported separately.
A later newly received beacon is still required for recovery PASS; attachment
by itself does not satisfy it.

The hardware trace establishes that the old rebind failed, but it does not
expose the precise internal MAC timing. The subsequent `ecbc3f58` board run
confirms successful recovery using the same idle handshake as channel setup.
The pinned reference and implementation differences are recorded in the
[register notes](register-notes.md#exhausted-list-rebind-after-976c93a6).

The [build and regression record](results/managed-rx-restart-2026-12-20.json)
records passing managed Debug/Release builds and 20 event/DMA/start cases in
each managed image. The model now follows hardware RX_NEXT instead of injecting
frames at the software head, and reproduces the observed lost active rebind.
It checks repeated exhausted-list recovery, a refill before the attachment
check, bounded idle/attachment failures and a TX completion during restart.
The model tests ordering and failure handling, not physical RX recovery.
No validated library driver, global interrupt mask, timer, PHY code or public
IOsonata API is changed. Both full 591-object MCU archives remain unchanged.

The subsequent `ecbc3f58` run passes RX restart/recovery and the matching
probe-response round trip. Its hardware evidence is recorded above. No new
image is required for this documentation update.

## RX length and channel setup corrections

The C6 metadata's `sig_len` includes FCS, but the DMA frame excludes it.
The three captured packets establish these bounds:

| DMA bytes | Metadata/CSI/trailer | sig_len | Frame bytes without FCS | DMA padding |
| --- | --- | --- | --- | --- |
| 360 | 92 | 272 | 268 | 0 |
| 460 | 92 | 372 | 368 | 0 |
| 404 | 92 | 313 | 309 | 3 |

`WifiMacRxView()` now subtracts four after checking for underflow and bounds the
remaining bytes against the completed DMA data. It excludes alignment padding.
The advertisement parser consumes that FCS-free view; it no longer attempts to
read or compute a missing FCS. Nonzero hardware RX states remain rejected by
`MacRxProcess()`. Beacon/response logs say `RX-state=0`, not `FCS=PASS`.
Espressif's [sniffer implementation](https://docs.espressif.com/projects/rust/esp-radio/main/esp32c6/src/esp_radio/wifi/sniffer.rs.html)
and the pinned DMA-copy path corroborate this layout. Full captured beacon
payloads were not supplied, so the metadata regression does not claim to decode
the AP's actual SSID.

The no-buffer channels showed `+CA8` bit14 set at the post-bind checkpoint.
The previous startup sequence disabled RX but did not wait for the packet
blocks to become idle. The pinned C6 `hal_mac_deinit` sets the block-stop mask,
waits 20 us, waits for bits13/14 to clear, then waits 5 us. The private packet
implementation now performs that handshake after ready and before configuring
and binding RX. Its existing 10 ms bounded wait reports an automatic fault if
idle is never reached. Blocks are released after the prepared list is bound.
The subsequent run after `976c93a6` has hardware RX success on all scanned
channels and no metadata errors. The earlier all-packet buffer-drop condition
does not recur during channel setup in that run.

This change follows the existing ISR-to-application-queue pattern with one
foreground descriptor owner. It changes only the private packet test, its
format code, tests and documentation. MCU library drivers, PHY, timers, global
interrupt state and public IOsonata APIs are unchanged. TX's hardware FCS
reservation is also unchanged.

The [format build and regression record](results/managed-rx-format-2026-12-20.json)
records passing managed Debug/Release builds, strict target compilation,
ASan/UBSan format checks using all three real prefixes, and 16 event/DMA/start
cases in each real managed ELF. The replay now models stripped FCS and padding;
its old synthetic payload had incorrectly included FCS. It also checks that
hardware-error frames are discarded and that startup waits for idle before
binding RX, with a bounded failure if busy persists. No validated driver was
changed to suit the model. These checks do not establish RF or hardware timing.

Rebuild this example with the matching C6 MCU archive from `f9185db7` or later.
Both full 591-object archive hashes are unchanged. The subsequent board run
confirms beacon decoding, exhaustion, broadcast completion and directed ACKs.
The `ecbc3f58` result also confirms recovery and matching probe responses.

## RX event retention correction

`MacInterrupt()` captured `INT_ST_WDEV` at `0x600A4C48`, disabled this MAC's
event source, then discarded the captured event bits. `MacDispatch()` read
that same masked status register after `INT_ENA_WDEV` had been cleared. It
therefore saw zero, acknowledged no RX event and skipped `MacRxProcess()`.
Rearming the source delivered the uncleared event again. This accounts for
the interrupt count growing while the eight completed buffers remain full.

The ISR now retains its event bits until queued foreground work acknowledges
and processes them. The pending bits survive a full application queue and the
bench's deliberate RX hold. The existing bounded foreground processing and
status-hook rearm remain in place. RX/TX events arriving while the source is
disabled remain in hardware for the next batch. No CPU interrupt masking or
library-driver change is added. This follows the existing ISR-to-application-
queue pattern; the foreground remains the descriptor-list owner.

Channel diagnostics now show raw, masked and retained software event bits.
Final/fault snapshots include raw state at `0x600A4C44` beside masked status.
Descriptor ownership checks are unchanged: the captured C6 descriptors retain
owner31 after completion, and this implementation uses EOF30 and RX_LAST.

`tests/esp32/run_wifi_mac_packet.py` executes the actual managed Debug/Release
images under RV32 emulation. It replays the observed descriptor control words
with synthetic frame bytes and models the separate raw/masked interrupt
registers. It checks event acknowledgement, partial/full-list recycling,
fragment assembly, repeated exhaustion, queue refusal, held RX and overlapping
RX/TX completion. The old images reproduce the failure. The subsequent board
run confirms event delivery and ordinary recycling. The later run after the
format correction also confirms beacon decoding; recovery is subsequently
confirmed by `ecbc3f58`. See the earlier
[build and regression record](results/managed-rx-events-2026-12-20.json).

Rebuild this example with the matching C6 MCU library from `f9185db7` or later.
The MCU library is unchanged by this correction. The complete automatic
acceptance criteria below remain in force; all are observed in the `ecbc3f58`
board run recorded above.

## WIFIPWR startup correction

The previous clock audit covered MAC, baseband and front-end gates but missed
the separate WIFIPWR domain. In the preceding log, `0x600AF018 = 0x00000006`
leaves its gate, bit0, off, and `0x600AF020 = 0x44400000` leaves its
active-state map bit18 off. ESP-IDF enables this domain in system startup,
before Wi-Fi initialization. Direct Boot does not execute that startup code.

`Esp32C6WifiClockEnable()` now enables those two bits through the existing
System Core modem service. The shared gate is restored on final release. BLE
release preserves it while either Wi-Fi request remains, and Wi-Fi release
preserves a running ECO1 BLE timer. No CPU, UART, NVM, interrupt, PHY or timer
driver behavior is changed. This is a correction to missing hardware clock
initialization, not an adaptation to a host model.

Rebuild **both the MCU library and this example in the same configuration**.
Startup now prints `WiFi clocks; ... WIFIPWR=enabled`; for the preceding
power-on state, the values should be `LP=00000007 map=44440000`. An old MCU
archive leaves the bits off and the bench reports an explicit clock failure.
Release verification now includes `0x600AF020` as well as the clock gate.
The [build record](results/managed-wifipwr-2026-12-20.json) records the rebuilt
images and ownership checks.

The awake test still disables RTC-based time conversion and uses the existing
CPU cycle counter for deadlines. Enabling the Wi-Fi power/timing hardware clock
does not allocate a Timer device, install a callback, or change the BLE timer
frequency. The subsequent board run confirms the enabled bits, hardware RX/DMA
activity and exact clock restoration. The latest run confirms foreground
processing, recycling, beacon decoding and TX. The `ecbc3f58` run also confirms
exhaustion recovery and matching probe responses.
See the [source comparison](register-notes.md#wifipwr-clock-omission).

## Earlier startup results

The [running-MAC log](results/c6-packet-running-mac-no-rx-2026-12-20.txt),
reported after `d55e076`, showed ready retained through RX enable and RX_NEXT
at the first descriptor. Hardware counters, RX_LAST and RX interrupts were
still zero; the WIFIPWR gate had not yet been enabled.

The [preceding startup log](results/c6-packet-rx-start-no-rx-2026-12-20.txt),
reported after `212e63d`, had both ready and RX_NEXT at zero after configuration.
The later results distinguish startup handshakes from actual reception.
The earlier [WifiMacProbe startup result](../WifiMacProbe/README.md)
establishes PHY calibration and MAC-ready on the maintainer's C6, raw revision 1;
it does not establish packet RX or TX.

The preceding [SRAM setup log](results/c6-packet-sram-no-rx-2026-12-20.txt),
reported after `6cdc5a9`, confirms the bounded SRAM grant and exact policy
restoration. MAC block stop bits were already zero on every channel; clearing
them did not establish reception.

The startup audit found that the test selected the PHY channel after its ready
handshake. In the pinned reference, `wifi_hw_start` calls `chm_init` (including
PHY channel selection) before `ic_set_interrupt_handler` calls `hal_init` and
requests ready. Channel selection temporarily disables AGC and forces TX/RX
off. The test now completes that operation before ready, while preserving the
reset MAC/RX controls that passed the earlier handshake tests. This is a
source-order correction, not a board-confirmed explanation for zero RX.

The next startup comparison found an additional whole-MAC halt in this test
after the ready acknowledgement. The pinned `hal_init` keeps MAC running while
`mac_txrx_init` disables RX and configures the engine. Commit `d55e076` removes
that halt and its paired restart from initial configuration. It preserves the
MAC stop/reset that terminates old DMA on channel changes and shutdown. This
aligns the startup sequence with the reference; it does not prove that the
extra halt caused the missing RX.

`START` records eight stages from PHY tuning through RX enable. Each captures
MAC-ready, MAC control, RX control and the PHY AGC control at `0x600A7030`.
The ROM AGC-disable operation sets bit29 there; AGC-enable clears it. Captures
are buffered and printed after RX enable rather than adding UART waits between
the configuration operations. A ready bit changing after acknowledgement is
recorded for comparison, not treated as a fault: its sustained value is not
established by the available reference. These controls do not prove RF reception.

`PHY channel` prints Wi-Fi enable, TX/RX force control and active clock state.
`MAC active` prints the controls after packet initialization. `RX HW`, `RX DROP`
and `RX BB` report hardware counters at each channel exit, including channel 11,
and on a fault. They can expose receive/abort/error activity even with no DMA
completion. The final/fault dump also captures active radio clocks and PHY
controls before reset. These diagnostics read state; they do not change clock,
PHY, UART or interrupt drivers. The
[managed build record](results/managed-mac-init-2026-12-20.json) records the checks
and image hashes for this revision.

The [second packet-test log](results/c6-packet-no-rx-2026-12-20.txt), reported
after `77da0b6`, confirms the startup-order correction on every scanned channel
and successful cleanup. All RX descriptors retained their initial values, with
zero RX interrupts and zero frames. This is not a parser rejection; the log does
not establish why the hardware produced no completed RX descriptors.

Review found two omitted startup operations. The test now places its RX/TX
descriptors and buffers in one 16,784-byte static allocation and calls the
existing `Esp32C6ModemRamEnable()` before handing it to DMA. CPU-accessible SRAM
alone does not establish modem access under the Direct Boot memory policy.
After binding the descriptors, it also clears the active-state block-stop mask
at `0x600A4CA8`, as in the pinned `hal_mac_init`. The log prints SRAM access,
block-control readback and raw RX state at channel changes. Cleanup releases the
SRAM request after resetting DMA and checks that the prior SRAM policy returned.
These changes are confined to this test; System Core, PHY and driver code remain
unchanged. Those early board runs confirmed the policy settings but did not
yet establish RX/TX operation.
The [DMA setup build record](results/managed-dma-fix-2026-12-20.json) contains
the Debug/Release image hashes, DMA allocation addresses, unchanged MCU archive
hashes and validation results for this correction.

The [first packet-test log](results/c6-packet-ready-failure-2026-12-20.txt), reported
after commit `1f58903`, shows a MAC-ready timeout before DMA setup; PHY calibration
and cleanup both passed. The exact flashed configuration was not
reported. Some fault-dump lines are truncated in the supplied log; they are
preserved as received.

That implementation stopped MAC/RX before requesting ready and unnecessarily
reset MAC again between calibration and the first channel. The first correction
followed WifiMacProbe through the ready acknowledgement, then stopped RX/MAC to
configure the engine. It passed ready but had no RX. The subsequent revisions
moved PHY channel selection before ready and removed the whole-MAC halt during
configuration as described above. Later channel changes still stop/reset old
DMA before reusing the descriptors. Each channel prints the control values
before the request and a separate ready result. The 10 ms deadline is unchanged.

The bench now selects the UART's existing non-dropping FIFO mode and paces the
register/descriptor dump at one line per millisecond at 1 Mbaud. This corrects
the diagnostic's output configuration; UART and SysLog implementations are
unchanged. No packet hardware PASS is claimed from the corrected managed builds.
The [corrected build record](results/managed-ready-fix-2026-12-20.json) contains
Debug/Release image hashes, unchanged MCU archive hashes and the checks run.

## Build and run

1. Build the normal `IOsonata_ESP32C6` library in the desired configuration.
   Import `ioc` as the managed `WifiMacPacketTest` project. Build the same
   Debug or Release configuration; each links its matching MCU archive.
2. Keep the installed pinned C6 `libphy.a` and ROM linker maps under
   `external/esp32-ble/esp32c6`, installed by `Installer/install_esp32_ble.py`.
   The Bluetooth controller archives in that directory are not linked by this test.
3. Flash `WifiMacPacketTest.bin` at offset `0x0` using the same Direct Boot
   procedure as WifiMacProbe. No ESP-IDF bootloader or partition table is used.
4. Open UART0 at **1,000,000 baud, 8-N-1**, TX GPIO16 and RX GPIO17, and
   power-cycle near an AP confirmed to broadcast on **2.4 GHz, channel 1..11**.
   An SSID alone does not identify its band or channel. No credentials or UART
   commands are required.
5. Capture the entire log through `PACKET BLOCK ...`. Allow about 20 seconds.

The default scans channels 1 through 11. Set `WIFI_MAC_TEST_CHANNEL` in
[src/board.h](src/board.h) to a known AP channel (1..11) to shorten the scan.
This test does not transmit on channels 12..14. The initial legacy TX rate is
1 Mbps; use an AP that permits that rate. A hidden SSID can still supply a beacon
but may not answer the wildcard probe request.

## Automatic sequence and acceptance

| Stage | Required evidence |
| --- | --- |
| Initialize | Existing System Core service grants modem access to the bounded DMA allocation; PHY returns success; channel selection completes before the bounded MAC-ready handshake; MAC blocks become idle before RX setup, RX list is bound and block stops are cleared before enabling RX; existing IRQ service routes MAC source 0 to CPU1 |
| Beacon RX | Valid C6 metadata bounds, 802.11 beacon, hardware RX state zero and bounded information elements; log includes BSSID, channel and RSSI |
| RX exhaustion | Hold foreground RX processing for 1.5 seconds while hardware fills the eight descriptors; capture last/next and guards automatically |
| RX recovery | Recycle completed descriptors and receive another beacon **after** the held frames have been processed |
| Broadcast TX | Submit one probe request; observe queue0 completion separately from submission |
| Directed TX | Submit two probe requests to the selected AP; report the raw completion word and reason; reason zero with ACK policy enabled is ACK success |
| Radio round trip | Receive a valid probe response from the selected BSSID addressed to this board's factory MAC after sending a request |
| Release | Disable MAC events and disconnect its route, reset MAC to terminate DMA, verify guards and a 10 ms quiet memory interval, release modem SRAM access and verify its prior policy, release PHY/clocks and compare CPU/MIE/modem clocks |

`PACKET BLOCK PASS` requires beacon RX, observed exhaustion and recovery, all
three TX completions, broadcast success, at least one directed ACK, a matching
probe response, RX/TX interrupt observations and successful cleanup. Submission
alone never counts as TX success. A broadcast completion alone never counts as
an ACK or over-the-air reception.

`INCOMPLETE` means required radio evidence was not observed. For example, no AP
may have been received, an AP may reject a legacy rate, or traffic may be too
sparse to exhaust the RX list. `FAIL` means an explicit packet-engine error or
cleanup failure. The log prints the reason, registers, descriptor controls,
guards and counters automatically. There is no `s` command to reveal failures.

## Implementation boundaries

The test follows the existing `BleRadioTest`/`WifiMacProbe` pattern. Hardware
access is in `RISCV/Espressif/src/wifi_mac_packet_esp32c6.cpp`, separate from the bench
application and the packet-format functions. Storage is static: eight 2 KiB
RX buffers with guards, a 4 KiB assembly buffer, one 256-byte TX buffer with a
guard and twelve-byte C6 DMA descriptors. Multi-descriptor frames are bounded;
oversize frames are discarded through their EOF boundary.
The descriptors and their RX/TX buffers share one allocation for the modem's
bounded SRAM access request, following the existing C6 controller pattern.
The CPU-only assembly buffer and application state remain outside that region.

One foreground owner handles descriptors and callbacks through the existing
application event queue. The ISR records events and disables only the MAC event
bits until foreground completion processing finishes. The status hook rearms
those bits so continuous reception cannot starve the bench deadlines. **No new
global interrupt masking is added.** UART and other CPU interrupts remain
available, including during the deliberate RX hold. Queue refusal is retried by
the existing status-hook contract.

This is a finite, awake hardware test. It reads `IOsonataRiscvCycle32()` for its
short deadlines and lets `AppRun()` dispatch work. It does not add a timer
callback or change `AppRun()`/`AppWait()`. The WIFIPWR clock correction is in
the existing C6 System Core service described above. The packet test does
not implement station association, WPA, Ethernet, lwIP or Bluetooth coexistence.
Those remain separate integration work; this packet block now has a passing
maintainer hardware run.

The [register notes](register-notes.md) identify the pinned hardware references,
layout and deliberate limits. The passing startup probe is retained unchanged.

## Repeatable local checks

From the repository root:

```sh
python3 tests/esp32/test_wifi_mac_packet_format.py --sanitize
python3 tests/esp32/check_wifi_mac_packet.py \
  RISCV/Espressif/ESP32C/ESP32C6/exemples/WifiMacPacketTest/ioc/Debug/WifiMacPacketTest.elf \
  RISCV/Espressif/ESP32C/ESP32C6/exemples/WifiMacPacketTest/ioc/Release/WifiMacPacketTest.elf
```

The format test compiles the actual encoder/parser and covers an independently
encoded FCS-free beacon, the three captured C6 metadata prefixes, complete
broadcast/directed request bytes, truncation, CSI lengths 0..1023, invalid
information elements and 20,000 malformed inputs. It uses no model of UART, PHY, DMA, interrupts or any validated driver. The sanitizer
option enables ASan/UBSan; only leak detection is disabled because it cannot
attach under ptrace and the test uses fixed storage.

The image check verifies managed configurations, source links, pinned PHY/ROM
inputs, matching Debug/Release MCU archives, DMA placement within the SRAM range
accepted by the existing modem service, its enable/release calls, Direct
Boot entry, required application/PHY/IRQ symbols and absence of vendor MAC and
Timer initialization. These checks establish build/link and software-format
correctness, not radio operation.

Headless managed builds use the normal IOcomposer executable:

```sh
/path/to/IOcomposer/eclipse -nosplash --launcher.suppressErrors \
  -application org.eclipse.cdt.managedbuilder.core.headlessbuild \
  -data /tmp/iosonata-c6-packet-workspace -no-indexer \
  -import "$PWD/RISCV/Espressif/ESP32C/ESP32C6/exemples/WifiMacPacketTest/ioc" \
  -cleanBuild WifiMacPacketTest/Debug -cleanBuild WifiMacPacketTest/Release \
  -printErrorMarkers
```

Put the installed RISC-V toolchain on `PATH` first. For this clock correction,
finish the `IOsonata_ESP32C6/Debug` and `IOsonata_ESP32C6/Release` managed builds
before running the application build command above. Passing multiple projects
to the headless builder does not establish their build order.

## Station integration

The packet engine and frame-format helpers now live in the C6 MCU library.
This bench links the same implementation used by the native station. Its TX
buffer is 2048 bytes so station data can carry the full Ethernet MTU; the DMA
allocation is now 18576 bytes. The recorded hardware pass above belongs to
the earlier packet image, not automatically to the station build. The new
station tests and board procedure are in [WifiStationDemo](../WifiStationDemo/README.md).
