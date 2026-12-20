# ESP32-C6 independent PHY and MAC startup probe

This hardware diagnostic establishes the first prerequisite for replacing
`esp32-wifi-lib`: can IOsonata calibrate the retained PHY and request MAC-ready
without linking any vendor MAC implementation?

It does not receive beacons, transmit frames, associate or run IP. A startup
PASS is not a Wi-Fi data-exchange result. The separate
[WifiMacPacketTest](../WifiMacPacketTest/README.md) now has a passing packet
initialization/RX/TX hardware run after `ecbc3f58`.

## Hardware result reported on December 20, 2026

The maintainer supplied one complete passing console capture from a C6 with
reported revision `1`. The probe supplied for this test was commit
[`437fa06`](https://github.com/IOsonata/IOsonata/commit/437fa065dcf08cf5bfc61e0898c398df5de7b4ba).
The console does not identify the build configuration or embed a commit ID.
The original output is retained in
[`results/c6-startup-2026-12-20.txt`](results/c6-startup-2026-12-20.txt).

| Check | Observed result |
| --- | --- |
| Independent full PHY calibration | PASS, returned status `0` |
| MAC-ready request | PASS, status changed from `0` to `1`, observed on poll 2 |
| CPU clock after radio release | PASS, `160000000` Hz before and after |
| CPU interrupt enable after radio release | PASS, `MIE=0` before and after |
| Four reported modem clock registers | Identical before acquisition and after release |
| Complete startup result | `STARTUP PROBE PASS` |

This confirms independent PHY calibration and the ready transition for the
reported run. It does not establish beacon reception, frame transmission,
acknowledgements, interrupt handling or station operation. `MIE=0` is consistent
with this foreground diagnostic; the result verifies preservation of that
state, not interrupt delivery. Multiple cold-boot captures have not been
reported.

`RX_CONTROL` was already `0x80000000` immediately after MAC reset and stayed
unchanged through the probe. The C6 RX-enable bit is therefore set in this reset
state. Packet initialization must explicitly stop RX before installing its
descriptor list; this value alone does not show packet reception. See the
[packet-engine investigation](packet-engine-notes.md) for the checked C6 buffer
layout and the remaining prerequisites.

## Build and run

1. Use branch `network/esp32c6-open-mac` and install the pinned package:
   `python3 Installer/install_esp32_wifi.py`. The installer downloads the
   retained PHY and WPA source package, without the Espressif MAC archives.
   This project's linker uses only `libphy.a` and the core,
   API and PHY ROM maps from it. A full ESP-IDF installation is unnecessary.
2. Build the existing `ESP32C6/lib/ioc` MCU library in IOcomposer. Use the same
   configuration for the library and the application. Existing libraries built
   from baseline `3cdd117` can be reused; this probe changes no library source.
3. Import this `ioc` directory. Build `WifiMacProbe/Release` first. Both Debug
   and Release are managed CDT configurations, using the normal C6 Direct Boot
   linker script and post-build `.bin` generation.
4. Connect the UART bridge or a 3.3 V UART adapter to GPIO16 TX, GPIO17 RX and
   common ground. Open the console at **1000000 baud, 8N1**. This project uses
   UART0, not USB CDC. Board pin data is in `src/board.h`.
5. Flash using the existing C6 Direct Boot procedure, then remove and restore
   board power. Capture the complete console from the banner. Repeat three
   cold boots. Do not erase NVM; this diagnostic does not write it.

No SSID, password, access point, console command or timer callback is needed.

## What the image does

The test follows `BleRadioTest`: a test source under `tests/esp32`, board data
and a managed project under the MCU example directory, and the normal prebuilt
MCU library. It uses the existing System Core clock services, shared PHY,
UART, SysLog and AppRun. All test state and log buffers have fixed storage.

The source is
[`wifi_mac_probe.cpp`](../../../../../../tests/esp32/wifi_mac_probe.cpp).
It automatically:

1. Prints the chip revision, CPU clock, CPU interrupt enable and factory MAC.
2. Requests the existing high-frequency and Wi-Fi clocks, resets the MAC and
   records selected MAC registers.
3. Calls `Esp32PhyCalibrate()` for full calibration, using the existing shared
   PHY initialization data. It prints a checkpoint before entering vendor code.
4. Sets bit 1 at `0x600A4DDC`, the initial ready request used by the pinned C6
   `hal_init`, and polls bit 0. The test allows 10000 polls with 10 us between
   polls, approximately 100 ms plus software overhead, without a Timer device.
5. Prints the resulting registers, resets the MAC and releases its clock/PHY
   requests. It checks the CPU clock and interrupt enable after release.
6. Prints `STARTUP PROBE PASS` or `STARTUP PROBE FAIL`, followed by
   `RX/TX NOT TESTED: packet-engine initialization pending`, then enters AppRun.

Only the ready request and existing clock/reset/PHY operations write radio
hardware. The register snapshots are reads. No packet DMA, MAC interrupts,
channel selection or packet transmission is started. This is not the complete
`hal_init` sequence. A ready bit already set before the request is printed as
such; the test does not claim that it observed a zero-to-one transition.

The console uses the UART driver's existing foreground polling mode, so a
returned radio call with an unexpected CPU interrupt enable can still be
reported. No global interrupt masking is added and no driver is adapted for
this diagnostic. Vendor PHY messages use the existing SysLog adapter; there
is no `phy_printf=ets_printf` linker alias.

## Interpret the log

| Last result | Meaning and next evidence |
| --- | --- |
| No application banner | Check normal Direct Boot and the UART connection before attributing the failure to radio code. |
| `BEGIN PHY full calibration` with no return | The retained vendor calibration did not return. Preserve the complete log and the PC/backtrace if a debugger is attached. |
| `FAIL PHY calibration` | The shared PHY returned a failure. The status and clock snapshots identify the next investigation. |
| `FAIL MAC ready timeout` | Independent PHY startup returned, but the MAC-ready status was not observed in the bounded wait. Preserve all register snapshots. |
| `STARTUP PROBE PASS` | Independent calibration returned successfully and MAC-ready was observed. Beacon RX, TX completion and hardware acknowledgements remain untested. |

A vendor calibration call is synchronous and may wait internally. The probe
does not pretend its outer polling limit can interrupt that call. Its `BEGIN`
checkpoint makes such a stop visible without a manual status command.

## Build verification

The Debug and Release projects were built through the IOcomposer/Eclipse CDT
managed builder with xPack RISC-V GCC 15.2.0. Both had zero application warnings
and errors. They reused the unchanged 591-object MCU archives already built
from `3cdd117`. Hardware startup has not been run in the development environment.
The separate maintainer hardware result is recorded above.

Run this check on the actual managed outputs from the repository root:

```sh
python3 tests/esp32/check_wifi_mac_probe.py \
  RISCV/Espressif/ESP32C/ESP32C6/exemples/WifiMacProbe/ioc/Debug/WifiMacProbe.elf \
  RISCV/Espressif/ESP32C/ESP32C6/exemples/WifiMacProbe/ioc/Release/WifiMacProbe.elf
```

Use `--prefix /path/to/riscv-none-elf-` if needed. The check verifies the pinned
PHY/ROM files, Direct Boot header and reset entry, required real PHY functions,
matching Debug/Release MCU archive, no unresolved symbols, and absence of
`libcore.a`, `libnet80211.a`, `libpp.a`, `libespnow.a`, `libmesh.a` and their ROM
maps. It also rejects a linked station, packet engine or Timer initializer.
It performs no simulated RF test.

## Evidence and remaining MAC work

The C6 register observations below were checked against `libpp.a` at commit
`c1f74dcf9151ae21b7a3850b90952796a2806358`, SHA-256
`bab079bb63fa65e3b54e95ad4dce608daca0d55cc198fc7ef95716847687ab02`.
That archive was inspected as a reference and is not linked into this image.

| Operation | C6 address | Reference function |
| --- | --- | --- |
| Ready request/status | `0x600A4DDC`, bits 1/0 | `hal_init` |
| MAC control | `0x600A4C00` | `hal_enable_mac` |
| MAC interrupt enable | `0x600A4C40` | `hal_init`, `hal_enable_mac` |
| MAC interrupt events | `0x600A4C48` | `hal_mac_interrupt_get_event` |
| MAC interrupt clear | `0x600A4C4C` | `hal_mac_interrupt_clr_event` |
| RX control | `0x600A4080`, enable bit 31 | `hal_mac_rx_enable`, `hal_mac_rx_disable` |
| RX base | `0x600A4084` | `mac_rxbuf_init`, `hal_mac_rx_set_base` |
| RX next/last | `0x600A4088` / `0x600A408C` | `hal_mac_rx_read_rxdscrnext`, `hal_mac_rx_read_rxdscrlast` |

The full vendor startup also configures TX/RX timing, receive policy, HE state,
last-buffer handling, response rates, antenna selection and coexistence
priorities. A ready acknowledgement alone does not establish these settings.
The separate [WifiMacPacketTest](../WifiMacPacketTest/README.md) now implements
packet initialization, descriptor ownership/recycling, beacon RX and probe-request
TX with completion, ACK and response diagnostics. Its managed builds and packet
format tests pass; the subsequent maintainer run after `ecbc3f58` reports
`PACKET BLOCK PASS`, including exhaustion/recovery and probe-response round
trip. This startup program and its recorded result remain unchanged. The original
[packet-engine notes](packet-engine-notes.md) preserve the investigation boundary
at the time of the startup result.

References:

- [ESP32-C6 technical reference manual](https://documentation.espressif.com/esp32-c6_technical_reference_manual_en.pdf), version 1.2 reviewed.
- [Pinned Espressif Wi-Fi library](https://github.com/espressif/esp32-wifi-lib/tree/c1f74dcf9151ae21b7a3850b90952796a2806358/esp32c6).
- [Pinned PHY library](https://github.com/espressif/esp-phy-lib/tree/45ce2703403784b4c3983a52e453988d61eb0e9d/esp32c6).
- [ESP-IDF C6 ROM maps](https://github.com/espressif/esp-idf/tree/v5.5.1/components/esp_rom/esp32c6/ld).
- [C6 simulator investigation](https://github.com/mikroverk/esp32sim/blob/main/docs/wifi-c6-plan.md), a register-discovery reference using a different vendor revision, not hardware validation of this probe.

Existing station/MQTT/CoAP projects and all validated drivers remain unchanged.
