# WifiMacPacketTest - ESP32-C6

Board test of the C6 MAC packet engine
(`RISCV/Espressif/src/wifi_mac_packet_esp32c6.cpp`) without a station: it
receives beacons, fills and recovers the receive list, and sends probe
requests. The station of [WifiStationDemo](../WifiStationDemo/README.md) uses
the same engine. The source is
[`wifi_mac_packet_test.cpp`](../../../../../../tests/esp32/wifi_mac_packet_test.cpp).
Register findings are in [register-notes.md](register-notes.md).

## Build and run

1. From the repository root run `python3 Installer/install_esp32_ble.py`. The
   project links `libphy.a` and the ROM maps of `external/esp32-ble/esp32c6`.
2. Build the `IOsonata_ESP32C6` library, import `ioc` as the managed
   `WifiMacPacketTest` project and build it in the same configuration.
3. Flash `WifiMacPacketTest.bin` at offset `0x0` with the C6 Direct Boot
   procedure.
4. Open UART0 at 1000000 baud, 8N1, TX GPIO16 and RX GPIO17, and power the
   board off and on near an access point on 2.4 GHz, channel 1 to 11, that
   allows the 1 Mbps rate. No credentials and no console command are needed.
5. Capture the log through `PACKET BLOCK ...`. Allow about 40 seconds.

The test scans channels 1 to 11. Set `WIFI_MAC_TEST_CHANNEL` in
[src/board.h](src/board.h) to the channel of a known access point to shorten
it. It does not transmit on channels 12 to 14.

## Sequence and acceptance

| Stage | Required evidence |
| --- | --- |
| Initialize | Modem SRAM access granted for the DMA block, PHY calibration succeeds, MAC ready after channel selection, MAC blocks idle before the RX list is bound, block stops cleared before RX is enabled |
| Beacon RX | A valid beacon with hardware RX state zero; the log shows BSSID, channel and RSSI |
| RX exhaustion | RX processing is held for 1.5 seconds while the hardware fills the eight descriptors |
| RX recovery | Another beacon is received after the held frames have been processed |
| Broadcast TX | One probe request; queue 0 completion observed |
| Directed TX | Two probe requests to the selected access point; completion state zero with ACK policy means the ACK was received |
| Round trip | A probe response from the selected BSSID addressed to this board |
| Rate sweep | Two directed probe requests at each of the 15 DSSS, CCK and OFDM rates and at HT MCS 0 to 7 with the long, then the short guard interval (20 MHz, no A-MPDU), each with the ACK duration of its response rate; then at 12 and 54 Mbps, MCS 3 and MCS 7 with the short guard interval after an RTS at 1 Mbps (an ACK there also means the AP sent the CTS). One `RATE` line per rate: ACKs, probe responses and the shortest time from submission to an ACK (an RTS at 1 Mbps and its CTS add about 0.6 ms), then `RATE SWEEP ACK at n of 35 rates` |
| RTS check | One frame at 12 Mbps to an address no station has, after an RTS at 1 Mbps, then one without. Nobody answers: an RTS ends as reason 1 or 2 (no CTS), a frame alone as reason 5 (no ACK). A MAC that left out the RTS gives 5 both times. `RTS CHECK` line with both results, then `PASS RTS sent` or `FAIL RTS check` |
| Release | MAC events off, MAC reset, DMA guards intact and no DMA write for 10 ms, modem SRAM, PHY and clocks released as they were |

`PACKET BLOCK PASS` needs all of these except the rate sweep and the RTS
check, with at least one of the two directed requests acknowledged. The RTS
check prints its own PASS or FAIL. The rate sweep reports and does not change
the result: an access point without short preamble does not
acknowledge the three short preamble rates, one without 802.11n does not
acknowledge the MCS rates, and one that does not receive the short guard
interval may not acknowledge those eight. Every other rate should be acknowledged at short
range. `INCOMPLETE` means a radio condition
was not observed, for example no access point in range or one that refuses the
1 Mbps rate. `FAIL` means a packet engine error or a failed release; the log
then holds the reason, registers, descriptors, guards and counters.

## Checks without a board

```sh
python3 tests/esp32/test_wifi_mac_packet_format.py --sanitize
python3 tests/esp32/check_wifi_mac_packet.py \
  RISCV/Espressif/ESP32C/ESP32C6/exemples/WifiMacPacketTest/ioc/Debug/WifiMacPacketTest.elf \
  RISCV/Espressif/ESP32C/ESP32C6/exemples/WifiMacPacketTest/ioc/Release/WifiMacPacketTest.elf
```

The first tests the frame encoder and parser on the host. The second runs the
built images on an RV32 emulator with a register and DMA model; it does not
exercise the radio.
