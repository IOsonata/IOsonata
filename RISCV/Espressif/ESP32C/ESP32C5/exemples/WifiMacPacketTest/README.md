# WifiMacPacketTest - ESP32-C5

The [C6 WifiMacPacketTest](../../../ESP32C6/exemples/WifiMacPacketTest/README.md)
built for the ESP32-C5: board test of the MAC packet engine
(`RISCV/Espressif/src/wifi_mac_packet_esp32c6.cpp`) without a station, on
2.4 GHz. The source is the same
[`wifi_mac_packet_test.cpp`](../../../../../../tests/esp32/wifi_mac_packet_test.cpp);
its log starts with `WifiMacPacketTest C5`. The sequence and the acceptance
are those of the C6 test. C5 register findings are in
[register-notes.md](register-notes.md).

Not yet run on a C5 board. It is the first Wi-Fi test to run on one.

## Build and run

1. From the repository root run
   `python3 Installer/install_esp32_ble.py --target esp32c5`. The project
   links `libphy.a` and the ROM maps of `external/esp32-ble/esp32c5`.
2. [src/board.h](src/board.h) sets the 48 MHz crystal of the ESP32-C5
   modules. For a 40 MHz board set 40000000 in `MCU_OSC`.
3. Build the `IOsonata_ESP32C5` library, import `ioc` as the managed
   `WifiMacPacketTest` project and build it in the same configuration.
4. Flash `WifiMacPacketTest.bin` at offset `0x0` with the C5 Direct Boot
   procedure.
5. Open UART0 at 1000000 baud, 8N1 (adapter RX to GPIO4, adapter TX to GPIO5)
   and power the board off and on near an access point on 2.4 GHz, channel 1
   to 11, that allows the 1 Mbps rate.
6. Capture the log through `PACKET BLOCK ...`. Allow about 40 seconds.

Set `WIFI_MAC_TEST_CHANNEL` in [src/board.h](src/board.h) to the channel of a
known access point to shorten the scan.

## Checks without a board

```sh
python3 tests/esp32/test_wifi_mac_packet_format.py --sanitize
python3 tests/esp32/run_wifi_mac_packet.py <Debug and Release WifiMacPacketTest.elf>
python3 tests/esp32/run_wifi_mac_tx.py <Debug and Release WifiMacPacketTest.elf>
```

The first tests the frame encoder and the receive parsers on the host. The
others run the built images on an RV32 emulator with a register and DMA model
of the C5; they do not exercise the radio.
