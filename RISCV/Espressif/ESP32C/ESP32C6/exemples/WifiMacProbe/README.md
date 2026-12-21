# WifiMacProbe - ESP32-C6

Startup probe for the C6 radio without any packet traffic: it calibrates the
PHY and requests MAC ready. It was the first step of the open MAC work and is
kept as a quick check of clocks, PHY and the ready handshake on a board. The
source is [`wifi_mac_probe.cpp`](../../../../../../tests/esp32/wifi_mac_probe.cpp).

## Build and run

1. From the repository root run `python3 Installer/install_esp32_ble.py`. The
   project links `libphy.a` and the ROM maps of `external/esp32-ble/esp32c6`.
2. Build the `ESP32C6/lib/ioc` library in IOcomposer, then import this `ioc`
   directory and build `WifiMacProbe` in the same configuration.
3. Connect a 3.3 V UART adapter: GPIO16 TX, GPIO17 RX, ground. Open the console
   at 1000000 baud, 8N1. The project uses UART0, not USB.
4. Flash the `.bin` at offset `0x0` with the C6 Direct Boot procedure, then
   power the board off and on. No SSID, password or console command is needed.

## What it does

1. Prints the chip revision, CPU clock, CPU interrupt enable and factory MAC
   address.
2. Requests the high-frequency and Wi-Fi clocks, resets the MAC and records
   selected MAC registers.
3. Calls `Esp32PhyCalibrate()` for a full calibration.
4. Sets bit 1 at `0x600A4DDC`, the ready request, and polls bit 0 for about
   100 ms.
5. Prints the registers, resets the MAC, releases the clocks and the PHY and
   checks that the CPU clock and interrupt enable are unchanged.
6. Prints `STARTUP PROBE PASS` or `STARTUP PROBE FAIL`.

It starts no DMA, no MAC interrupt, no channel selection and no transmission.
Packet reception and transmission are tested by
[WifiMacPacketTest](../WifiMacPacketTest/README.md).

## Check of the built images

```sh
python3 tests/esp32/check_wifi_mac_probe.py \
  RISCV/Espressif/ESP32C/ESP32C6/exemples/WifiMacProbe/ioc/Debug/WifiMacProbe.elf \
  RISCV/Espressif/ESP32C/ESP32C6/exemples/WifiMacProbe/ioc/Release/WifiMacProbe.elf
```
