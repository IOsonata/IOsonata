# nRF7120 DK Wi-Fi scan

[WifiScan](ioc/) runs one passive scan on 2.4 and 5 GHz, prints up to 32
access points on the UART and stops both Wi-Fi cores. The
[application](../../../../../../exemples/net/wifi_scan.cpp) uses
`Wifi::Scan()` and `WIFI_EVT_SCAN_DONE`. It needs no network credentials.
[board.h](src/board.h) selects the world regulatory domain (`00`).

## Build

1. Set up the nRF7120x library dependencies, including lwIP 2.2.0 in
   `external/lwip` beside the IOsonata checkout. From the IOsonata root,
   install the five Nordic firmware interface headers.

   ```sh
   python3 Installer/install_nrf71_wifi.py
   ```

   To use an existing Nordic checkout, run
   `python3 Installer/install_nrf71_wifi.py --sdk-nrf /path/to/sdk-nrf`.
   The [installer](../../../../../../Installer/install_nrf71_wifi.py) checks
   the files against [sdk-nrf 2afeec80](https://github.com/nrfconnect/sdk-nrf/tree/2afeec80350b7c90b99abee0e3b1f60c7aebbeda/drivers/wifi/nrf71/inc/common/fw_if)
   and places them in `external/nrf71_wifi/common/fw_if` beside IOsonata.
   Only Wi-Fi projects need these headers. The application uses the ROM
   firmware and runs bare metal.

2. Import the [library](../../lib/ioc/) and [WifiScan](ioc/) projects
   into IOcomposer. Both default to `NRF7120E_XXAA`. For nRF7120 change it
   to `NRF7120_XXAA` in the C and C++ settings of both projects in Debug
   and Release. Keep `NRF_APPLICATION`.
3. Clean and rebuild the library after installing the headers. Build
   WifiScan with the same configuration. Use Release for the board check.

## Before flashing

On startup the [driver](../../../src/wifi_ipc_nrf71.cpp) programs the
Wi-Fi configuration in WICR page 0. **These settings persist across
resets.** They select the LMAC and UMAC ROM images and entry points, the
mailboxes, spare RAM and voltage and temperature buffer. The driver skips
unchanged words and refuses a different firmware image or entry point.
A board using the same ROM with a different shared memory layout will
receive the IOsonata buffer addresses.

The linker reserves 64 KiB of RAM2 at `0x200C0000` through `0x200CFFFF`
when the Wi-Fi driver is linked. The driver uses BELLBOARD interrupt group
0, event 0, and GRTC compares 14 and 15 with interrupts 4 and 5. P0.05
selects the antenna. MPSL controls P0.05 during BLE events. Starting or
restarting Wi-Fi leaves that selection in place until MPSL releases it.
Parts affected by erratum 159 also use P0.09 for the antenna switch supply.

## Board check

1. Open the first DK virtual COM port at 1000000 baud, 8N1, no flow
   control. UARTE20 uses P1.00 for TX and P1.01 for RX.
2. Flash WifiScan and reset the board. Look for `WifiScan`, `Scanning`,
   `Scan complete, N APs` and `Wi-Fi stopped`.
3. Compare the BSSID, channel and SSID with known access points on each
   band. Each row also gives RSSI and the numeric
   [WIFI_SECURITY](../../../../../../include/net/wifi.h) value. Reset
   the board to repeat the scan.

The first error number identifies the failed operation. A separate
`CloseError` of 3 means the driver still owns the buffers and the caller
can retry `Close()`.

| Error | Operation |
| --- | --- |
| 1 | Shared RAM or peripheral access |
| 2 | WICR permissions, ROM selection or write verification |
| 3 | Wi-Fi core reset |
| 4 | Mailbox handshake |
| 5 | Firmware message or command buffer |
| 6 | Firmware initialization |
| 7 | Receive buffers or station interface setup |
| 8 | Scan in progress or results still waiting |
| 9 | Configuration, device address or GRTC startup |
| 10 | Scan aborted or invalid result list |

## Register tests

Build both configurations, then run the [test](../../../../../../tests/nordic/run_nrf71_wifi.py)
from the IOsonata root. Use `--part nrf7120` for images built for nRF7120.

```sh
python3 -m pip install 'unicorn>=2,<3' pyelftools
python3 tests/nordic/run_nrf71_wifi.py --part nrf7120e
```

The test runs the application ELF files with simulated firmware replies.
It checks startup, mailbox wrap over 140 scans per build, queue retry,
receive buffer return, invalid replies, timeouts and restart. It also
checks P0.05 with GPIO and BLE antenna control selected. Debug and Release
passed on the model for both parts. ROM execution, reception on both bands
and simultaneous BLE and Wi-Fi operation still need a DK.
See [nRF71 Wi-Fi](../../../../../../docs/networking.md#nrf71-wi-fi)
for the station driver status.

For WPA2-Personal, DHCP and a ping test, see
[WifiStationDemo](../WifiStationDemo/README.md).
