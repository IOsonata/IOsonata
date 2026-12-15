# BleSecurityDemo for nRF54L15

Import the [library](../../lib/ioc/) and [demo](ioc/) as existing Eclipse
CDT projects. Build the library first, then the demo with the same
configuration. Both stacks use the [shared security example](../../../../../../exemples/bluetooth/ble_security_demo.cpp).

| Stack | Library and demo configurations | Bond storage (NVM0) |
| --- | --- | --- |
| S145 | `Debug`, `Release` | `0x158800` through `0x1597FF` |
| SDC with MPSL | `Debug_SDC`, `Release_SDC` | `0x17A000` through `0x17CFFF` |

**Switching stacks on one board:** The SDC bond region overlaps the S145
SoftDevice image. SDC storage operations can overwrite that image. Restore
the matching nRF54L15 S145 SoftDevice when returning to S145. SDC links
the controller into the application. Treat the two builds as separate
pairing tests and remove the previous pairing on the central when switching.

The default board is IBK-NRF54L15. Its UART uses P0.00 for RX and P0.01
for TX. For the nRF54L15 DK, select `NORDIC_DK` in [board.h](src/board.h).

1. Open the UART at 1000000 baud, 8N1, no flow control. Reset the board.
2. Connect to `BLESec`. Confirm on both devices only when the six digits
   match. Type `y` to accept or `n` to reject on the board.
3. After `BLE link secured`, enable UART notifications and exchange data
   in both directions. Power cycle and verify encrypted reconnection
   without another comparison.
4. Press Ctrl-] to list saved bonds. To forget an offline peer, type its
   slot label (for example `s1`), press Enter, verify the address and
   press `d`. Esc cancels. Wait for the deletion message before reset.

For an ESP32-C6 central, use [UartBleCentralDemo](../../../../../../tests/esp32/BleRadioTest.md#secure-central-with-blesecuritydemo)
with `Debug_Secure` or `Release_Secure`. Build the C6 library in `Debug`
or `Release`, respectively. The open configurations target `UARTDemo`.
