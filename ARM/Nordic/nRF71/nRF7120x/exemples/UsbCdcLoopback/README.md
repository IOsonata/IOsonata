# nRF7120 DK USB device examples

[UsbCdcLoopback](ioc/) echoes data on the target USB port. The nRF7120 and
nRF7120E use the same USBHS controller. It negotiates high speed or full
speed with the host.

## Build and connect

1. In IOcomposer, import the [nRF7120x library](../../lib/ioc/) and the
   [loopback project](ioc/). Close any projects with the same names.
2. The default target is `NRF7120E_XXAA`. For nRF7120, replace that symbol
   with `NRF7120_XXAA` in the C and C++ preprocessor settings of both projects
   for each configuration you use. Keep `NRF_APPLICATION` defined.
3. Build the library first, then the example. Use Debug for both or Release
   for both. Program the target over SWD.
4. Connect a data cable to the target USB connector. Select the new CDC port.
   The DK debugger's virtual COM port carries UART traffic.

## CDC loopback check

Install pyserial in a Python environment. Run the
[packet boundary test](../../../../../../Python/usb_cdc_packet_boundary.py)
from the IOsonata directory. Replace the port name with the one assigned
by the host.

```sh
python3 -m pip install pyserial
port=/dev/cu.usbmodem14201
python3 Python/usb_cdc_packet_boundary.py --port "$port" --mps 512 --repeat 100
```

Check the negotiated speed on the host. The `--mps` option selects payload
lengths for the test. It does not change the bus speed.

| Bus speed | Option | Payload lengths in bytes | Expected result for 100 cycles |
|---|---|---|---|
| High speed | `--mps 512` | 1, 7, 511, 512, 513, 1023, 1024, 1025 | 800 cases, 461600 bytes, PASS |
| Full speed | `--mps 64` (default) | 1, 7, 63, 64, 65, 127, 128, 129 | 800 cases, 58400 bytes, PASS |

Repeat with the cable connected at reset and with the cable connected
after startup. Keep the DK powered through the debugger for the unplug
test. Unplug and reconnect the target cable, reopen the CDC port and repeat
the test. Check the echo again after host suspend and resume.

## Other projects

The [USB user guide](../../../../../../docs/usb-user-guide.md) lists the host
programs for each class. Use the same library configuration as above.

| Project | Board check |
|---|---|
| [UsbCdcPrbsTx](../UsbCdcPrbsTx/ioc/) | Check the CDC data stream for sequence errors. |
| [UsbDualCdcStress](../UsbDualCdcStress/ioc/) | Run CDC loopback and the data stream at the same time. |
| [UsbCustomBulkLoopback](../UsbCustomBulkLoopback/ioc/) | Check vendor bulk transfers in both directions. |
| [UsbHidLoopback](../UsbHidLoopback/ioc/) | Send and read back HID reports. |
| [UsbHidKeyboard](../UsbHidKeyboard/ioc/) | Press P4.00 for A and P4.01 for Caps Lock. LED1 on P4.08 is active high and follows the host Caps Lock report. |
| [UsbIntLoopback](../UsbIntLoopback/ioc/) | Check interrupt transfers in both directions. |
| [UsbIsoLoopback](../UsbIsoLoopback/ioc/) | Select the streaming alternate setting and check isochronous transfers. |
| [UsbMscRamDisk](../UsbMscRamDisk/ioc/) | Write a file, read it back and eject the disk. Reset clears the RAM disk. |
| [UartUsbBridge](../UartUsbBridge/ioc/) | Send data between the target CDC port and the first debugger virtual COM port. |
| [UsbComboStress](../UsbComboStress/ioc/) | Run both CDC ports, HID, interrupt and isochronous transfers together. |
| [UsbCdcLoopbackTaktOS](../UsbCdcLoopbackTaktOS/ioc/) | Repeat the CDC check with the USB service thread running. |
| [UsbComboStressTaktOS](../UsbComboStressTaktOS/ioc/) | Repeat the composite test with TaktOS. |

The [UART bridge](../UartUsbBridge/src/board.h) uses UARTE20 on P1.00 (TX)
and P1.01 (RX). It starts at 1000000 baud, 8N1, without flow control. The
UART rate follows the line coding set by the CDC host.

For the two TaktOS projects, place [TaktOS](https://github.com/IOsonata/TaktOS)
beside IOsonata. Import `TaktOS/ARM/cm33/ioc`. Build `Debug_FPU` for Debug
or `Release_FPU` for Release before building the example.

## Register tests

Build all 13 projects in Debug and Release for the selected part. Install
Unicorn 2 and pyelftools, then run the [USB register tests](../../../../../../tests/nordic/run_nrf71_usb.py)
from the IOsonata directory.

```sh
python3 -m pip install 'unicorn>=2,<3' pyelftools
python3 tests/nordic/run_nrf71_usb.py --part nrf7120e
```

Use `--part nrf7120` with the nRF7120 builds. The tests run the compiled
images and simulate VREGUSB, the PHY clock and endpoint interrupts. They
check cable changes, clock timeout and recovery, device configuration,
CDC loopback at both speeds, keyboard LED reports, UART setup and TaktOS
USB thread startup.

Board checks are pending for PHY startup and speed negotiation, cable and
power changes, class transfers, isochronous timing and TaktOS scheduling.
