# Thingy:91 X UART-to-IPC integration

This nRF5340 application-core example uses HciController's existing UART
H:4-to-packet routing. `HciControllerInit()` receives `BtHciIpcIntrf::Data()`
as its controller interface. The BLE host stays on the nRF9151 and the
radio controller stays on the nRF5340 network core.

The managed project links these existing HciController sources unchanged:

- `hci_controller.cpp`, `hci_intrf_transport.cpp` and `hci_h4.cpp` for routing;
- `hci_host_uart.cpp` for the HCI UART;
- `hci_host_usb.cpp` and `usb_descriptors.c` for the existing USB console;
- `hci_taktos.cpp` and `hci_trace.cpp` for the existing worker and diagnostics.

There is no separate console or packet forwarder in this example. The local
source initializes the board and selects the IPC `DeviceIntrf`. It does not
initialize a local SDC or change HciController, the BLE stack, USB drivers,
generic USB code, `AppRun` or `AppWait`.

## Firmware and wiring

All three images are needed for BleLteGateway on Thingy:91 X:

| Processor | Image | Role |
| --- | --- | --- |
| nRF9151 | IOsonata `BleLteGateway`, `BOARD=THINGY91X` | BLE host, local PMIC initialization before LTE, UDP forwarding |
| nRF5340 application core | `HciUartIpcRelay` integration | UART1 H:4 to IPC, UART0 to USB CDC, RF front-end enable |
| nRF5340 network core | [HciController `nRF5340_Net`](https://github.com/IOsonata/HciController/tree/2769ada0dedeac4238a44b9ee9077d102180ada0/nRF5340_Net), `BOARD=THINGY91X_NRF5340` | BLE controller; owns and formats the IPC rings |

Directions in this table are relative to the nRF5340:

| Function | nRF5340 | nRF9151 | Setting |
| --- | --- | --- | --- |
| HCI UART1 RX / TX | P1.06 / P1.08 | UART1 TX P0.05 / RX P0.04 | 1000000 baud, 8-N-1, no flow control |
| Console UART0 RX / TX | P1.04 / P0.29 | UART0 TX P0.01 / RX P0.00 | Initially 115200 baud, 8-N-1, no flow control |
| Short-range RF enable | P0.18 | - | Active low before starting the network core |
| Shared IPC RAM | `0x20070000`, 64 KiB reserved | - | Network core owns rings; application attaches |
| IPC channels | TX 1 / RX 0 | - | Network core TX 0 / RX 1 |

The pin map is in `src/board.h`. The existing MCU IPC driver grants shared
RAM access and releases the network core; the example holds LFCLK first.
Only the network core formats the rings. PMIC initialization remains in the
nRF9151 example, before modem startup.

## Build and program

Keep IOsonata, HciController and TaktOS as sibling repositories. This project
was checked against HciController `2769ada0dedeac4238a44b9ee9077d102180ada0`.
The source links refer directly to that repository; no HciController source
is copied into IOsonata.

1. Use IOsonata `bringup_wildthing51`. Import this example's `ioc` directory
   into IOcomposer/Eclipse Embedded CDT.
2. Use matching `IOsonata_nRF5340_App` and `TaktOS_M33` libraries. Debug uses
   TaktOS `ARM/cm33/ioc/Debug_FPU`; Release uses `Release_FPU`. The existing
   `HciApp_t` header also needs `external/sdk-nrfxlib/softdevice_controller/include`;
   the application core does not link or initialize a local SDC.
3. Build the application-core example and HciController `nRF5340_Net/ioc`
   with `BOARD=THINGY91X_NRF5340`. The network-core configuration currently
   has one central link: start with `GATEWAY_GATT_MAX_PEERS=1` on nRF9151.
   For two peers, set `HCI_SDC_CENTRAL_COUNT=2` on the controller and check
   its linked RAM use first.
4. Program both nRF5340 cores and the nRF9151 gateway through SWD, then
   power-cycle. Keep the working modem configuration and SIM settings.

The application-core library now links the existing generic USB classes,
`usb_nrf5x.cpp`, `usb_nrf5x_iso.cpp` and the nRF5340 regulator interrupt file
`usb_nrf53.cpp`. The controller API remains `UsbCtrlr`. Generic USB and
HciController implementations are unchanged. The duplicate console remains
removed; the existing `hci_host_usb.cpp` supplies both CDC ports.

Debug and Release use IOsonata's existing startup system-call stubs. Debug
no longer links `nosys` stubs ahead of the IOsonata library. Rebuild the
library before the example in the matching configuration.

## Operation

The existing HciController USB module provides two CDC ports in this mode:

| CDC port | Use |
| --- | --- |
| First | HciController diagnostics |
| Second | nRF9151 console through UART0 |

Open the second port at **115200 baud, 8-N-1**, with DTR asserted. USB retains
HciController's existing product identity and descriptors. Terminal baud
changes apply to UART0 only; HCI UART1 stays at 1000000 baud. No HCI or log
text is mixed into the nRF9151 console.

The existing HciController worker processes transport events and retains its
5 ms USB retry interval. This also services queued console bytes and packets
waiting for IPC or UART room. Packet framing and retry remain in the existing
HciController transport and IOsonata IPC implementations. There is no new
application event queue or polling timer implementation.

The UART links have no RTS/CTS; queues absorb finite bursts only. The IPC
packet limit remains `BT_HCI_IPC_PKT_MAXLEN`. This example does not change
that limit or the network controller's configured resources.

## Validation

From the IOsonata root, with the HciController checkout alongside it:

```sh
python3 tests/nordic/run_hci_uart_ipc_relay.py
```

Set `HCI_CONTROLLER_ROOT` if the checkout is elsewhere. The host test uses
the actual example initialization, unchanged HciController UART/USB/routing
sources and IOsonata IPC/USB code, with simulated UART and USB hardware.
It checks delayed IPC ownership, fragmented H:4, bursts, packet order,
malformed packet rejection, UART backpressure, concurrent console traffic,
console close/reopen and baud-rate isolation. Worker service passes are
simulated; this is not a TaktOS scheduling or nRF5340 hardware test.

Host checks on 2027-01-02 passed at O0 and O2 with AddressSanitizer and
UndefinedBehaviorSanitizer. Alignment checking is disabled for 64-bit host
pointers in the target-word-aligned CFifo records. Leak checking was disabled
in this ptrace-based execution environment. Source links and matching
Debug/Release IOsonata/TaktOS paths also passed inspection.

On 2027-01-02, the nRF5340 application-core library and this example passed
Eclipse Embedded CDT managed builds in Debug and Release with GNU Arm
15.2.1. The existing HciController sources were checked against `2769ada0`;
TaktOS `86002a6` was built in matching Debug_FPU/Release_FPU configurations.
The [USB restoration record](../../../../../../docs/thingy91x-bringup.md#nrf5340-usb-restoration-2027-01-02)
contains image sizes, target tests and remaining board checks.

A board check of this particular UART-to-IPC integration remains pending.
Earlier Thingy:91 X and nRF5340 USB hardware validation stands.

For the gateway test sequence, see the
[Thingy:91 X guide](../../../../../../docs/thingy91x-bringup.md). Use
TPHSensorTag advertisements and UartBleDemo or BlueIOThingy notifications,
then check disconnect, cancellation and reconnect while the console is active.
