# Thingy:91 X HCI relay and USB console

This self-contained IOsonata application runs on the nRF5340 application
core. It forwards the nRF9151's UART H:4 packets to the existing
HciController network-core IPC transport. The separate nRF9151 console
continues to work through one USB CDC port.

The BLE host and connection handling remain on the nRF9151. This relay
does not initialize a second BLE host, send its own HCI commands, or manage
connection handles. It uses `BtHciH4`, the existing `IpcIntrf` packet format,
`UART`, `UsbdCdc` and the normal application event queue. No RTOS is required
by the relay. HciController retains its existing network-core project.

## Firmware and wiring

All three images are needed for BleLteGateway on Thingy:91 X:

| Processor | Image | Role |
| --- | --- | --- |
| nRF9151 | IOsonata `BleLteGateway`, `BOARD=THINGY91X` | BLE host, local PMIC initialization before LTE, UDP forwarding |
| nRF5340 application core | This `HciUartIpcRelay` | UART1 H:4 to IPC, UART0 to USB CDC, RF front-end enable |
| nRF5340 network core | [HciController `nRF5340_Net`](https://github.com/IOsonata/HciController/tree/2769ada0dedeac4238a44b9ee9077d102180ada0/nRF5340_Net), `BOARD=THINGY91X_NRF5340` | BLE controller; owns and formats the IPC rings |

Directions in this table are relative to the nRF5340:

| Function | nRF5340 | nRF9151 | Setting |
| --- | --- | --- | --- |
| HCI UART1 RX / TX | P1.06 / P1.08 | UART1 TX P0.05 / RX P0.04 | 1000000 baud, 8-N-1, no flow control |
| Console UART0 RX / TX | P1.04 / P0.29 | UART0 TX P0.01 / RX P0.00 | Initially 115200 baud, 8-N-1, no flow control |
| Short-range RF enable | P0.18 | - | Active low before starting the network core |
| Shared IPC RAM | `0x20070000`, 64 KiB reserved | - | Network core owns rings; application attaches |
| IPC channels | TX 1 / RX 0 | - | Network core TX 0 / RX 1 |

The pin map and clock selection are in `src/board.h`. Both UARTs stay on
the application core. The existing MCU IPC driver opens shared RAM access
and releases the network core. The relay holds LFCLK before that release.
It checks the `ipc0` linker reservation and the controller's packet-slot
geometry rather than formatting the region itself.

PMIC initialization remains in the nRF9151 example. This application does
not configure the nPM1300, nPM6001, sensor rails or modem antenna settings.

## Build and program

1. Use IOsonata `bringup_wildthing51`. Import
   `ARM/Nordic/nRF53/nRF5340_App/lib/ioc` and this example's `ioc` directory
   into IOcomposer/Eclipse Embedded CDT.
2. Clean and rebuild `IOsonata_nRF5340_App`, then `HciUartIpcRelay`, with
   matching Debug or Release configurations. The relay uses the existing
   IOsonata USB stack and shared Nordic USBD driver through the application-core
   library, with nRF5340 USBREGULATOR handling.
3. Build HciController `nRF5340_Net/ioc` for `THINGY91X_NRF5340`, using its
   matching IOsonata network-core and TaktOS libraries as documented there.
   Its current managed project selects **one central connection**. For an
   initial test, set `GATEWAY_GATT_MAX_PEERS=1` in the nRF9151 gateway. To test
   two peers, replace the controller project's `HCI_SDC_CENTRAL_COUNT=1`
   with `HCI_SDC_CENTRAL_COUNT=2` in both configurations and verify the
   network-core RAM usage in the resulting link map. Do not add a duplicate
   definition or assume the larger SDC allocation fits before linking.
4. Program both nRF5340 cores through SWD, then the nRF9151 gateway with
   the board's debug selector in the corresponding position. Preserve the
   working modem configuration and SIM settings. Power-cycle the board
   after programming the firmware set.

The relay is a standalone application-core image using the standard
`gcc_nrf5340_xxaa_application.ld`. It replaces the factory connectivity
bridge on that core. Its USB identity is different and exposes **one**
console port; the former second UART port now carries HCI internally.
It does not provide the factory bridge's USB DFU or other interfaces.
Use SWD to restore or update these standalone images.

The example uses the same demonstration VID/PID as IOsonata's USB examples.
Assign your own USB identity before distributing a product.

## Operation

Open the new `IOsonata Thingy91X Relay` serial port at **115200, 8-N-1**,
with DTR asserted. Reset the nRF9151 if its banner was printed before
flashing the relay. Console bytes received before the terminal opens stay
in the 4096-byte UART RX FIFO. Terminal baud changes affect only UART0;
UART1 HCI remains fixed at 1000000 baud. Parity and stop-bit changes are not
applied, following the existing UART-to-USB bridge example.

The relay writes no banner or diagnostic text into either forwarded link.
The expected USB output is the nRF9151 example's own output. It keeps
working with LTE-only examples such as LteUdp or LteAtClient as well.

Packets and console bytes are retained until the next interface accepts
them. IPC and UART transmit-ready events resume blocked work. Each queued
callback performs at most four forwarding passes, then yields to USB and
other events. Delayed controller startup and a temporarily full application
queue are handled through `AppCheckStatus`; `AppRun` and `AppWait` are
unchanged. No periodic polling timer is used.

The hardware UART links have no RTS/CTS. Fixed queues absorb finite bursts;
they cannot prevent loss if a sender overruns them indefinitely. This is
an H:4 transport, without retransmission. The existing H4 receive bound is
260 bytes excluding the type byte, covering standard LE command, event
and 251-byte ACL payloads. Controller-to-host IPC packets retain the full
272-byte IPC bound. Larger host-to-controller ISO packets are outside this
gateway example's configured H4 bound.

## Validation

nRF5340 USB was already implemented and hardware-tested before this example
(maintainer-confirmed). Its existing validation is retained.

Relay commit [9f62b53](https://github.com/IOsonata/IOsonata/commit/9f62b530afc640d20568b5128a4b16f9f24dfa90)
also changed USB project links and nRF5340 register handling in the shared Nordic
driver, and added a USBREGULATOR interrupt source. These
changes belong to the relay revision's review and integration checks; they do
not establish that nRF5340 USB support was previously missing.

From the IOsonata root:

```sh
python3 tests/nordic/run_hci_uart_ipc_relay.py
python3 tests/usb/nrf53_usb_test.py
python3 tests/usb/nrf53_usb_test.py --mdk ../external/nrfx/bsp/stable/mdk
```

Host validation on 2027-01-02 passed at O0/O2 with AddressSanitizer and
UndefinedBehaviorSanitizer. The test runs the actual relay with production
H4, IPC, CDC, USB core and event-queue code; hardware UART and USB endpoints
are supplied by the test. It covers fragmented input, packet ordering,
IPC/UART/USB congestion, delayed IPC startup, malformed controller packets,
queue refusal, boot-banner retention, baud isolation and USB reattachment.
LeakSanitizer was disabled because the execution host uses ptrace.

The regulator interrupt test passed. The shared USBD, ISO and regulator
sources also passed host syntax compilation against Nordic nrfx v4.0.0's
real nRF5340 MDK register declarations. Existing nRF52 USB lifecycle,
cable, control-event, suspend, DMA and endpoint regression tests passed.
Managed project links and matching Debug/Release library selection passed.

An ARM firmware link and the following new integration checks remain to be
recorded on the board for this relay revision; earlier Thingy:91 X and nRF5340
USB validation remains valid:

1. Confirm USB enumeration and the nRF9151 console after cold boot, terminal
   close/reopen and cable unplug/replug with the battery connected.
2. Confirm HCI controller initialization, scanning and TPHSensorTag
   advertisement forwarding to the UDP server.
3. Confirm GATT discovery and notifications using UartBleDemo or BlueIOThingy,
   followed by disconnect, pending-connection cancellation and reconnection.
4. Keep console traffic active during repeated BLE-to-LTE sends. Check for
   UART overflow, H4 drops and unexpected resets; test two peers only with
   matching controller resources.

For wiring references and the gateway test sequence, see the
[Thingy:91 X guide](../../../../../../docs/thingy91x-bringup.md).
