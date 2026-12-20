# Bluetooth User Guide

Use this guide to build BLE applications with IOsonata 0.13. It covers the
application API, GATT data paths, security, memory configuration and examples.
See [Bluetooth architecture](architecture/bluetooth.md) for the host,
controller and port boundaries.

For nRF52840/S140 recovery and OTA, see the [Firmware Update User Guide](dfu-user-guide.md).

## Choose the target and stack first

Build the MCU library and application with matching stack configurations.
A generic header declaring a feature does not mean every controller or vendor
host supports it.

| Configuration family | Host implementation | Starting point |
|---|---|---|
| Nordic SDC | IOsonata HCI host (`bt_app_hci.cpp`) above the SoftDevice Controller linked into the image | Matching `Debug_SDC` or `Release_SDC` project |
| MCU without a radio (nRF91, STM32, ...) | The same IOsonata HCI host, HCI over UART to an nRF5x running HciController | nRF9160 or nRF91x1 library, see [HCI host over a link](#hci-host-over-a-link) |
| nRF5340 application core | The same IOsonata HCI host, HCI over the IPC rings to HciController on the network core | nRF5340_App library and examples, see [HCI host over a link](#hci-host-over-a-link) |
| nRF52 SoftDevice | Nordic host/controller, adapted by IOsonata | Selected target's SoftDevice configuration |
| nRF54 bare-metal SDK / S145 | Nordic host/controller, adapted by IOsonata | Selected nRF54 project's non-SDC configuration |
| STM32WBA | ST vendor stack through the IOsonata port | Inspect the target project and vendor dependencies |
| ESP32-C6 | The same IOsonata HCI host above Espressif's controller library linked into the image, bare metal without ESP-IDF or FreeRTOS | ESP32C6 library and examples; install the controller archives first, see [ESP32-C6 Bluetooth](../tests/esp32/BleRadioTest.md) |

SDC and SoftDevice are different stack arrangements. Do not combine their
libraries, memory layouts or initialization code. On STM32WBA65I-DK1,
Numeric Comparison, encrypted transfer and bonded reconnect after reset have
recorded hardware results. See [WBA security integration](../ARM/ST/STM32WBAxx/SECURITY.md)
and [Supported Targets](supported-targets.md) for their scope and remaining limits.
On ESP32-C6, advertising, a peripheral serving two centrals at once,
scanning, central connection, numeric comparison pairing and encrypted
reconnection with two bonded peers have recorded hardware results.
Controller sleep awaits board validation. The C6 NVM stores bond keys in
plaintext and refuses to start when flash encryption is active.

In IOcomposer, open the target's `ioc/` directory, build its matching MCU
library, then clean-build, flash and run the application. Keep pins and board
wiring in `board.h`. See [Getting Started](getting-started.md).

## Pick an example

These project names exist under
[the nRF52840 examples](../ARM/Nordic/nRF52/nRF52840/exemples).
Other MCU directories provide their own subsets.

| Task | Shared source | Project |
|---|---|---|
| Broadcast manufacturer data | [ble_advertiser.cpp](../exemples/bluetooth/ble_advertiser.cpp) | BleAdvertiser/ioc |
| Scan advertising reports | [ble_central_scan.cpp](../exemples/bluetooth/ble_central_scan.cpp) | BleCentralScanDemo/ioc |
| Peripheral GATT and pairing UI | [uart_ble.cpp](../exemples/bluetooth/uart_ble.cpp) | UartBleDemo/ioc |
| Central connection and discovery | [uart_ble_central.cpp](../exemples/bluetooth/uart_ble_central.cpp) | UartBleCentralDemo/ioc |
| GATT through DeviceIntrf | [bleintrf_prbs_tx.cpp](../exemples/bluetooth/bleintrf_prbs_tx.cpp) | BleIntrfPrbsTx/ioc |
| Periodic advertising | [ble_periodic_advertiser.cpp](../exemples/bluetooth/ble_periodic_advertiser.cpp) | BlePeriodicAdvertiser/ioc |
| Periodic synchronization | [ble_periodic_sync.cpp](../exemples/bluetooth/ble_periodic_sync.cpp) | BlePeriodicSync/ioc |
| TaktOS integration | [uart_ble_taktos.cpp](../exemples/bluetooth/uart_ble_taktos.cpp) | UartBleTaktOS/ioc |

The periodic projects use SDC configurations. Use the paired advertiser and
synchronizer on two boards to exercise periodic traffic. Read each example's
board and console setup before substituting hardware.

## Application lifecycle

Keep `BtAppCfg_t`, its referenced data, service definitions and buffers alive
for the application lifetime. The target port owns stack startup and event
processing. With a complete static `s_BtAppCfg` from the selected example,
the bare-metal entry sequence is:

```cpp
#include "app_evt_handler.h"
#include "bluetooth/bt_app.h"

// After board initialization and with s_BtAppCfg defined:
static int RunBluetooth()
{
	if (!BtAppInit(&s_BtAppCfg))
	{
		return -1;
	}
	AppRun();
	return 0;
}
```

`AppRun()` is the bare-metal main loop of the application, shared by every
subsystem. It runs the application event queue, first in first out, and
waits for the next interrupt when it is empty. The Bluetooth stack queues its
deferred work there through `BtEvtQue()`; its first queued event starts
advertising for broadcaster/peripheral roles. Put ongoing work in the
existing callbacks, timers or application events (`AppEvtHandlerQue()`). An
application with its own loop calls `AppEvtHandlerExec()` in it instead.

Use `BtAppInitUserServices()` to add services and `BtAppInitUserData()` for
application initialization, including explicit security initialization.
The current Nordic and ST implementations call the service hook before the
user-data hook; do not depend on the contrary ordering in the older header
comment. Hooks return void, so retain and check application-specific setup
failures before entering the run loop.

Use public state queries and connection handles. Port implementation state is
private to its source files and is not accessible to applications.

## Roles, advertising and scanning

`Role` selects broadcaster, observer, peripheral, central or mixed behavior.
The link-count field names describe the remote devices:

- `PeriphDevMax`: peripherals this device connects to as a central.
- `CentralDevMax`: centrals this device serves as a peripheral.

Set only the capacities the application needs. On ports with optional
connection support, adding a GATT service or calling `BtGapConnect()` brings
in that support. A connectable peripheral with no service must call
`BtAppConnInit()` from `BtAppInitUserServices()`. This opt-in entry point
is not implemented by every older port.

`BtAppCfg_t` holds the device name, service UUID list, manufacturer data and
advertising settings. `AdvInterval` and connection intervals are in
milliseconds; the public `AdvTimeout` field is in seconds. Some older
examples use a misleading MSEC name/comment for that timeout. Check the
selected port's timeout support rather than copying that label.

`BtAdvEncode()` places records in legacy advertising/scan-response packets
when they fit and selects extended advertising when needed. Extended data
requires controller support; increasing a buffer is not enough to add it.

For scanning:

1. Initialize the application with a central or observer role.
2. Set up `BtGapScanCfg_t` and check `BtAppScanInit()`.
3. Call `BtAppScan()`, then keep the event loop running.
4. Implement `BtAppScanReport()`; return true to continue scanning or false
   to stop.

Copy report data that must outlive the callback. Parse advertising lengths
before reading records. The SDC scan initialization reference also selects
controller scan support at link time.

## Connections and GATT

Use the central example for the sequence of scan, peer selection, connection,
service discovery and notification subscription. A connection request being
accepted does not mean the link is already established.

Use `BtAppEvtConnected(ConnHdl)`, `BtAppEvtDisconnected(ConnHdl)` and
`BtAppEvtSecured(ConnHdl)` for the relevant state transitions.
Use `BtAppDiscoverDevice()` and `BtDeviceDiscovered()` for asynchronous
discovery. Check service/characteristic lookup results before using handles.

Define static `BtGattSrvc_t` and characteristic arrays using the patterns in
[bt_gatt.h](../include/bluetooth/bt_gatt.h) and `uart_ble.cpp`.
Register services with `BtGattSrvcAdd()` in the service hook and check its
return value. Assign the characteristic properties, permissions, maximum
value length and read/write callbacks the application actually needs.

Notification and indication subscriptions are per connection:

- `BtAppNotify()` and `BtAppIndicate()` return the number of links that
  accepted the operation in the shared implementation.
- `BtAppNotifyConn()` and `BtAppIndicateConn()` address one link and return
  a boolean acceptance result.
- An unsubscribed link is skipped. An indication remains outstanding until
  confirmation, so another indication on that link can be refused.
- Acceptance is not an application-level acknowledgement from the peer.

Account for negotiated per-link MTU and characteristic capacity. Configuring
a large `MaxMtu` does not force the peer to negotiate it.

Use `BtAppDisconnectConn()` to select a link and `BtAppDisconnectAll()`
to disconnect all links. The no-argument `BtAppDisconnect()` selects the
first connected link; it is not a broadcast operation.

### Server callbacks for multiple clients

Set `WrConnCB` and `TxCompleteConnCB` on a characteristic when its application
state belongs to a particular connection:

```cpp
void DataWritten(uint16_t ConnHdl, BtChar_t *pChar, uint8_t *pData,
                 int Offset, int Len);
void DataSent(uint16_t ConnHdl, BtChar_t *pChar, int CharIdx);

// Assign before registering the service.
s_Chars[0].WrConnCB = DataWritten;
s_Chars[1].TxCompleteConnCB = DataSent;
```

`WrConnCB` takes precedence over `WrCB`. If it is null, the existing `WrCB`
is called when present. `TxCompleteConnCB` follows the same rule with
`TxCompleteCB`; the two forms are never called together. Existing callback
signatures and characteristic initializers remain valid. The fields were
appended to `BtChar_t`, which changes its size: rebuild the MCU library and
application together. Initialize characteristic structures to zero before
assigning fields at runtime.

The write callback receives the sending link, byte offset and data for a
write request, write command or executed queued write. Consume or copy the
data before returning. `pValue` and `ValueLen` remain shared across links:
a read sees the shared value most recently updated by any link. Applications
such as Mesh Data In that consume write-without-response data in the callback
do not need a per-link characteristic value store.

For notifications, completion reports the link whose transmitted packet group
finished. For indications, it reports the link that sent the ATT confirmation.
`CharIdx` is the characteristic index in the service's `pCharArray`. Notification
completion does not acknowledge application processing at the peer. CCCD state,
MTU, queued writes and pending transmissions remain in their existing per-link
records. `SetNotifCB(pChar, false, ConnHdl)` identifies the disconnected link;
other links keep their subscriptions.

The generic HCI host and Nordic SoftDevice ports carry connection handles
through write and TX completion. STM32WBA writes also carry the handle. Its
current notification-complete event exposes only an attribute handle, and the
port matches it to a pending peer; simultaneous notifications of the same
characteristic on multiple WBA links cannot be reliably attributed. WBA
indication confirmations include the connection handle. This callback addition
does not remove that vendor-event limitation.

For N Mesh Proxy/PB-GATT clients, configure the following resources consistently
in the MCU library and application:

| Resource | Required capacity |
|---|---|
| `BtAppCfg_t.CentralDevMax` | At least N remote centrals served by this peripheral |
| Peer pool | `BT_PEER_POOL_MEMSIZE(N + other links)`, within `BT_DEV_CONN_MAX` |
| `BT_GATT_CCCD_STATE_MAX` | Per link: two Mesh Data Out CCCDs plus other subscribed characteristics |
| `BT_DEV_TXPEND_MAX` | Per link: one group per outstanding notification, plus other pending traffic |

The Voci client table, SAR state and filters belong to Voci. Connectable
advertising restart, service removal and Service Changed are separate work.

## BtIntrf: a GATT data interface

`BtIntrf` derives from `DeviceIntrf` and wraps a service's RX write
characteristic and TX notification characteristic. It shares the C
implementation through `BtDevIntrf_t`; it does not implement another stack.

Configure `BtIntrfCfg_t` with the service, characteristic indices, payload
`PacketSize`, FIFO memory and event callback. Use separate static RX and TX
arrays sized with `BTINTRF_CFIFO_TOTAL_MEMSIZE(packetCount, payloadSize)`
and aligned for `CFifo_t`. The macro includes packet and FIFO metadata.
`PacketSize` must fit the class transfer buffer and TX characteristic.

The small default FIFOs support one owner per direction and a 20-byte payload.
Supply explicit storage for larger packets or multiple instances.

Check the byte count returned by `Tx()` and retain any unaccepted bytes.
`RequestToSend()` checks queue capacity; it does not prove peer delivery.
The current implementation sends to the first subscribed peer. Use the
per-connection GATT API for explicit multi-link routing.

RX is packet-backed: a read consumes one queued packet and copies at most the
requested length. A smaller destination does not preserve the rest for a later
read. Size the receive buffer for the configured packet payload.

Initialization installs the service context, RX write callback and TX
completion callback, clearing the corresponding connection-aware callbacks
on those selected characteristics. Do not overwrite them after initialization. Follow
`bleintrf_prbs_tx.cpp` for the application-facing setup.

## Pairing, security and bond persistence

On the updated ports, setting `SecType` alone does not link/start security.
Call `BtAppSecInit()` from `BtAppInitUserData()` and check its result.
`BtAppInit()` rejects a non-NONE security mode if security was not started.

The security policy is declarative. Configure `BtAppCfg_t.SecType` and
`BtAppCfg_t.SecExchg`, then call `BtAppSecInit()` from
`BtAppInitUserData()`. The library owns pairing, cryptography, SMP replies,
key distribution, bonding and NvmRecord persistence. The application must not
implement an SMP state machine or manually drive protocol transactions.

| Required user interaction | Application hook |
|---|---|
| Numeric Comparison | `int BtAppPairConfirm(uint16_t conn, uint32_t number)` |
| Show six-digit passkey | `bool BtAppPasskeyShow(uint16_t conn, uint32_t passkey)` |
| Obtain six-digit passkey | `uint32_t BtAppPasskeyInput(uint16_t conn)` |
| OOB exchange | Transport supplies data through the existing `BtSmpOob*` API |

`BtAppPairConfirm` returns **1** only if the two displayed numbers match,
**0** to reject, or **-1** if an application UI needs time to respond. After
`-1`, the application uses `BtAppPairDecision(conn, confirmed)` when the
user acts; IOsonata performs the SMP/SoftDevice reply internally. The callback
must never block the Bluetooth event thread. Other interaction hooks also
fail closed if no application input is available; asynchronous passkey input
is not yet offered through the same high-level interface.

The shared `exemples/bluetooth/ble_security_demo.cpp` and the nRF52832
`BleSecurityDemo` project provide an opt-in two-button test UI: BUT1 accepts
matching numbers; BUT2 rejects. Neither button should silently approve a
comparison. `BLE_SECURITY_DISCONNECT_ON_REJECT` is enabled in the nRF52832
example to avoid leaving an S132 peer waiting for its Numeric Comparison
procedure to time out. The example advertises as `BLESec` (distinct from
`UARTDemo`). The plain `UartBleDemo` remains an open-link data bridge.

The [nRF54L15 BleSecurityDemo](../ARM/Nordic/nRF54/nRF54L15/exemples/BleSecurityDemo/README.md)
uses UART confirmation on the IBK-NRF54L15. Select `Debug` or `Release`
for S145 and `Debug_SDC` or `Release_SDC` for SDC. Use the matching library
configuration. The SDC bond region overlaps the S145 image, so restore
the SoftDevice when switching back to S145.

On the ESP32-C6, select UartBleCentralDemo `Debug_Secure` or
`Release_Secure` to connect to `BLESec`. When changing the peripheral
stack on the same board, use Ctrl-] on the central to
[remove the previous bond](../tests/esp32/BleRadioTest.md#forget-one-saved-peer-on-the-secure-central).
Select the saved slot by address, enter its label (for example `s2`),
press Enter and confirm with `d`. Esc cancels. The open configurations
target `UARTDemo` and pass Ctrl-] through as data.

For sensitive services, set the service or characteristic `SecType` as well:
application-level pairing policy alone does not protect an open GATT service.
With `BTGAP_SECTYPE_LESC_MITM`, ATT access requires authenticated LESC
protection; after pairing rejection, the ACL connection may remain established
but protected characteristic access must be denied. Signed-write policies are
unsupported on Nordic S132/S140 SoftDevice and must not be substituted with
an encryption-only policy.

### Persistent bonds

The generic SMP host and Nordic SoftDevice ports use the IOsonata bond
table. BLE owns peer identities, keys and the serialized bond format.
The [bond adapter](../src/bluetooth/bt_smp_bond_nvm.cpp) queues saves and
restores the table at startup. The [bond store](../src/bluetooth/bt_bond_store.cpp)
uses a dedicated [`NvmRecord`](nvm-user-guide.md#nvm-records) instance for
wear leveling and recovery.

Reserve the bond region in the linker script. The port calls
`BtSmpBondNvmInit()` when security is enabled. Keep processing queued events
until pending saves complete before resetting the device. Nordic SoftDevice
builds use IOsonata for bond persistence without Peer Manager or FDS.

Validate reconnect both before and after power cycling, and exercise storage
failure and bond deletion. Keep bond storage separate from firmware and any
USB MSC medium. The small `ble_smp_test.cpp` demo is not a substitute for
persistent-bond validation.

## Periodic advertising and synchronization

The supplied examples use the generic HCI path with SDC. Reserve controller
resources in `BtAppCfg_t` before startup:

- `PeriodicAdvCount` for transmitted trains.
- `PeriodicSyncCount` for received trains.
- `PawrAdvCount` and `PawrSyncCount` only when using supported PAwR features.

Zero reserves no resources. A controller can reject unsupported reservations.

The advertiser first configures an extended, non-connectable,
non-scannable set. After `BtAppInit()`, it calls `BtPadvInit()`,
`BtPadvDataSet()` and `BtPadvStart()`; the first queued Bluetooth event
enables the underlying advertising set once `AppRun()` runs. Follow the example's ordering.

The synchronizer scans extended reports, selects the address and SID, calls
`BtPsyncCreate()`, and handles `BtPsyncEstablished()`, `BtPsyncReport()`
and `BtPsyncLost()`. Allow only one pending create attempt in this pattern.

The periodic interval fields use 1.25 ms units; sync timeout uses 10 ms units.
They do not use the same units as application advertising intervals.
The PAwR example switch additionally requires a controller and board
configuration that reserve response resources.

## USB and BLE in one application

Start with [usb_ble.cpp](../exemples/bluetooth/usb_ble.cpp) and the target's
`UsbBleDemo/ioc` project for a USB CDC/BLE peripheral bridge. For central-role
connection and discovery use `UsbCdcBleCentralDemo`. Build the matching USB-capable
MCU and Bluetooth stack configuration; S145 builds also require its SoftDevice
image and memory layout.

Use one 16-entry AppEvt queue in the bare-metal application and keep it running
for both stacks. Initialize USB and its class objects before `UsbEnable()`;
initialize Bluetooth with `BtAppInit()`. Follow the shared example for callback
ordering and retained data when either link cannot accept a write. USB connection
and BLE connection are independent states. See the [USB guide](usb-user-guide.md).

## Static memory and 0.13 migration

Rebuild the MCU library and application together after public layout changes.
Inspect the map file for linked code and pools rather than treating a
configuration macro as proof that precompiled storage changed.

| Resource | Configuration | Notes |
|---|---|---|
| Peer records | `pPeerPoolMem`, `PeerPoolMemSize` | Size with `BT_PEER_POOL_MEMSIZE(N)`; follow the alignment in `bt_peer.h` |
| Long-write assembly | `pLongWrPoolMem`, `LongWrPoolMemSize` | Split across peer slots; null disables this supplied pool |
| Generic ATT database | `g_BtAttDBMemCfg` | Align for `BtAttDBEntry_t`; registration fails when full |
| Discovery caches | `g_BtDevSrvcCacheCfg` | Reserve for peers whose discovered databases coexist |
| SDC controller pool | `g_BtHciCtlrMemPool` | 8-byte alignment; depends on role, links and periodic resources |
| Application event queue | `g_AppEvtHandlerQueMem`, `AppEvtHandlerInit()` | Owned by the application, not by `BtAppCfg_t`; not linked when `BtEvtQue()` is overridden |

These controls apply where the selected port consumes them; vendor-host
memory can have additional SDK-specific requirements.

The nRF52 application path uses AppEvt as its only deferred-work queue.
`BtAppInit()` does not initialize `app_scheduler`. The nRF52832/840 library
configurations retain interrupt dispatch for SDK SoftDevice, timer and
power-management callbacks. The SDK scheduler remains available to SDK-only
examples that initialize and run it themselves; it does not queue AppEvt work.

An application can override the public weak pool descriptors to replace their
default storage. Include the declaring header and define the descriptor once.
An application-only macro cannot resize an already compiled library array.
`AttDBMemSize` limits the database portion used; it does not allocate memory.

For SDC startup failure, inspect `BtHciCtlrErrorGet()`,
`BtHciCtlrErrorValueGet()` and `BtHciCtlrMemPoolSizeNeeded()`. The needed
size is meaningful only after controller configuration reached that stage.
Do not copy the broadcaster's 2400-byte pool into a connected application
without checking the new requirement.

Omitting security, discovery or connection functionality can remove their
code and storage on the updated ports. Savings are feature- and port-specific.

## HCI transports and USB

HCI separates the host from the controller. An application using the generic
host above an on-chip SDC controller is different from a controller exposed
to an external host over USB.

`BtHciUsb` implements the USB device-side HCI transport, including its SCO
option; it does not enable the generic host's GATT services or SMP by itself.
See [the USB guide](usb-user-guide.md#bluetooth-hci-over-usb).
The maintainer tested the USB transport with HciController; that application
is not supplied as a target project in this repository.

### HCI host over a link

The IOsonata host is one file, `src/bluetooth/bt_app_hci.cpp`, whatever the
controller. The controller is a `BtHciCtlr` (`bluetooth/bt_hci_ctlr.h`), a
`DeviceIntrf`, and the MCU library links the host with one controller port
the way a sensor driver is given an I2C or an SPI:

| Controller port | Controller | Linked by |
|---|---|---|
| `ARM/Nordic/src/bt_hci_ctlr_sdc.cpp` | SoftDevice Controller in the same image, reached by function call | nRF52/nRF53/nRF54 SDC configurations |
| `src/bluetooth/bt_hci_ctlr_uart.cpp` | nRF5x running HciController, H4 over a UART (`BtHciUart`) | nRF91 libraries, any MCU without a radio |
| `src/bluetooth/bt_hci_ctlr_ipc.cpp` | HciController on the other core, packets over the IPC rings (`BtHciIpc`) | nRF5340_App library |

The two link ports share `src/bluetooth/bt_hci_h4_ctlr.cpp`, the port of a
controller behind a `BtHciH4` link; a USB transport will be a third file of
the same shape once the USB stack has host mode. The same `BtAppInit()`,
`AppRun()`, GATT code, `BtAppSecInit()` and Encrypted Advertising Data apply
on every port: the address, the ACL buffer sizes, the AES-128 and random
numbers of SMP and EAD all come from the controller over HCI.

For the UART link the application defines the UART to the controller as
`g_BtHciUartCfg` in a file that includes `bluetooth/bt_hci_uart.h`. Use
hardware flow control and the rate HciController uses. Leave `pRxMem` and
`pTxMem` NULL to take the port's FIFOs, 2 KB RX and 1 KB TX; a TX FIFO given
by the application must hold one whole packet, `BT_HCI_UART_TXFIFO_MIN` bytes.

For the IPC link the shared memory block is declared by the linker script of
the application core (`IPC0`, exported as `__start_ipc0` and `__stop_ipc0`),
at the address and size the HciController network core build expects. The
network core is the owner of the block and is released by the application
core when the link opens. The channels and interrupt priority come from
`g_BtHciCtlrIpcCfg`, a weak default an application using other channels
defines itself.

- `BtAppInit()` sends HCI Reset, retried while the controller starts, then
  reads the LE ACL buffers for fragmentation and credits. It fails when the
  controller does not answer.
- The device address, in this order: the application's own when it defines
  `BtAppStaticAddrGet()` (a provisioned identity, static random); the static
  address of the controller from the I-SYST `Read Static Address` vendor
  command (`BT_HCI_CMD_VS_ISYST_READ_STATIC_ADDR`, which the SDC port and
  HciController answer from the factory address of the part); the public
  address from Read BD_ADDR when the controller has one programmed, used as
  public; else one from the controller's random numbers, kept for the
  session. Read BD_ADDR is never turned into a random address and the
  static address is never advertised as public.
- Crypto: AES-128 and random numbers come over LE Encrypt and LE Rand on
  every controller. A controller with the I-SYST vendor commands
  (HciController, `BT_HCI_CMD_VS_ISYST_*` in `bt_hci.h`) is asked once
  after it starts, and then gives SMP its AES-CMAC and Encrypted Advertising
  Data its AES-CCM in one command per message, and up to 251 random octets
  per command. `BtCryptoCtlrMac()` and `BtCryptoCtlrAead()` are the engines,
  null on a controller without the commands. The same controller serves
  `BtCryptoCtlrHash()` (one-shot SHA-256), `BtCryptoCtlrHmac()` and
  `BtCryptoCtlrSign()` (ECDSA P-256): on an MCU without P-256 of its own,
  hash a firmware image with `CryptoSoftSha256Hash` and give
  `BtCryptoCtlrSign()` to `DfuImgVerify` or `DfuBoot` as the signature
  check. The SDC port answers none of
  the crypto commands: the host next to it has the engines of the part.
- The host has no timer. The SMP and GATT transaction timeouts read
  `BtSmpMsTick()` and `BtGattMsTick()`, which the SDC port defines from its
  low frequency timer and which stay inert (return 0) on a link port unless
  the application defines them from a timer it has. The once a second checks
  of a link run from `BtAppCheckStatus()`.
- Received packets are framed from `BtEvtQue()`, not in the interrupt of the
  link. A command waits for its response in the calling context. Call the
  stack from the context that runs the `BtEvtQue()` work, never from an
  interrupt; with an RTOS, from the Bluetooth task.
- The UART driver drops bytes its RX FIFO cannot hold. There is no HCI
  controller-to-host flow control, so size the RX FIFO for the traffic. The
  IPC rings keep packet boundaries and refuse a full ring instead.

Not available on a link port: the `TxPower` of `BtAppCfg_t`, for which
standard HCI has no command; the controller keeps its own default.

[UartBleDemo](../ARM/Nordic/nRF91/nRF9160/exemples/UartBleDemo) targets the
nRF9160 DK, with the nRF52840 of the DK running HciController on the
interface lines. Check the pins in its `board.h` against the board revision
and the HciController build; the nRF52840 must route those lines.
[BleAdvertiser](../ARM/Nordic/nRF53/nRF5340_App/exemples/BleAdvertiser),
[UartBleDemo](../ARM/Nordic/nRF53/nRF5340_App/exemples/UartBleDemo),
[BleSecurityDemo](../ARM/Nordic/nRF53/nRF5340_App/exemples/BleSecurityDemo)
and [BleTestDut](../ARM/Nordic/nRF53/nRF5340_App/exemples/BleTestDut) are
the same examples on the nRF5340 application core, with HciController in
IPC mode on the network core.

### BleGateway multi-tag environmental telemetry

The [BleGateway example](../exemples/gateway/ble_gateway.cpp) on nRF91
observes BlueIO manufacturer-specific TPH and GAS advertisements, initiates
central-role connections to matching TPH tags, discovers the Thingy-compatible
environmental service (UUID `0x0200`), and subscribes to temperature,
pressure, and humidity (`0x0201` to `0x0203`). The application does not send
HCI commands itself: it uses the GAP/GATT application APIs, and defers scanning
and connection initiation until outside HCI event callbacks.

The example provisions four central peer slots and four independent GATT
discovery caches. Each connected tag owns its connection handle, characteristic
handles, CCCDs and latest notification data. A disconnected slot can be reused
for a newly discovered tag without replacing an active connection or pending
initiation. The number of simultaneous links is also limited by the controller
firmware's supported configuration.

UDP telemetry identifies connected tags with entries such as
`g0=aa:bb:cc:dd:ee:ff,2536,100798,47`: tag slot and address, temperature
in centidegrees Celsius, pressure in pascals, and integer relative humidity
percent. The slot number is not a persistent tag identity; use the address
when correlating measurements. Advertisement fields are the most recently
received advertisement snapshot and may remain unchanged while GATT is active.

Two simultaneous BlueIOThingy links, independent environmental notifications,
disconnect recovery, and combined LTE-M UDP echoes have been validated on
nRF9160 with an external nRF52840 HciController. Occasional HCI disconnection
reason `0x08` (connection timeout) was observed during long runs; the root
cause was not established. Four simultaneous links and reuse after observing
more than four distinct addresses have not been hardware validated.

### BleGatewayTaktOS on nRF9160

[ble_gateway_taktos.cpp](../exemples/gateway/ble_gateway_taktos.cpp)
provides the same multi-tag environmental gateway with TaktOS.
Import `ARM/Nordic/nRF91/nRF9160/exemples/BleGatewayTaktOS/ioc`.
The project uses the existing Thingy gateway board/HCI UART configuration,
the nRF91 TaktOS modem OS adapter, and `TaktOS_M33`.

The gateway creates a 32-entry TaktOS work queue before enabling BLE or LTE.
`BtEvtQue()`, `LteEvtQue()`, and the application's timer/socket callbacks
deliver work to one gateway worker. The worker runs handlers serially, executes
deferred GAP calls outside HCI event callbacks, and uses a blocking queue
receive with a 50-tick maximum wait for retry/status/console processing.
Unlike the initial prototype, it does not wake every millisecond simply to
poll the shared application event queue.

On nRF9160 with nRF52840 HciController, hardware testing confirmed two
concurrent BlueIOThingy GATT links, independent environmental notifications,
combined `g0`/`g1` UDP telemetry, and continued operation of the other link
after one peer timed out. LTE-M registration changes did not prevent subsequent
UDP echoes. One transmitted datagram in the captured TaktOS test had no visible
echo response; no cause was established. A BLE link timeout (`0x08`) was also
observed, with the remaining tag unaffected. These tests establish functional
multi-tag operation, not measured idle current, a guaranteed echo delivery
rate, or long-term RF stability.

### nRF91 modem OS library build selection

The nRF9160 and nRF91x1 IOsonata library projects each provide four Eclipse
configurations. `Debug` and `Release` build the bare-metal modem OS
implementation. `Debug_TaktOS` and `Release_TaktOS` build the common modem
source with the TaktOS wait, semaphore and mutex implementation selected
by `NRF91_MODEM_OS_TAKTOS`, and include the TaktOS headers. Both build
variants compile `modem_nrf91.c`; applications do not compile a modem
OS implementation directly.

Build `IOsonata_nRF9160` or `IOsonata_nRF91x1` in `Debug_TaktOS`
before building its `LteUdpTaktOS` application in `Debug_TaktOS`, or select
`Release_TaktOS` for both the library and application Release_TaktOS builds. The nRF9160
`BleGatewayTaktOS` uses the same pairing. Rebuild the library when changing
variants; a TaktOS application must not link the bare-metal `Debug` or
`Release` library.

## RTOS integration

Override `BtEvtQue()`. The stack calls it, often from interrupt context, for
every piece of work that must run outside the interrupt; send the three
values as a message to the Bluetooth task with an ISR-safe send, and have the
task run `Handler(EvtId, pCtx)` for each message. The port timers keep
queuing the timeout checks, so a silent link is still serviced. Create the
message queue before `BtAppInit()`: the stack can queue work as soon as it is
enabled.

Follow `uart_ble_taktos.cpp` (TaktOS queue) or `UartBleFreeRTOS.cpp`
(FreeRTOS queue) for the bridge pattern.

## Test and troubleshoot

Run the desktop suites from the repository root:

```bash
make -C tests/bluetooth/host
make -C tests/bluetooth/compliance test
make -C tests/bluetooth/compliance strict
```

They use production host code, test controllers/stubs and sanitizers.
See the [host test README](../tests/bluetooth/host/README.md) and
[compliance README](../tests/bluetooth/compliance/README.md).
They do not validate RF behavior or establish Bluetooth qualification.

| Symptom | Check |
|---|---|
| Initialization fails | Matching stack/library, security init, controller error and pool size |
| Connectable device never connects | Role, link capacity, service setup and optional connection initialization |
| Notification is refused | Subscription, live handle, MTU, characteristic length and TX capacity |
| Pairing waits indefinitely | User reply callback, connection handle and event/timeout processing |
| Bond disappears after reset | Persistence adapter, reserved storage and save completion |
| Periodic command is refused | SDC configuration, controller capability and reserved counts |
| Data stops after sleep | Event dispatch, queued work and timer wakeups |

For a hardware report, retain firmware/library revisions, board, stack variant,
SDK/controller version, peer, PHY, MTU, connection interval and full error
counters. No new radio or hardware measurements are claimed by this guide.
