# Bluetooth Architecture

This document describes the current implementation boundaries. Use the
[Bluetooth User Guide](../bluetooth-user-guide.md) for application setup,
examples and memory configuration.

## Application, host and controller

The application uses `BtApp`, GAP/GATT services and optionally `BtIntrf`.
The selected MCU/stack library determines which implementation supplies those
APIs. There are two host arrangements:

```mermaid
flowchart TD
    App["Application: BtApp, services, BtIntrf"]
    App --> Generic["IOsonata GAP, GATT, ATT, SMP"]
    Generic --> HCI["HCI and L2CAP data path"]
    HCI --> Controller["Controller, such as Nordic SDC"]
    App --> Adapter["Vendor-host adapter"]
    Adapter --> Vendor["Vendor host and controller stack"]
```

HCI is the host/controller boundary. The generic host does not implement the
radio Link Layer. A vendor-host configuration maps application operations to
the vendor stack instead of running the generic ATT/SMP engines for that link.
Shared application structures do not make the two arrangements identical.

The principal port entry points are:

| Source | Responsibility |
|---|---|
| [bt_app_hci.cpp](../../src/bluetooth/bt_app_hci.cpp) | IOsonata's HCI host, for every controller reached through HCI: the in-image ESP32-C3/C6 controllers ([bt_hci_ctlr_esp32.cpp](../../RISCV/Espressif/src/bt_hci_ctlr_esp32.cpp)), the Nordic SDC in the image ([bt_hci_ctlr_sdc.cpp](../../ARM/Nordic/src/bt_hci_ctlr_sdc.cpp)), HciController behind a UART ([bt_hci_ctlr_uart.cpp](../../src/bluetooth/bt_hci_ctlr_uart.cpp)) or behind the nRF5340 IPC rings ([bt_hci_ctlr_ipc.cpp](../../src/bluetooth/bt_hci_ctlr_ipc.cpp)) |
| [bt_app_nrf52.cpp](../../ARM/Nordic/nRF52/src/bt_app_nrf52.cpp) | nRF52 SoftDevice application integration |
| [bt_app_bm.cpp](../../ARM/Nordic/nRF54/src/bt_app_bm.cpp) | nRF54 bare-metal SDK / S145 integration |
| [bt_app_stm32wba.cpp](../../ARM/ST/STM32WBAxx/src/bt_app_stm32wba.cpp) | STM32WBA vendor-stack integration |
| [bt_app.cpp](../../src/bluetooth/bt_app.cpp) | Shared state queries, link helpers and discovery-cache support |

Port existence is not evidence of feature parity or completed hardware
validation. For behavior changes, inspect the generic caller, selected vendor
adapter and controller implementation together.

## Protocol ownership on the generic HCI path

| Layer | Main source | Owns |
|---|---|---|
| Application | `bt_app.cpp` and port | Lifecycle, application callbacks, selected configuration |
| GAP | `bt_gap_hci.cpp`, `bt_adv_hci.cpp`, `bt_scan_hci.cpp` | Connection procedures, advertising and scanning |
| GATT | `bt_gatt.cpp`, `bt_gatt_hci.cpp` | Services, characteristics, subscriptions and TX completion |
| ATT | `bt_att.cpp`, `bt_attreq.cpp`, `bt_attrsp.cpp` | Database, attribute access and client/server transactions |
| SMP | `bt_smp.cpp`, `bt_smp_bond.cpp` | Pairing state, keys and bond records |
| L2CAP | `bt_l2cap.cpp` | Channel signaling and host protocol routing |
| HCI | `bt_hci_host.cpp` | Commands/events, ACL credits, fragmentation and reassembly |
| Controller interface | `bt_hci_ctlr.cpp` and one controller port | Controller startup, the command executor (`BtHciCtlrCommand`), ACL send and receive, the P-256 engine of security |
| Security | `bt_sec_hci.cpp`, `bt_crypto_ctlr.cpp` | SMP start up with the AES-128 and random numbers of the controller over HCI, bond store |

These source names are under `src/bluetooth/`. Generic security obtains
cryptographic operations through the existing crypto-engine interfaces.
Vendor-host ports retain their vendor pairing and storage integration.

## Per-link state

`BtDevice_t` and the peer pool represent remote links. Connection handles
identify links; the application must not equate one active link with the
whole device's state.

Per-link data includes negotiated MTU, security state, CCCDs, outstanding
indication/client transactions and TX tracking. HCI completions replenish
controller credits and complete the associated transmitted groups; an
accepted send is not proof that a remote application consumed its value.

Discovery caches are separate from peer records. A peripheral-only program
does not need to retain discovered remote service databases. The cache
descriptor can be sized for the number of simultaneously discovered peers.

Use public queries and callbacks. Each port keeps its implementation state
private in its source file. Advertising and scanning own their state separately;
no header declares their storage or internal state structures.

## BtIntrf and DeviceIntrf

`BtIntrf` is a `DeviceIntrf` specialization over a GATT service. Its C++
wrapper uses `BtDevIntrf_t` and the same C operations, so C and C++ callers
share one implementation.

The service's write callback produces RX FIFO packets. Application TX queues
packets and attempts notifications; the characteristic TX-complete callback
continues draining them. The implementation owns the service context and
those callbacks after initialization.

This is a software transport layered above GATT. It does not own a controller,
replace ATT flow control, or create a second protocol stack. Its current
notification destination is the first subscribed peer. Explicit multi-link
routing belongs in the per-connection GATT operations.

The normal `DeviceIntrf` wrappers retain transfer serialization. Callers
must not bypass them to obtain a second uncoordinated data path.

## Initialization and feature linking

A port's `BtAppInit()` retains the application configuration, initializes
its stack and invokes the application hooks. The current reviewed ports call
`BtAppInitUserServices()` before `BtAppInitUserData()`. Read the selected
implementation when adding hook dependencies.

On the SDC and updated nRF52 paths, adding a service or initiating a connection
references `BtAppConnInit()`. That activates connection state and resources.
A service-free connectable peripheral must explicitly request it.
Other vendor-host ports may initialize connection support eagerly.

Security is explicitly selected with `BtAppSecInit()` from the user-data
hook on the updated ports. Generic HCI security and vendor security remain
separate implementations behind that application entry point. Advertising
and scanning do not inherently require SMP or a bond store.

Controller scan, connection and periodic support also depend on the modules
referenced by the final program. Reserved counts and linked support must
agree; unsupported or missing resources should be diagnosed at startup,
rather than hidden by larger unconditional pools.

The H4 controller port permits one active controller binding. A second
`BtHciCtlrInit()` or `BtHciCtlrEnable()` is refused before changing the active
receiver, transport or caller-supplied FIFO. The owner releases the binding
through `DeviceIntrfPowerOff()`. UART and IPC transports disable their local
receive path and detach callbacks; this does not power down the remote radio.
A failed HCI Reset releases the same resources, so startup can be retried.
Work queued before release is ignored after reopening, including reuse of the
same controller object. Run startup and release in the foreground owner,
serialized with command execution and packet processing.

The Nordic SDC port also permits one active controller binding. It installs
the receiver and send function only after `sdc_enable()` succeeds, before
unmasking the MPSL callback. `DeviceIntrfPowerOff()` synchronously disables
SDC, then closes the NVM arbitration session and releases the binding.
MPSL remains initialized because it also owns shared clocks; startup retries
reuse it. Run startup and release in the foreground owner, serialized with
commands and packet processing. A higher-priority interrupt cannot perform
the release. If SDC refuses to stop, the binding and NVM arbitration remain
active.

## Memory ownership

Protocol and driver paths use static or caller-owned storage. There is no
application heap requirement for these paths.

Keep controller memory, peer records, ATT database, discovery caches, long-write
assembly, application events and transport FIFOs as distinct budgets.
Increasing one does not increase another. A vendor host may own an additional
private stack memory region.

Public weak descriptors let an application replace selected default pools.
Header macros applied only to an application do not resize arrays already
compiled into the MCU library. Rebuild both sides after ABI/layout changes.

Bond persistence is separate from successful pairing. The generic bond layer
serializes peer data. The bond adapter defers writes through
`BtEvtQue()` and retries failures from the port timer. Nordic SDC and Nordic
SoftDevice ports use this same IOsonata bond table and store bonds through
`NvmRecord`.
The SoftDevice remains responsible for its on-air SMP procedure but does not
own the peer database. Other vendor-host ports may provide their own storage
adapter. Continue processing deferred work before expecting a saved bond to
survive reset.

For selective deletion, SMP resolves a live connection handle or checks
the selected saved slot against its displayed address and type. Offline
selection reads only peer addresses. SMP checks the address and clears
the record under the same lock, so reuse by a different peer invalidates
the selection.
The connection handle is never a record ID. The table clears that slot
and calls `BtSmpBondSave(slot, nullptr, 0)`. A custom persistence hook must
interpret this as a request to delete only that slot.

The NVM adapter queues the changed slot through the same pending mask
used for saves. At dispatch it snapshots the current slot. An empty slot
calls `BtBondStoreDelete`; a reused slot writes the replacement bond.
A failed operation retains the pending bit for retry. The local identity
uses a separate record and does not participate in a peer deletion.

## Events and scheduling

Interrupt-facing code does what needs immediate service in the interrupt
and hands everything else to `BtEvtQue()`, the one way the Bluetooth
subsystem signals work: security requests, the stack pump
of STM32WBA, timeout checks. Each kind of work is queued at most once. The
library default of `BtEvtQue()` puts the work in the application event
queue, which the application runs, first in first out, with `AppRun()` or
its own loop. No subsystem runs that queue itself, so USB and Bluetooth share
it in one loop.

When the event queue is empty, `AppRun()` calls `AppCheckStatus()`. Its weak default
checks the linked USB, Bluetooth and LTE subsystems. `BtAppCheckStatus()` retries
retained LESC work and port work refused by a full queue. Recovery queues the
original callback; it does not execute security or stack work in the interrupt.
Periodic timeout checks continue to use their timers.

A custom bare-metal loop calls `AppEvtHandlerExec()`. After the queue refused
an event, `AppEvtHandlerExec()` calls `AppCheckStatus()` itself once the queue
is empty. A loop that waits calls `AppCheckStatus()` before its wait, and waits
only if it returns true (idle) and `AppEvtHandlerPending()` is false.
This last check includes work queued by the status check. An application may
override `AppCheckStatus()` to check its own system status and return false
while its system has work to do, even if no event is queued.

A port whose timeouts need time to pass queues them from a 1 s timer: the
port timer on nRF52 SoftDevice and SDC, the STM32 timer server on STM32WBA.
The nRF54 SoftDevice reports the GATT timeouts itself and needs none.

An RTOS application overrides `BtEvtQue()` to send each piece of work as a
message to its Bluetooth task, which runs it and calls `BtAppCheckStatus()`
before blocking for more work. The USB task similarly calls `UsbCheckStatus()`;
each check runs in the worker owning its subsystem. Do not move substantial
storage or protocol work into interrupt context to avoid the queue.

## Periodic advertising

Periodic advertising and synchronization extend the generic HCI path.
Their controller resources are explicit in `BtAppCfg_t`; unused counts
remain zero. PAwR additionally needs response support and resources in the
selected controller. The supplied examples select SDC and retain the
extended-advertising setup needed for the periodic train.

## HCI over USB

`BtHciUsb` belongs at the device-side USB transport boundary for controller
applications. It derives from `UsbDeviceClass` and `UsbIntrf`, with a
`UsbIsoIntrf` member for SCO. USB descriptors, configuration and endpoints
remain governed by the [USB architecture](usb.md).

Exposing a controller over USB does not also instantiate an application GATT
server or the generic SMP host. Keep USB transport validation distinct from
Bluetooth host and over-the-air validation.

## Validation boundaries

[Host tests](../../tests/bluetooth/host/README.md) exercise production generic
code and selected port code with controller/vendor stubs.
[Compliance tests](../../tests/bluetooth/compliance/README.md) add deterministic
HCI and dual-host ATT/SMP scenarios.

Neither suite proves RF interoperability or Bluetooth qualification. Hardware
reports must identify the MCU, board, stack configuration, controller version,
peer and tested procedures. HCI USB testing is evidence for that transport,
not for every Bluetooth feature or MCU port.
