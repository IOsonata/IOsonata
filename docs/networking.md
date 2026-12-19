# Shared networking protocols and connected sockets

`SockIntrf` presents connected UDP and TCP through `DeviceIntrf`, with C helpers
and a C++ wrapper. nRF91 uses its modem's IP stack. STM32H753 and LPC54628 use the
shared `src/net/ip_lwip.cpp` service over an injected `NetIntrfDev_t`. Protocol clients
can use the same socket interface on either target. On the lwIP service a TCP
socket can also wait for a peer (`SockIntrfListen`), which is what the
[small web server](#small-web-server) uses.

NUCLEO-H753ZI hardware tests confirm DHCP, ping, UDP/TCP integrity, public
DNS/HTTP and TCP recovery after server restart and cable reconnection. See the
hardware results below
for the tested scope and remaining checks.

## Protocols across Ethernet, LTE, LAN and WAN

The shared protocol owns protocol state; the injected interface moves its
bytes. `Mqtt : Device` accepts `DeviceIntrf *`. The C functions operate on
caller-owned `MqttDev_t` state through `DevIntrf_t *`; the C++ wrapper contains
that same C state structure. `Coap : Device` follows the same pattern with a
datagram transport. Neither client derives from an Ethernet
controller or LTE modem, and neither contains board or MCU register access.

| Component | Implementation used by the application |
| --- | --- |
| MQTT 3.1.1 | Shared `src/net/mqtt.cpp` over an already-connected stream |
| CoAP | Shared `src/net/coap.cpp` over an already-connected UDP interface |
| HTTP server | Shared `src/net/http_server.cpp` over TCP sockets that wait for a peer |
| Native TLS 1.3 | Shared `Tls : DeviceIntrf` over TCP; external PSK or the P-256 server-certificate profile, authenticated before MQTT starts |
| LAN socket | `SockIntrf` implemented by shared `src/net/ip_lwip.cpp` over `NetIntrf` |
| nRF91 socket | `SockIntrf` implemented by `ARM/Nordic/nRF91/src/sock_intrf_nrf91.cpp` through the modem |

An application waits for DHCP/IP readiness or LTE registration, opens the
appropriate socket, and injects it into the shared protocol. A local server and
a public server use the same protocol code. The application supplies a reachable
address, port, routing/APN settings and suitable timeouts. The same transport
rules still apply across a LAN or WAN: TCP is a byte stream; UDP preserves
datagram boundaries. These LTE examples do not modify the shared MQTT or CoAP
implementation or introduce modem-specific protocol code.

A connection change requires a new session. Close the old socket, reset the
protocol context, bring up the selected network and open a new socket. If TLS
is selected, authenticate that connection before initializing MQTT, then
subscribe again because the current MQTT profile uses clean sessions. Changing
an interface pointer cannot move an existing TCP/TLS/MQTT session to a different
network. Application delivery state must handle any interrupted publication.
For CoAP, create a fresh UDP endpoint after reset and carry the remaining peer
probing wait across the change. The current target library builds select their
respective `SockIntrf` implementation. Using Ethernet and LTE simultaneously in
one firmware would require distinct compatible transport implementations and
application selection between them. `SockIntrf` does not currently provide a
network selector or automatic failover.

### nRF91 socket initialization

The nRF91 port gives each address's TCP connection attempt a 30-second timeout,
then applies `SockIntrfCfg_t::Timeout` to sends on the connected socket. The LTE
MQTT example uses a 100-millisecond send wait. Applying that short wait before
`nrf_connect()` also limited connection establishment, because the modem uses
`NRF_SO_SNDTIMEO` for TCP connect. DNS resolution remains a separate modem wait;
30 seconds is a per-address connection limit, not an overall initialization
deadline.

The modem's `NRF_AF_UNSPEC` lookup can return IPv6 results without IPv4 results,
even when the bearer cannot use IPv6. If IPv6 attempts fail and no IPv4 address
has already been tried, the port explicitly looks up and tries IPv4. With the
existing system logger enabled, native failures use the format
`nRF91 socket <operation> failed: family=<family> result=<return-value> errno=<error>`.
The port saves the error before cleanup. These messages identify DNS, socket
creation, options or connect failures separately from the shared MQTT state.
An address-level failure can still be followed by a successful fallback.

Nordic documents the [TCP connection timeout behavior](https://devzone.nordicsemi.com/f/nordic-q-a/92085/how-to-set-a-udp-socket-peer-connect-timeout)
and the [IPv6-first resolver behavior in its v2.7.0 socket API](https://github.com/nrfconnect/sdk-nrfxlib/blob/v2.7.0/nrf_modem/include/nrf_socket.h).

`python3 tests/net/run_nrf91_socket.py` passed at O0/O2 with ASan/UBSan, using
the actual nRF91 socket port and generic `DeviceIntrf` implementation with
host Nordic API substitutes. A simulated 750-millisecond connection succeeds
with a 100-millisecond send wait; the earlier port fails that same check.
The tests also cover IPv4 fallback, working IPv6, per-stage diagnostics with
the original errno, resource cleanup, socket-table exhaustion and retries.
They do not establish an ARM build, modem firmware compatibility or a working
cellular connection. The maintainer's subsequent nRF9160 MQTT hardware retest
succeeded; its observed scope is recorded below.

### LTE example targets

Both target families use the shared `exemples/lte/lte_mqtt.cpp` and
`exemples/lte/lte_coap.cpp` applications, the shared protocols and the nRF91
modem socket port. Their projects select the target library and board pins.

| Target | Library | MQTT example | CoAP example | Default UART0 console |
| --- | --- | --- | --- | --- |
| nRF9160, Thingy:91 | `IOsonata_nRF9160` | [LteMqttDemo](../ARM/Nordic/nRF91/nRF9160/exemples/LteMqttDemo/README.md) | [LteCoapDemo](../ARM/Nordic/nRF91/nRF9160/exemples/LteCoapDemo/README.md) | RX P0.19 / TX P0.18 through the nRF52840 USB bridge |
| nRF9151 DK or nRF9161 DK | `IOsonata_nRF91x1` | [LteMqttDemo](../ARM/Nordic/nRF91/nRF91x1/exemples/LteMqttDemo/README.md) | [LteCoapDemo](../ARM/Nordic/nRF91/nRF91x1/exemples/LteCoapDemo/README.md) | RX P0.26 / TX P0.27 through VCOM0 |

The consoles use 1000000 baud, 8N1 and no flow control. The nRF9160 projects also
provide an nRF9160 DK pin selection. The nRF91x1 projects follow that target's
existing LteUdp settings, including `NRF9120_XXAA`, its `nrf9120` linker script
and hard-float modem library. The maintainer's nRF91x1 hardware results for
`LteMqttDemo` and the new generic `MqttDemo` and `CoapDemo` are recorded in the
[generic example guide](network-protocol-examples.md#validation-status).
No fresh automated ARM compile/link result is claimed.

## Layers and memory

| Layer | Responsibility |
|---|---|
| `include/net/sock_intrf.h` | Connected socket configuration and transfers |
| `src/net/ip_lwip.cpp` | Shared IPv4, ARP, ICMP echo, DHCP, DNS, UDP and TCP using lwIP raw callbacks |
| `include/net/net_intrf.h` | LAN frame transfers through DeviceIntrf, MAC address and link state |
| `include/net/ethernet.h` | Wired Ethernet configuration and PHY management |
| `ARM/ST/STM32H7xx/src/ethernet_stm32h7.cpp` | H753 MAC, DMA, cache maintenance, MDIO and LAN8742A RMII negotiation |
| `ARM/NXP/LPC546xx/src/ethernet_lpc546xx.cpp` | LPC54628 ENET MAC, DMA, MDIO and LAN8720A or LAN8742A RMII negotiation |
| Example `board.h` | Pins, PHY address, MAC address and console configuration |

The lwIP profile uses `NO_SYS=1`, fixed packet/PCB pools and no libc heap.
One foreground owner must serialize all IP and socket calls. The default
bare-metal `AppRun()` is suitable. An RTOS application must use one worker to
own this service and its sockets; concurrent calls from different tasks are
not supported. This does not require an RTOS or a BSD socket layer.

Each driver transfers one complete Ethernet-format frame per call, up to 1514
bytes without the FCS. The driver must copy accepted transmit data before
returning. IP reads the cached `LinkUp()` state on each service call, even
when the data rate is unknown. Wired drivers refresh PHY state through
`PollLink()` every 250 ms. An event-driven driver can leave this hook null
and signal `DEVINTRF_EVT_STATECHG` when its cached state changes.

`Ethernet` derives from `NetIntrf`, which derives from `DeviceIntrf`. Existing
wired applications can pass the same Ethernet object to `IpInit()`. Include
`net/ethernet.h` for wired declarations. Rebuild libraries and applications
together because `EthernetDev_t` now includes the two link callbacks.

Initialize the application event queue, timer and network interface before
`IpInit()`. Supply an already-running timer and reserve one trigger for the
10 ms IP service. The service temporarily owns the interface event callback.
Timer and network interrupts only request foreground work through the event
queue. `IpCheckStatus()` retries a refused event; the default `AppCheckStatus()`
calls it weakly. Applications overriding that function must include the check.
No lwIP processing runs in an interrupt handler.

Call `SockIntrfInit()` after `IpReady()` becomes true. Initialization resolves the
host and connects TCP within the configured timeout; UDP selects a remote peer.
These waits service IP traffic but defer socket callbacks until a subsequent
foreground `IpProcess()` call, after initialization or the transfer has returned.
They do not dispatch unrelated application events. This lets receive callbacks
read queued data after the socket's transfer lock has been released.
Socket event callbacks run in the foreground IP service and must return promptly.
Do not initialize another socket or perform blocking work inside a callback.

`Tx()` returns bytes accepted, with TCP allowed to accept a prefix; retry the
remaining bytes. It does not mean the peer received them. UDP accepts a complete
datagram or returns zero. `Rx()` is nonblocking. TCP preserves unread stream
bytes; UDP returns one datagram and discards a truncated remainder. A zero read
can mean no queued data; inspect `Connected()` for connection loss. Buffered data
can still be read after loss of the connection. Link loss, DHCP lease expiry and
local address changes disconnect sockets; applications close and initialize
them again after the network recovers.

`IpClose()` releases the timer trigger, closes sockets, removes the network
interface and restores its callback. Close IP before closing its network
interface or timer. To switch interfaces, call `IpClose()`, pass the next
initialized interface to `IpInit()` and reopen sockets after `IpReady()`.
Other applications do not link the IP stack or DMA storage unless they use it.

## Wi-Fi events

Include [net/wifi.h](../include/net/wifi.h) for the portable C and C++ event
declarations. Radio ports request foreground work through `WifiEvtQue()`.
Its [weak default](../src/net/wifi_evt.cpp) forwards to `AppEvtHandlerQue`,
following the Bluetooth `BtEvtQue()` pattern. The application runs those
callbacks through `AppRun()` or its own event loop.

An application may override `WifiEvtQue()` to queue the event ID, context
pointer and handler on its Wi-Fi worker. The override must accept calls from
interrupt and foreground contexts, preserve order, and defer the handler.
After draining that queue, the worker calls `WifiCheckStatus()` before waiting
so refused work can be queued again. All station operations and handlers use
that same owner. When Wi-Fi supplies the shared IP service, its IP and socket
calls must also be serialized on that owner.

The default `AppCheckStatus()` calls `WifiCheckStatus()` when it is linked.
Applications overriding the status check include `net/wifi.h` and call the
public check from their Wi-Fi owner. They do not include a vendor callback
table or call a chip's private processor.

The C6 and nRF7120x managed libraries include the public header and default
queue implementation. nRF71 still needs its station driver and status-check
implementation. These event hooks do not provide station configuration,
startup, scanning or association.

## ESP32-C6 Wi-Fi

ESP32-C6 is the first Wi-Fi target. The managed Debug and Release library
configurations require lwIP 2.2.0 in `external/lwip` beside IOsonata.

The private [station frame driver](../RISCV/Espressif/src/wifi_esp32c6.cpp)
uses the Espressif v5.5.1 Wi-Fi callback and copying transmit interfaces.
It copies received frames into four fixed CFifo blocks and releases each
radio buffer, including frames discarded when the queue is full. A link
loss discards queued frames. The station owns association and reports link
changes to IP through the existing DeviceIntrf event callback.

Run `python3 tests/esp32/run_wifi.py` to exercise the frame driver with a
simulated radio. The test covers frame boundaries, buffer ownership, queue
overflow, enable and disable, link loss and callback registration failures.

### ESP32-C6 archive check

From the IOsonata checkout, run the following commands with Python 3 and
the RISC-V GNU toolchain on the path.

```sh
python3 Installer/install_esp32_wifi.py
python3 tests/esp32/run_c6_wifi_archive.py
```

The installer checks the SHA-256 of each file against the
[manifest](../Installer/esp32_wifi_files.json). It installs the ESP-IDF
v5.5.1 station and PHY archives, ROM maps, regulatory reference, selected WPA
sources and licenses under
`external/esp32-wifi` beside IOsonata. A full ESP-IDF installation is
unnecessary. For offline installation, pass `--source DIR` with the three
checkouts named `esp32-wifi-lib`, `esp-phy-lib` and `esp-idf` under DIR at
the revisions listed in the manifest.

The test compiles the IOsonata station startup, frame driver, foreground radio
processor, application event queue, CFifo, shared PHY, system clock code,
WPA2 supplicant and station requests.
A relocatable link checks the frame, station control and ROM symbols and
prints remaining imports. Both radios use the [shared PHY callback](../RISCV/Espressif/src/phy_esp32.cpp).
Espressif's `phy_get_xtal_freq` uses the reference frequency in MHz to select
the crystal setting and program the crystal tick divider. The callback reads
`g_McuOsc.CoreOsc` through `GetHighFreqOscDesc()`. It never reads the RTC
counter or changes the clock source. Start the PHY with an external reference
selected. An RC descriptor does not specify the crystal frequency.

This check does not start the radio. The linked code includes Espressif's
`ic_create_wifi_task` and `ppTask`, as well as the foreground processor below.
The private startup implementation described below connects the system,
diagnostic, fixed-memory, interrupt, timer, PHY/MAC, station-notification and
control, crypto and WPA callbacks, together with the pinned regulatory tables.
Private scan and connection requests are implemented. The portable station API
and a shared managed C6 example are now available. Selected production sources
link complete Debug/Release example firmware; radio association, DHCP and
board memory demand remain unvalidated. See the
[WifiStationDemo instructions](../RISCV/Espressif/ESP32C/ESP32C6/exemples/WifiStationDemo/README.md).

### Portable station interface and example

[net/wifi.h](../include/net/wifi.h) now provides `WifiDev_t`, `WifiCfg_t`,
`WifiInit/Close/Status`, scan/result retrieval and connect/disconnect operations.
`Wifi` derives from `NetIntrf` and wraps the same C handle, following `Ethernet`.
`DeviceIntrf` and `NetIntrf` are unchanged. The C6 implementation translates
vendor notifications and scan authentication values into portable Wi-Fi types;
applications do not include vendor headers. `WifiEvtQue` and `WifiCheckStatus`
retain their existing signatures and scheduling behavior.

Configuration names the station, country, caller-owned fixed pools and protocol
Timer. It is copied during initialization; the device, buffers and callback
context remain alive while `Status.bOwned` is true. Failed cleanup retains
ownership and exposes `CloseError` separately. `PowerOff` uses the same cleanup
operation. Close IP and finish frame transfers before closing Wi-Fi.

Connect/scan returning true means accepted, not complete. `WifiEvtCB` reports
station start/stop, scan completion and connection/disconnection on the
foreground owner. Its data is valid during the callback; queue commands until
that callback returns. IP independently uses `DevIntrf.EvtCB` and cannot replace
the station callback. Only a connection notification raises the cached link
state. Scan result retrieval releases the entire vendor scan list, including
records beyond the caller's capacity. Errors report through SysLog and Status.
The initial C6 profile remains WPA2-Personal/CCMP only.

The shared [application](../exemples/net/wifi_station_demo.cpp) scans, connects
with application-owned credentials, attaches the existing IP service and reports
DHCP readiness. Its console supports scan, connect, disconnect and close.
Failures and disconnection reasons print automatically; elapsed scan,
connection and DHCP deadlines use the existing IP/report Timer. It reserves
161792 bytes of fixed radio pools as an initial board profile. This allocation
has not yet been measured under actual radio traffic.

```sh
python3 tests/esp32/run_wifi_device.py
python3 tests/esp32/build_wifi_station.py --output /tmp/c6-wifi-build
```

The portable C and C++ callers pass address/undefined-behavior checks at O0 and
Os, with the private station boundary modeled in the test. Existing checks
still pass: 61 station owner cases, 22 WPA2 cases, 14 request cases and 63 event,
queue, elapsed-time and public-C event checks per optimization level. The vendor
archive/ROM partial link also passes. The GNU firmware check compiles 101 real
library source files plus the shared application, then links Debug/Release
scan-only and configured examples with pinned Wi-Fi archives and lwIP 2.2.0.
It verifies the Direct Boot
header and reset entry. It does not invoke Eclipse, build unrelated optional
library sources, or execute the firmware on hardware. No validated peripheral,
NVM, MPSL, clock, timer, Crypto driver or application event-loop code changed.

### Complete C6 station software check

Run the component, integration and firmware checks as one local batch:

```sh
python3 tests/esp32/check_wifi_station.py --output /tmp/c6-wifi-check
```

Use `--prefix /path/to/riscv-none-elf-` when the compiler is not on PATH.
The command runs 21 checks, saves one log per check and `results.json`, and
builds default and configured Debug/Release firmware for `WifiStationDemo`,
`MqttDemo` and `CoapDemo`. It does not run
GitHub Actions. It needs the pinned radio package and lwIP 2.2.0 beside IOsonata,
GCC/G++, OpenSSL development files, Unicorn, pyelftools and cryptography.

Two checks join components that were previously tested separately:

- `run_wifi_wpa.py` links the unchanged supplicant with the actual Wi-Fi timer
  adapter. It tests writable timer storage, preserved callback arguments,
  expiration, cancellation, long deadlines and repeated use.
- `run_wifi_ip.py` links the public station API, station owner, notifications,
  frame driver and existing IP implementation with lwIP. An independent packet
  peer supplies DHCP, ARP, DNS, TCP, UDP and ICMP frames. Each optimization level verifies
  DHCP, 21 UDP echoes of 1..1472 bytes, DNS, six TCP echo exchanges, three ICMP
  replies, link loss/reconnect, recovery after an unavailable DHCP server,
  and close/reinitialization. TCP/DNS replies remain queued at the radio
  processing boundary until the production frame receive path services them.
  Accepted RX buffers are released through the vendor callback. Radio commands,
  hardware acquisition and the clock are modeled, as documented in the test.

The remaining checks exercise the individual callbacks, fixed pools, IRQ and
Timer integration, PHY, regulatory data, crypto, request encoding and failure
cleanup. The existing IP packet suite also checks TCP and DNS through its
independent interface fixture. These results do not establish C6 radio timing,
physical association or traffic reliability. The consolidated board procedure
is in [WifiStationDemo](../RISCV/Espressif/ESP32C/ESP32C6/exemples/WifiStationDemo/README.md).

### Synchronous socket waits and C6 receive processing

The original C6 frame receive path only read its FIFO. A synchronous
`SockIntrfInit()` waited for DNS/TCP replies by servicing IP, but could not
return to `AppRun` to execute the pending radio handlers that deliver those
replies. The integrated packet test reproduced a TCP timeout with a reply
waiting at the radio boundary.

`WifiRx()` now calls the existing bounded `Esp32WifiProcess()` when its receive
FIFO is empty, then checks the FIFO again. Already buffered frames keep their
existing receive path. The processor services pending radio messages and radio
protocol timers; it does not drain the application queue or dispatch station
notifications. IP's existing deferred socket callback behavior is unchanged.
No interrupt masking, worker, additional timer device or shared API was added.

The same test now opens numeric TCP and DNS-resolved TCP and checks echoes at
O0/Os. Its radio processing boundary is a fixture; the separate radio-event and
timer checks run those production processors. This establishes the missing
service call and packet behavior, not RF timing or board reliability.

### MQTT and CoAP over the C6 station

C6 [MqttDemo](../RISCV/Espressif/ESP32C/ESP32C6/exemples/MqttDemo/README.md) and
[CoapDemo](../RISCV/Espressif/ESP32C/ESP32C6/exemples/CoapDemo/README.md) use the
existing generic protocol applications. Their application-only Wi-Fi setup
implements `NetDemoCustom*`, supplies a static `SockIntrf`, and owns AP/DHCP
recovery. Neither protocol source depends on Wi-Fi. The C6 managed library now
includes the existing `mqtt.cpp` and `coap.cpp` implementations.

The setup tests exercise TCP/UDP selection, missing configuration, AP loss,
brief interruptions, association/DHCP deadlines, stopped stations and failed
cleanup at O0/O2 under ASan/UBSan. Tests preserve retained radio ownership and
verify socket -> IP -> station shutdown order. The generic protocol suite runs
with the actual C6 board settings. These are software checks; board association,
traffic, recovery, pool demand and stack peaks remain unverified.

Configured GNU firmware links with xPack RISC-V GCC 15.2.0, bytes:

| Example | Configuration | Flash binary | HP RAM data/BSS span | Executable IRAM | RAM from BSS end to stack top |
| --- | --- | ---: | ---: | ---: | ---: |
| MqttDemo | Debug | 639285 | 277800 | 7776 | 108776 |
| MqttDemo | Release | 508741 | 277784 | 6520 | 108792 |
| CoapDemo | Debug | 641317 | 279132 | 7776 | 107444 |
| CoapDemo | Release | 509485 | 279108 | 6520 | 107468 |

The final column is address space available above static storage, not a measured
stack peak. Pool high-water use and stack demand must be checked on hardware.

### ESP32-C6 station startup

The private [startup implementation](../RISCV/Espressif/src/wifi_station_esp32c6.cpp)
follows the existing controller initialization and `NetIntrf` attach pattern.
`Esp32WifiStationInit()` accepts a `NetIntrfDev_t` and
`Esp32WifiStationCfg_t`. The configuration supplies fixed HP SRAM pools, an
unused protocol Timer device, a country code, and event handlers. A null
`pCrypto` selects the IOsonata crypto adapter; a supplied version-1 callback
table must still contain every operation. It is an internal C6 integration step;
the portable station configuration and C++ wrapper are not implemented yet.

One foreground owner runs initialization, shutdown and deferred Wi-Fi work.
Startup binds the version-8 OS table, holds the already calibrated LF source,
registers the WPA2 supplicant after vendor initialization,
and configures RAM-only vendor settings, station mode, the supplied country
with 802.11d enabled, and no power saving. The initial buffer settings use four
static RX buffers, eight dynamic RX buffers, four static TX buffers, five RX
management buffers and eight short management buffers. Aggregation and vendor
NVS are disabled. Actual pool sizes and the complete radio memory budget still
need validation during radio initialization; startup does not allocate a heap.
Simple elapsed-time waits continue using SYSTIMER. The existing protocol Timer
adapter supplies scheduled radio callbacks.

After `esp_wifi_start()` succeeds, the existing frame driver attaches and its
`DeviceIntrf` PowerOff callback stops the station. Startup success does not mean
association: link stays down until a connected notification. Disconnection and
station-stop notifications clear link state. Notification handlers must defer
any shutdown request until they return. Stop IP and finish frame transfers
before shutdown.

The first startup failure and its stage are retained in
`Esp32WifiStationStatus()`, with a separate cleanup error. Both are printed
through the configured SysLog. Cleanup stops the radio, detaches frames before
supplicant removal and vendor deinitialization, and then releases the owned
crypto adapter, notifications, protocol timers,
radio resources, interrupts and the LF request. A refused cleanup retains
ownership so shutdown can be retried; callers must keep the device, pool
buffers and callback context alive while `bOwned` is true. Outstanding pool
blocks also prevent ownership release. Drain accepted foreground events before
another initialization. Unsupported generic queues, event groups and retention
operations report failure instead of claiming support.

The private [crypto adapter](../RISCV/Espressif/src/wifi_crypto_esp32c6.cpp)
implements the nine version-1 vendor callbacks with a normal `Crypto` object:
vector SHA-256/HMAC-SHA-256, PBKDF2-HMAC-SHA-1, AES-128 CBC encryption/decryption,
AES-128 CMAC, CCMP encryption/decryption and AES-128 GMAC. Target selection stays
inside `Crypto`: C6 uses its existing AES/SHA-256 hardware path and software
SHA-1. The adapter composes vector HMAC and PBKDF2 over those operations without
changing the crypto engines. Initialization failure reports stage
`ESP32_WIFI_START_CRYPTO` (19), error -8. The adapter remains available if
vendor stop or deinitialization fails, and is disabled after vendor release.

Hash and derivation scratch storage is bounded on the stack. Returned CCMP
buffers come from the station's fixed pools and are released through the same
OS free callback. Authentication or engine failure returns an error, clears
the output, and wipes allocated plaintext before releasing it. No random
source, protocol timer or interrupt masking is added by the adapter.

The pinned C6 CCMP encryption ABI reserves eight bytes between the input MAC
header and plaintext; its `Len` excludes that gap. The adapter preserves that
convention and returns header, CCMP header, ciphertext and eight-byte MIC.
PN is supplied most significant byte first. Nonce, AAD and MIC processing are
covered for management, data and QoS/Addr4 frames. PN allocation and replay
state remain with the MAC/supplicant. GMAC accepts a 12-byte nonce and AES-128;
ESP-NOW and protocol-version-1 CCMP frames are unsupported. The crypto adapter
supplies the separate WPA integration below. Initialization alone does not
start scanning, a connection or shared IP.

```sh
python3 tests/esp32/run_wifi_crypto.py
```

The crypto test compares all nine callbacks with OpenSSL at O0, Os and O2,
using both the generic software binding and the existing C6 AES/SHA register
model under AddressSanitizer and UndefinedBehaviorSanitizer. It checks vector
splits, hash/HMAC block boundaries, WPA 4096-iteration derivation, in-place CBC,
CCMP frame formatting and MIC rejection, pool exhaustion, ISR refusal and
shutdown/reinitialization. C6 engine timeouts must fail without exposing output
or retaining pool blocks. These are functional/model checks, not RF or hardware
validation.

```sh
python3 tests/esp32/run_wifi_station.py
```

The RV32 check passes 61 startup, configuration, command and cleanup cases at both O0
and Os. It executes the production startup, frame, fixed-memory, control and
notification code with the pinned archive's actual OS registration and
configuration readers. It covers failure at each exercised setup stage,
retained resources after cleanup failure, retry, repeated initialization,
link notifications, pending events, command serialization, notification-context
refusal and `DeviceIntrf` PowerOff. Radio commands
and hardware acquisition/release are observed fixtures. Override-table cases
verify that startup does not invoke cryptography; default-table cases execute
all nine production callbacks after the vendor's actual registration function
copies the 44-byte table. These RV32 calls use the generic software crypto
binding; the C6 binding is exercised by the register-model test above. Static
constructors run as they do at startup, and no heap calls are allowed. No actual
vendor radio initialization, RF calibration, WPA exchange, association, DHCP or
board test is claimed. The managed C6 library includes the adapter and its
private header. Existing drivers and the application event loop are unchanged.

### ESP32-C6 WPA2 and station requests

The private [WPA integration](../RISCV/Espressif/src/wifi_wpa_esp32c6.cpp)
registers the pinned C6 supplicant callbacks. Twelve unchanged upstream C files
provide the RSN state machine, PMK cache, IE parsing, HMAC/PRF and AES key wrap.
Their matching headers and license are installed with the radio package.
The managed project places these sources and the OS/radio glue in
`src/net/wpa`, with private include paths for Debug and Release. IOsonata's
Crypto binding stays outside that folder to avoid the two different
`crypto/crypto.h` headers colliding. No ESP-IDF project, RTOS task or SDK-wide
configuration is introduced.

The initial profile is WPA2-Personal with CCMP, including optional/required PMF
with AES-CMAC-128 management protection. The selected core accepts PSK and
PSK-SHA256; WPA3/SAE, Enterprise, WPS, open networks and legacy WPA/TKIP are
refused. SHA-1/SHA-256 and AES use a normal `Crypto` object; provider selection
remains in Crypto. Derivation and CMAC reuse the station crypto callbacks.
The existing radio entropy callback supplies random bytes. The MAC installs
PTK/GTK after the message-4 transmit-completion callback. Failed transmission
or key installation cannot authorize the station.

WPA allocations use the existing fixed pools, with a private length prefix
so released buffers are wiped. Objects handed to the vendor's free callback
use its ordinary pool pointer; the vendor owns and frees the registered WPA
callback table. Protocol deadlines use 16 fixed records and the existing
Wi-Fi Timer adapter, including long PMK-cache deadlines. Each WPA record has
separate writable `Esp32WifiEtsTimer_t` storage; the adapter never writes over
the WPA handler, context, user pointer or deadline. Simple elapsed waits
still read SYSTIMER. Supplicant failures and disconnect reasons are logged
through SysLog without packet, key or password dumps.

The following commands are private C6 bring-up interfaces on the station's
existing foreground owner:

| Function | Behavior |
| --- | --- |
| `Esp32WifiStationScan()` | Starts a nonblocking scan; wait for `SCAN_DONE`. |
| `Esp32WifiStationScanResults()` | Copies up to the supplied capacity and releases the whole vendor list, including excess results. Call after the notification returns. |
| `Esp32WifiStationConnect()` | Copies SSID, password, optional BSSID/channel and PMF requirement to vendor RAM, then requests a connection. |
| `Esp32WifiStationDisconnect()` | Cancels a pending connection or requests disconnection. Already disconnected returns zero. |

Zero means the command was accepted; it does not mean association succeeded.
Only the deferred connected event brings `NetIntrf` up. A failed connection
allows an explicit retry after the disconnected notification. No automatic
reconnect loop or IP session is started. Commands are refused from an ISR,
another device owner or a notification callback, and while a conflicting
request is pending. SSIDs are terminated strings of 1-32 bytes; passwords are
8-63 printable ASCII characters or 64 hexadecimal PMK digits. The caller can
wipe its password after the connect call returns.

```sh
python3 -m pip install unicorn pyelftools cryptography
python3 tests/esp32/run_wifi_wpa.py
```

At O0 and Os this executes the actual pinned WPA state machine, fixed pools
and IOsonata crypto/OS glue and Wi-Fi timer adapter on RV32, using known
credentials and independent Python HMAC/AES-wrap results. Twenty-two cases
cover the WPA2 exchange, PMF IGTK installation, MIC rejection, transmit/key
failure, unsupported profiles,
registration cleanup, short and long protocol deadlines, callback arguments,
cancellation, repeated WPA sessions and clock release/reinitialization.
Fourteen additional cases check the real station request encoding, invalid
credentials/BSSID,
vendor errors and scan-list release. Radio commands and the hardware alarm
are fixtures; the Wi-Fi timer storage and dispatcher are production code.
The previous opaque-pointer timer fixture missed an overwrite of WPA timeout
state. The integrated check reproduces that failure before the storage fix.
No RF association, PMF radio traffic or PSK-SHA256 AP interoperability is
claimed. The new sources also compile using the managed Debug/Release include
paths and definitions; this is not a complete Eclipse build. The offline
installer verifies all 70 pinned files. The portable example above now links
complete firmware; board memory demand, scanning/association and DHCP remain
unvalidated.

### ESP32-C6 foreground control

The private [control adapter](../RISCV/Espressif/src/wifi_ctrl_esp32c6.cpp)
binds the archive's API/global/list lock callbacks through
`Esp32WifiControlInit()`. It follows the same single foreground owner as radio
processing and station commands. Sixteen fixed records track acquisition depth.
Both creation callbacks permit nesting by this owner, matching the pinned
adapter's use of recursive take/give for both handle kinds. They do not create
RTOS mutexes, wait, dispatch callbacks, allocate heap memory or mask
interrupts. MAC interrupt synchronization remains in the interrupt adapter.
Calling station commands from another thread or an application ISR is unsupported.

The pinned archive retains its API and global lock handles across stop and
cleanup. Rebinding preserves those allocated records and requires all locks to
be idle. A record is released only when the archive explicitly deletes it.
This permits restart without replacing a handle still held by vendor state.

The station must check `Esp32WifiControlStatus()` after vendor commands because
some vendor wrappers ignore a lock callback's return value. Zero means ready;
-1 means uninitialized, -2 invalid lock usage/context, -3 exhausted records and
-4 an attempted vendor NVS access. The first fault remains recorded until an
idle initialization; cleanup may still unlock and delete handles after a fault.

Use `nvs_enable = 0` and `WIFI_STORAGE_RAM` for this station configuration. The
NVS callbacks return unsupported and record a fault if called; they do not
pretend to save data or access an NVM driver. Application persistence belongs
to `NvmRecord`. The coexistence callbacks match the pinned C6 adapter with
`ESP_COEX_ENABLED` disabled. These entries support Wi-Fi-only operation; they
do not provide simultaneous Wi-Fi/Bluetooth arbitration or modem sleep.

`python3 tests/esp32/run_wifi_control.py` executes the pinned archive's API lock,
caller initialization/cleanup and scan-ID accessors with the production adapter
at O0 and Os. Thirty cases per configuration cover nested access, retained
handles over 20 restart cycles, failed startup cleanup, exhausted records,
invalid/ISR use, rejected NVS access and disabled-coexistence return values.
The test checks interrupt state during execution, not just on return. Radio
startup, configuration, task identity and interrupt-lock allocation are observed
fixtures. The final test link has no unresolved-symbol suppression, Timer, heap,
NVM or UART driver. It does not exercise RF or establish a complete station.

### ESP32-C6 regulatory tables

The [private tables](../RISCV/Espressif/src/wifi_reg_esp32c6.cpp) provide the
pinned archive's `regdomain_table` and `regulatory_data`: 176 country entries
and 22 rule sets from ESP-IDF v5.5.1's 2.4 GHz branch. The vendor data is
unchanged. The file retains Espressif's Apache-2.0 attribution and uses private
ABI types so building it does not require the ESP-IDF SDK. It has no radio or
clock operations and does not select a country for the application.

The installer also fetches the original source at the pinned revision with a
SHA-256 check. Run it again before running
`python3 tests/esp32/run_wifi_regulatory.py`. At O0 and Os, this check compares
all 748 emitted table bytes with that source and executes the actual archive's
country lookup for every entry and three invalid inputs. Both symbols are
read-only and resolve in the station archive link. The private startup code
passes the application's country to the vendor. Channel and TX-power behavior
still require hardware validation.

### ESP32-C6 system services

The private [system callbacks](../RISCV/Espressif/src/wifi_sys_esp32c6.cpp)
follow the existing C6 adapter pattern. `Esp32WifiSystemInit()` binds fifteen
entries after `SystemInit()`, before station initialization. It reports real
chip operation and reads the factory MAC from eFuse in network byte order.
The pinned archive's `wifi_init_process` requests both station and SoftAP
addresses: station uses the factory address; SoftAP increments its last byte,
matching Espressif's four-address allocation. Other address types return
unsupported. This does not implement SoftAP operation.

Both time formats use `Esp32WifiTime()` and the already running SYSTIMER
counter. `_get_time` writes the pinned supplicant ABI's 64-bit seconds and
32-bit microseconds fields; `_log_timestamp` returns 32-bit milliseconds with
normal wrap. These are elapsed times since boot, not calendar time. No Timer
device, alarm, callback or interrupt mask is added. The DPORT stall and RTC
isolation entries are empty, as in the pinned C6 adapter. The APB request/release
entries likewise match its `CONFIG_PM_ENABLE`-off behavior. The initial station
profile is always awake; these entries do not force the C6 APB to 80 MHz.
Radio power and clock control remain separate.

The vendor's `hal_init` and power-management parameter calculations require
`_slowclk_cal_get`. It reads the Q19 microsecond period already stored in
LP_AON_STORE1 by the existing `SystemOscInit()` / `SystemLowFreqClockSelect()`
implementation and shifts it to the Wi-Fi ABI's Q12 representation. It neither
selects nor recalibrates an oscillator. Station startup must establish a valid
LF calibration before calling the vendor; a zero stored value stays zero.
This callback alone does not implement modem sleep or retention.

`_rand`, `_random` and `_get_random` use the existing C6 hardware random-byte
accessor. Sampling waits at least 16 us per byte using SYSTIMER, including its
physical counter rollover. Only the RNG clock bit is temporarily enabled and
restored; unrelated clock bits retain their current values. No ADC/SAR entropy
source is enabled while Wi-Fi uses the analog hardware. The PHY must be active
for RF entropy, as required by the pinned vendor random service. This is a
radio callback, not a replacement for the independent `CryptoRng` driver.
The hardware RNG driver, Bluetooth random callback and all clock/timer drivers
are unchanged.

Run `python3 tests/esp32/run_wifi_system.py` with the RISC-V toolchain, Unicorn
and pyelftools. It executes the production callbacks and register accesses at O0
and Os, checking MAC byte order, ABI layout, second boundaries, timestamp wrap,
full counter width, Q19-to-Q12 conversion and 40 random-sampling cases per build.
These cover partial/unaligned buffers, invalid inputs, pacing, physical counter
rollover and preservation of RNG clock bits and enabled/disabled interrupts.
It links without a Timer driver, ADC driver, heap or unresolved-symbol
suppression. MMIO is modeled; this does not measure entropy or RF timing on a
board, or start the station.

### ESP32-C6 vendor diagnostics

The private [logging adapter](../RISCV/Espressif/src/wifi_log_esp32c6.cpp)
connects `_log_write` and `_log_writev` through `Esp32WifiLogInit()`. The pinned
archive's `net80211_printf`, `pp_printf`, `phy_printf` and `mesh_printf` imports
also forward to the existing global SysLog. The mesh print symbol is an archive
link requirement; it does not enable Wi-Fi mesh.

Configure SysLog before radio initialization to retain startup diagnostics.
Its existing configuration selects storage, full-store policy, transport and
optional timestamps. The adapter creates none of those resources. A dormant
logger remains silent. Vendor formatting, line endings and log-level filtering
are retained; each callback fragment occupies one SysLog record. In particular,
`wifi_log` emits its prefix, message and newline as three records. Size the store
accordingly; the logger's configured record width still determines truncation.
For vendor logs with their own timestamp, `SysLogInitNoTimer()` avoids adding
another timestamp. Applications continue using the ordinary SysLog API.

Run `python3 tests/esp32/run_wifi_logging.py`. At O0 and Os, 28 cases per build
execute the pinned archive's actual `wifi_log`, the adapter, SysLog, CFifo,
DeviceIntrf and the toolchain's integer formatter. Checks cover both variadic
ABIs, error messages, filtering, dormant logging, truncation, full storage and
partial transfers through an application test sink. No UART driver is replaced
or modified. The executable is fully linked and checks that formatting does
not request heap storage. This verifies diagnostics integration, not a board
console or complete station startup.

### ESP32-C6 PHY and MAC clocks

The private [radio callbacks](../RISCV/Espressif/src/wifi_phy_esp32c6.cpp)
bind PHY enable/disable, the compiled country-table callback, MAC clock
requests and MAC reset through `Esp32WifiRadioInit()`. Binding acquires no
hardware. Calls run on the same foreground owner as station initialization
and commands. Each active PHY or MAC request holds the existing System Core
HF root and requires an external crystal. CPU/APB clocks are not changed.

RF calibration and its static record now reside in the
[shared PHY](../RISCV/Espressif/src/phy_esp32.cpp), used by both Bluetooth and
Wi-Fi. The C3/C6 calibration tables, calibration mode and Bluetooth startup
order are unchanged. The first radio calibrates; the last radio release
closes RF before releasing its clocks. This prevents one radio's teardown
from closing RF held by the other. It does not implement RF coexistence.

[System Core](../RISCV/Espressif/src/system_esp32_pcr.c) owns the C6 clock
registers. Wi-Fi MAC/baseband gates and Bluetooth gates have separate owners;
shared front-end, analog I2C and PMU settings remain held until all requests
are released. Calibration clock release preserves a live Wi-Fi MAC request.
Wi-Fi MAC reset pulses only its reset bit. These callbacks add no Timer device
or interrupt masking; HF ownership uses the existing System Core functions.

The vendor enable callbacks return void, so the station must check
`Esp32WifiRadioStatus()` after vendor startup and commands, then unwind on
failure. Status is 0 when ready, -1 before binding, -2 when the HF crystal is
unavailable, and -3 when calibration fails. Errors stay latched until shutdown
and initialization. After stopping the vendor and quiescing its callbacks,
`Esp32WifiRadioShutdown()` releases outstanding requests from failed startup.

This build uses one compiled default PHY table, as in the pinned vendor
configuration with multiple PHY initialization tables disabled. Its country
callback therefore returns success without replacing that table. Station
regulatory channel and TX-power configuration, modem sleep and coexistence
remain pending; these callbacks do not make a complete station.

Run `python3 tests/esp32/run_wifi_phy.py` with the RISC-V toolchain, Unicorn
and pyelftools. It runs the production Wi-Fi callbacks, Bluetooth PHY wrapper,
shared PHY and System Core clock code at O0 and Os. Checks cover callback ABI,
clock/RF release order, existing register preservation, repeated requests,
calibration failure, HF/RC rejection and MAC reset. Vendor RF functions and
MMIO are modeled; actual RF calibration and board operation are not tested.
The existing C3 controller and C3/C6 startup-clock tests remain unchanged.

### ESP32-C6 station notifications

The private [notification adapter](../RISCV/Espressif/src/wifi_notify_esp32c6.cpp)
binds the vendor `_event_post` callback through `Esp32WifiNotifyInit()`. It also
defines the pinned archive's `WIFI_EVENT` pointer. Posting copies inline data
into eight fixed CFifo records and requests delivery through `WifiEvtQue()`.
The existing `WifiCheckStatus()` retries a refused work-queue request. Accepted
records remain queued in order; the vendor's stack buffer may be reused as
soon as posting returns. The station handler receives a copy valid only for
the duration of its call.

The supported events are ready, scan completion, station start/stop,
connection/disconnection, auth-mode change, low RSSI, beacon timeout, home
channel change and unstable beacon offset. Payload lengths follow the pinned
C6 archive and `esp_wifi_types_generic.h`; the largest is the 48-byte
connection event. Other features, including events containing external data
pointers, return unsupported. This does not implement SoftAP, mesh, FTM, NAN
or DPP event delivery.

Posting and delivery run on the same foreground station owner. A post never
calls the station handler. During synchronous vendor waits,
`Esp32WifiProcess()` continues servicing radio work without delivering station
notifications from inside a vendor call. After that call returns, the owner
may use `Esp32WifiNotifyProcess()` before its application loop starts. The
handler maintains station state and calls `Esp32WifiLink()` when appropriate.
One processing call handles at most the records present on entry.

A full notification pool returns `ESP_ERR_NO_MEM` immediately for any requested
wait: the owner cannot free records while still inside the vendor post call.
No Timer device or busy wait is added. `Esp32WifiNotifyStatus()` retains faults
until shutdown and initialization: -2 for invalid arguments/context, -3 for
exhausted storage, and -4 for unsupported events. The station must check this
after vendor commands instead of relying solely on the command's return value.
Zero means ready; -1 means uninitialized. After stopping the vendor,
`Esp32WifiNotifyShutdown()` discards pending data and the old handler/context.
An already queued delivery becomes harmless and must drain before rebinding.
Shutdown is refused while a handler is running or from an interrupt.

Run `python3 tests/esp32/run_wifi_notifications.py` with the pinned package,
RISC-V toolchain, Unicorn and pyelftools. At O0 and Os it executes the actual
archive's `wifi_event_post`, the production notification and application
queues, and the existing radio-command wait path. Checks cover copied data,
FIFO ordering, queue-full retry, overflow reporting, unsupported/malformed
events, bounded delivery, shutdown/restart and a C application's queue override.
Radio hardware handlers are observed test doubles, as in the radio-event test;
RF operation and a complete station are not exercised.

### ESP32-C6 foreground radio events

The private [foreground processor](../RISCV/Espressif/src/wifi_evt_esp32c6.cpp)
follows the existing controller pattern: service radio work on the foreground
owner without creating an RTOS task or switching stacks. Its task-creation
callback accepts only the pinned archive's `ppTask` entry, acknowledges
`pp_create_task` and returns. It does not execute the vendor's endless loop.

`Esp32WifiProcess()` receives messages with a zero wait and dispatches at most
those present on entry, up to the archive's 200-message queue capacity. It
preserves the archive's handler selection, arguments, pending counters and
stop order. A stop request drains queued messages before releasing the queue
and acknowledging the stop. A true return requests another foreground call.
The archive's assertion events remain fatal.

`Esp32WifiEventInit()` supplies one fixed CFIFO holding 200 eight-byte messages,
four binary completion slots and one foreground caller completion. It binds the
queue, completion and task callbacks used by `pp_create_task`, `pp_post` and
`pp_delete_task`. The archive's queue wrapper retains its expected handle and
storage fields. No task, stack or heap allocation is created.

The queue posts radio work through the public `WifiEvtQue()` hook. If the
selected work queue is full, the radio messages stay in the CFIFO.
`WifiCheckStatus()` retries the event after that queue drains. Its default
application-queue integration and worker ownership are described above.
The `AppRun` loop and `AppWait` are unchanged.

Synchronous create, stop and configuration waits service Wi-Fi messages and
pending Wi-Fi timer callbacks.
They do not dispatch unrelated application callbacks. The archive's current-task
callback identifies radio dispatch so `ieee80211_ioctl` can recognize calls
made while handling a radio message. A compatibility tick is one millisecond.
`Esp32WifiEventInit()` binds `_esp_timer_get_time` to the C6 SYSTIMER unit 0
counter already running after `SystemInit()`. It reads the full 52-bit count
at 16 MHz and converts it to 64-bit microseconds. The counter uses the crystal
independently of CPU frequency. A repeated high-word read handles another
reader capturing a newer count during the read, without masking interrupts.

Queue/completion timeouts and task delays compare elapsed time from that
counter. They allocate no `TimerDev`, trigger, interrupt or callback. The
scheduled callback adapter is an optional link dependency of this foreground
processor; linking simple waits alone does not pull in the Timer driver.
The complete station still needs the vendor's separately scheduled protocol
callbacks, described below. Removing a clock dependency from a synchronous
wait does not supply a wake event for an asynchronous protocol deadline.

`pp_post` publishes messages from both MAC interrupts and the foreground. Those
producers share a short lock around the eight-byte copy, FIFO publication and
application-work reservation. The single foreground consumer needs no such
lock. The processor retains the vendor lock around the pending-counter
decrement, then releases it before calling a handler. Binary completions belong
to the foreground owner and use no interrupt masking. Existing UART, I2C, SPI,
timer and Bluetooth drivers are unchanged.

The [private callback declarations](../RISCV/Espressif/ESP32C/ESP32C6/lib/include/wifi_osi_esp32c6.h)
match ESP-IDF v5.5.1's C6 version-8 table. The private station startup now binds
this processor together with the other adapters. It reports unsupported queue,
event-group and retention requests explicitly. Private scan/connection and
WPA2 integration are described above; association and radio validation still
need the complete application and board.

```sh
python3 -m pip install unicorn pyelftools
python3 tests/esp32/run_wifi_events.py
```

This check executes the actual pinned `ppTask` and `pp_post` instructions on
RV32 and compares the foreground processor against them at O0 and Os. It observes
handler calls without executing their hardware operations. The 47 cases per
configuration cover message IDs 0-35, default and assertion handling, callback
arguments, optional callbacks, stop/drain order, all 200 queue entries, work
arriving during dispatch and the producer's coalescing counters. Seven additional
integration checks execute the archive's `pp_create_task`, `pp_post` and
`pp_delete_task` with the production queue/completion callbacks, CFIFO and
application event queue. They cover deferred dispatch, retry after application
queue refusal, synchronous command completion without unrelated callbacks,
repeated start/stop, queue capacity and wraparound, progress from a full queue,
and binary completion timeout/reuse. The clock, interrupt lock and hardware
handlers are modeled. These checks do not validate radio timing, association or
over-the-air transfers.

Five public-interface checks per optimization level compile a C application
using only `net/wifi.h` and link it with the C++ implementation. They verify
event/context forwarding with the default queue and a strong application
override, deferred C6 radio dispatch through that override, retry after refusal,
and independence from unrelated application events. The override is a
single-thread queue fixture, not an RTOS or interrupt-timing test.

### ESP32-C6 radio interrupts

The private [interrupt adapter](../RISCV/Espressif/src/wifi_irq_esp32c6.cpp)
uses IOsonata's existing `Esp32InstallIrqHandler`, `Esp32RouteSourceIrq` and
`Esp32DisableSourceIrq` helpers. `Esp32WifiInterruptInit()` binds the eleven
interrupt, lock and ISR-yield callbacks in the version-8 OS table. It does not
start the radio or enable global interrupts.

The pinned archive's `ic_set_interrupt_handler` registers one handler for Wi-Fi
MAC source 0 and power source 2 on CPU input 1. Both routes reach that handler
once per CPU interrupt. Registration is staged until the archive enables the
input, so the handler is installed before either source can deliver an interrupt.
The adapter checks source and CPU-input ownership before routing. It refuses
to replace another owner's mapping or handler.

The optional `ic_bb_check_noise_init` registers the baseband handler at vendor
input 9 without a preceding route callback. IOsonata's C6 vector 9 is reserved
for `SYSTIMER_IRQHandler`. The adapter therefore translates that vendor input
and its enable/disable mask to CPU input 18, routing baseband source 3 there.
It leaves input 9 and its system-timer handler unchanged. Inputs 1 and 18 must
be available when these radio interrupts are registered.

Enable/disable retains the caller's global interrupt state and other CPU enable
bits. A routing change is protected until the handler and all of its routes are
installed. Subsequent disable/enable calls keep those routes and update only the
owned input's priority and enable bit. Shutdown disconnects only routes acquired
by this adapter, through the existing last-source cleanup helper.

The vendor's interrupt-lock callbacks use `DisableInterrupt()` and
`EnableInterrupt(saved_state)`. They protect the archive's shared MAC state and
the interrupt/foreground producers already described above. Nested calls restore
the previous state, including a call made inside a Wi-Fi interrupt; unlocking
does not unconditionally enable interrupts. Lock handles come from 16 fixed
slots. The ISR-yield callback creates no task or stack: the existing queue
publication requests foreground work through `WifiEvtQue()`.

ISR detection covers calls made through the adapter's MAC and baseband handlers.
The station API remains confined to its single foreground owner; calling it
from an unrelated application ISR is unsupported. Registration and shutdown run
on that foreground owner. An enabled input's callback cannot be replaced until
the input is disabled.

Because the vendor registration callbacks return void, the station owner must
check `Esp32WifiInterruptStatus()` after setup and unwind on failure. It reports
uninitialized state, invalid arguments/order, occupied interrupts or exhausted
lock handles. Errors remain recorded until shutdown and initialization. The
private station startup calls this adapter before the vendor and checks its
status after vendor commands. Existing UART, I2C, SPI, timer, Bluetooth and
vector implementations are unchanged.

```sh
python3 -m pip install unicorn pyelftools
python3 tests/esp32/run_wifi_irq.py
```

This check executes the actual pinned registration and removal instructions
at O0 and Os with the production adapter, shared interrupt helpers and C6 trap
handler. It checks both MAC sources, baseband translation, callback arguments,
ISR detection, nested saved-mask restoration, lock exhaustion/reuse, source
removal, repeated initialization and conflicts with existing interrupt owners.
Radio handlers and radio hardware initialization are intercepted; matrix/PLIC
register storage is modeled. These checks do not validate interrupt latency,
radio timing or association on a C6 board.

### ESP32-C6 radio software timers

The private [timer adapter](../RISCV/Espressif/src/wifi_timer_esp32c6.cpp) binds
the five legacy timer callbacks in the pinned OS table. Its
`_esp_timer_get_time` binding uses the same existing SYSTIMER counter as the
foreground processor, independently of the Timer device lifetime.
It follows the foreground event pattern above. It creates no RTOS timer task,
stack or heap allocation and does not change the existing timer driver.

The station passes a normal `TimerCfg_t` to `Esp32WifiTimerInit()`, choosing an
unused timer DevNo. The configuration has no tick interrupt or additional event
handler. `TimerInit()` claims that device through the existing driver; an
occupied device is refused. One trigger serves all software timers. The counter
stays running until `Esp32WifiTimerShutdown()` calls `TimerPowerOff()`, so its
high-frequency clock remains requested while the adapter is active. Wi-Fi
low-power operation is not implemented by this step.

Initialize the interrupt callbacks first and the event and timer adapters
before radio startup. The event adapter and simple elapsed-time checks do not
require timer initialization. The Timer device provides the wake interrupt
for scheduled callbacks; deadline timestamps come from SYSTIMER. Millisecond
requests are widened before multiplication, including the full uint32 range.

The adapter has 64 fixed records, including initialized but disarmed timers.
An ETSTimer retains its first callback and argument until `timer_done`, matching
the pinned [legacy adapter](https://github.com/espressif/esp-idf/blob/fcae32885b0296b32044cb99ecbdc50d98dddb83/components/esp_timer/src/ets_timer_legacy.c).
Single-shot zero requests run on the next foreground dispatch. Periodic requests
below 50 microseconds select the pinned implementation's 50-microsecond minimum.
Periodic deadlines advance by their period; delayed foreground work retains
missed expirations. Each processing call runs at most 32 callbacks, then queues
another batch if necessary. Equal deadlines retain insertion order.

Timer creation and deletion run on the foreground owner. Arm/disarm also accept
calls from the radio interrupt paths. Their saved-state critical sections
protect the shared 64-bit deadlines and active-list links; the foreground
dispatcher removes a due entry and copies its callback under the same protection.
It releases that protection before invoking the callback. Callbacks can disarm,
rearm or release their own timer. No vendor callback runs inside a timer interrupt.

Only a change to the earliest deadline requests alarm programming. The timer
interrupt records pending work and requests `WifiEvtQue()`; foreground processing
programs the next single-shot trigger. An interrupt that changes the earliest
deadline during alarm programming leaves another work request pending. A full
event queue retains the work for `WifiCheckStatus()` to retry after the queue
drains. Synchronous station waits service pending timers through
`Esp32WifiProcess()` without dispatching unrelated application events.

`Esp32WifiTimerStatus()` reports uninitialized state, invalid arguments/order,
exhausted records or a refused hardware trigger. Errors stay recorded until
shutdown and initialization. The station must check the status during startup
and operation. Stop radio producers before shutdown; shutdown is refused from
a running timer callback. Queued wake events hold no vendor timer pointer and
cannot call a released timer. Keep the owner queue until its accepted events
have been consumed. The private station startup/shutdown implementation now
connects this lifecycle and checks the adapter status after vendor commands.

```sh
python3 -m pip install unicorn pyelftools
python3 tests/esp32/run_wifi_timers.py
```

This check runs the production adapter, C6 Timer driver, interrupt helpers, trap
handler and application event queue at O0 and Os. It covers deadline ordering,
cancellation, callback rearming, periodic catch-up, 64-bit time, long millisecond
requests, fixed-record exhaustion/reuse, occupied timers, full-queue retry,
synchronous completion waits and an interrupt inserting an earlier deadline
during alarm programming. Timer Group counters, alarms and clock registers are
modeled; system clock requests are observed stubs. These checks do not measure
hardware latency, radio timing or Wi-Fi association. Existing C3/C6 TimerTest
board results remain unchanged.

### ESP32-C6 fixed radio memory

The private [memory callbacks](../RISCV/Espressif/src/wifi_mem_esp32c6.cpp)
follow the existing Bluetooth controller's fixed-block pool pattern.
`Esp32WifiMemoryInit()` copies station-supplied pool descriptions and binds the
eleven allocation, release and free-capacity entries in the version-8 OS table.
Other callbacks remain unchanged. No libc heap, RTOS allocator or hidden radio
buffer is used.

The station supplies exclusively owned HP SRAM buffers, with eight-byte-aligned
addresses and block sizes, in nondecreasing block-size order. Up to 16 pools
of 32 blocks each are supported; multiple pools may use the same block size.
Allocation selects a free block in the first suitable pool and can fall through
to a larger pool. Exhaustion returns null. The station's eventual configuration
must select pool sizes and counts together with its radio buffer counts; no
default memory profile or complete radio memory budget has been established yet.

Zero-length allocation returns null. Zeroed allocation clears only the requested
bytes, and array allocation checks multiplication overflow. Resize keeps the
block when it fits; otherwise it reserves a new block, copies the previous
requested length, then releases the old block. Failure preserves the old data
and allocation. Resizing to zero releases it. Free capacity is a per-pool
snapshot of unused block bytes, not the size of one allocatable block.

Pool ownership uses the C6 HP CPU's native atomic OR and AND instructions,
documented in the [C6 Technical Reference Manual, section 1.15](https://www.espressif.com/sites/default/files/documentation/esp32-c6_technical_reference_manual_en.pdf).
This new module does not mask interrupts or call the RISC-V atomic fallback.
The two assembly helpers select the A extension locally, so the surrounding
managed library can retain its existing compiler settings. Metadata remains in
ordinary HP SRAM. Buffer clearing and copying occur after block ownership is
established. Callers must still own a block exclusively while using, resizing
or releasing it.

Initialization runs before radio startup. Reconfiguration requires shutdown,
quiescent callbacks and every allocation released. Invalid pool descriptions or
outstanding blocks cause initialization to fail without changing the previous
pools or OS table. Supplied buffers must remain valid for the radio's lifetime.
The caller must not include cache, ROM reservations, or other live memory in
those buffers. Existing UART, I2C, SPI, timer and Bluetooth drivers are unchanged.

```sh
python3 -m pip install unicorn pyelftools
python3 tests/esp32/run_wifi_memory.py
```

The test executes the production RV32 callbacks at O0 and Os, including the
native atomic instructions. It covers configuration validation, callback-table
preservation, allocation boundaries, all 32 bitmap bits, exhaustion/reuse,
zeroing, overflow, resize failure and reconfiguration. Preempting callback calls
check ownership during allocation, release, clearing and copying; 1,000 mixed
operations per build check data and free-capacity accounting. The object check
rejects heap/atomic-helper imports and CSR instructions. This tests the pool
implementation, not C6 interrupt latency or station startup. The memory module
is included in the managed C6 library and partial archive link. The private
station startup initializes the caller's pools before vendor initialization and
refuses ownership release while any pool blocks remain allocated.

## nRF71 Wi-Fi

The first Nordic Wi-Fi target is the nRF7120x project (`NRF7120E_XXAA`).
Its managed Debug and Release library builds include the shared IPv4 and
socket implementation. Both require lwIP 2.2.0 in `external/lwip` beside
the IOsonata checkout.

The station driver still needs to initialize radio firmware, scan, associate
and transfer frames. It will report link readiness through `NetIntrf` once
the station can exchange data. DHCP and sockets stay in the shared IP layer.
Proceed with nRF71 driver implementation, cross-compilation and host tests
without a board. Only on-board testing waits for nRF71 hardware.

## Current limits

- One active LAN interface and four TCP/UDP socket objects, connected or waiting
  for a peer, on at most two listening ports at a time.
- IPv4 only; Ethernet MTU 1500, maximum UDP payload 1472 bytes. No IP
  fragmentation/reassembly, IPv6 or multicast membership.
- nRF91: `SockIntrfListen` returns false, the modem port only connects to a peer.
- Four received packet chains per socket. TCP applies receive backpressure;
  UDP drops new datagrams when its receive queue is full.
- Four asynchronous DNS query contexts. A timed-out query remains detached
  until lwIP finishes it, so a late answer cannot change a replacement socket.
- Ethernet SockIntrf TLS/DTLS selections, credential storage and LTE
  release-assistance operations return false. The separate native `Tls` wrapper
  supports the PSK and P-256 certificate profiles described below. nRF91 modem TLS/DTLS support is
  unchanged. Shared MQTT uses the selected stream; shared CoAP uses a connected
  UDP interface with the limited profile described below.
- H753 driver: MAC DevNo 0, LAN8742A PHY over RMII, auto-negotiated 10/100 Mbit/s,
  four RX and four TX descriptors. A fatal DMA bus error requires reinitialization.
  Other PHYs, MII and Ethernet power-management modes are not implemented.

Descriptors and frame buffers occupy a 12,544-byte `.eth_dma` section in AXI
SRAM at `0x24000000`, outside DTCM. Each descriptor occupies one 32-byte cache
line. The driver maintains descriptor/buffer cache lines if D-cache is enabled.
An application linker script must retain this section in DMA-accessible SRAM.
The supplied H753 linker script already does this. The MCU's normal data/stack
remain in DTCM; callers may pass DTCM buffers because transfers copy frames.

LPC54628 driver: the same MAC and DMA design (DevNo 0, RMII, auto-negotiated
10/100 Mbit/s, four RX and four TX descriptors, a fatal DMA bus error requires
Reset), with a LAN8720A (LPCXpresso54628) or LAN8742A PHY. Its descriptors and
buffers (12,416 bytes) and the lwIP pools are in the `.ram2` section, SRAM1 to
SRAM3, which `gcc_lpc54628.ld` places in RAM2: the LPC54628 library defines
`IOSONATA_LWIP_POOL_SECTION=.ram2` for `include/net/lwip/arch/cc.h`. SRAM0
keeps the data, the heap and the stack. The tail pointers follow the NXP SDK
examples. No hardware result yet.

## Secure socket implementation status

`SockIntrfCfg_t` already selects TLS/DTLS, a security tag, peer verification
and a hostname. `SockIntrfCredWrite/Delete/Exists` already define credential
operations. The nRF91 implementation delegates these to the modem, including
hostname verification settings and modem credential storage. In contrast,
`src/net/ip_lwip.cpp` accepts only TCP/UDP and returns false for credentials.
Changing the protocol enum alone cannot enable encrypted Ethernet traffic.

The generic crypto interfaces already provide RNG, AES authenticated
encryption, SHA-256/HMAC, streaming hashes, P-256 agreement and signatures.
H753 supplies its existing RNG/CRYP/HASH providers and software P-256; WBA
has its own providers. Secure networking must reuse those interfaces and
keep controller access in the MCU ports.

### Modem TLS MQTT examples

The separate `MqttTlsDemo` projects for
[nRF9160](../ARM/Nordic/nRF91/nRF9160/exemples/MqttTlsDemo/README.md) and
[nRF91x1](../ARM/Nordic/nRF91/nRF91x1/exemples/MqttTlsDemo/README.md) run the
shared `exemples/net/mqtt_generic.cpp` application over the modem's TLS 1.2
socket at `test.mosquitto.org:8883`. Setup requires CA-chain and hostname
verification before exposing the connected `DeviceIntrf` to MQTT. The shared
protocol source is unchanged, and there is no plaintext fallback.

The profile prepares a public demonstration CA in dedicated modem tag 42420
while LTE is offline, then reconnects. A reported existing CA is reused by
default; an explicit setting forces replacement. The presence query does not
compare CA contents, and a false result can include a listing failure, after
which setup attempts the configured CA write. Reserve the tag for this demo.
This provides server authentication without a client certificate or MQTT
account login. Nordic documents that modem firmware `mfw_nrf9160_1.2.8` and
`mfw_nrf91x1_2.0.1` do not enforce server certificate expiry; this profile does
not add validity-date checking. The
[generic example guide](network-protocol-examples.md#mqtt-over-modem-tls)
records the exact settings, CA origin/fingerprint, Nordic references,
credential lifecycle and negative-test procedure. Native TLS 1.3 PSK/certificate profiles and
plaintext CoAP remain separate.

The maintainer's nRF91x1 `MqttTlsDemo` log with `mfw_nrf91x1_2.0.1` confirms
CA storage at tag 42420, roaming LTE-M registration, a verified TLS 1.2
connection to `test.mosquitto.org:8883`, QoS 1 subscription and checked
self-echoes. It also contains three `echo payload or QoS mismatch` application
failures, at checked counters 4, 5 and 6. Fresh verified TLS/MQTT sessions and
successful echoes followed the first two failures through the application's
30-second reconnect policy. The reported `mqtt_error=0 mqtt_result=0` fields
do not establish the cause, which remains unresolved. The
[detailed hardware record](network-protocol-examples.md#hardware-evidence-for-the-modem-tls-mqtt-example)
preserves the session counters and observed scope. That initial log does not
establish a clean extended run. Negative CA/hostname checks and nRF9160
modem-TLS hardware validation remain unestablished. No fresh automated ARM
compile/link result is claimed.

A follow-up run reused the stored CA and logged a rejected publication with
`qos=0 dup=0 len=22 expected_seq=00000004`. This identifies the failing QoS
check for that occurrence. The payload hex and failure summary were truncated;
the full received sequence, publication origin and console truncation cause
remain unresolved. The detailed record includes an independent subscriber
capture procedure. The strict QoS 1 echo check remains in place.

A subsequent run with client `iosnet00c6a7784c9623aa` showed QoS 0,
22-byte publications rejected after checked counters 1, 2 and 6 across the
initial session and two reconnects, with failures reaching 3. The second
payload dump contains only 40 hex characters instead of the required 44;
other dumps and summaries are also incomplete. Full payload equality,
publication origin and the console truncation cause remain unestablished.
No PC observer result has been supplied.

The generic example now separately logs and counts a non-retained exact-topic
QoS 0 copy only when its complete payload matches the current payload and
that QoS 1 exchange has already completed. It does not count the copy as a
checked echo or allow it to satisfy an outstanding exchange. A new publication
or session reset revokes that eligibility; other non-retained QoS 0 messages
on the exact test topic still fail. This changes the example's handling of an
extra copy. The shared MQTT protocol and TLS verification remain unchanged.
The supplied hardware logs do not establish that their incomplete payloads
qualify or that this policy resolves the observed failures.

A later nRF91x1 capture with client `iosnetbd19c00cd4898c0a` first reached
ten verified QoS 1 self-echoes with `failures=0`. The continuation of that
same run reached 990, with every supplied checkpoint still reporting zero
failures. It reused the stored CA at tag 42420 with `mfw_nrf91x1_2.0.1` and
reported a verified TLS 1.2 connection to `test.mosquitto.org:8883` over
roaming LTE-M. No extra-copy, rejection or reconnect line appears in the
continued capture. This confirms operation through 990 checked exchanges;
it does not demonstrate the additional-copy path, deliberate recovery or
negative CA/hostname checks, or resolve the earlier publication origin and
console truncation. The
[follow-up hardware record](network-protocol-examples.md#follow-up-continued-run-without-failures)
preserves this result separately from the earlier failures, without inferring
a measured duration.

A subsequent nRF9151 DK run with `mfw_nrf91x1_2.0.4` completed the optional
radio-off/on recovery test. The deliberate interruption produced network
down at checked 12 with failures 1, followed by unregistration. After
radio-on and fresh roaming LTE-M registration, verified modem TLS and MQTT
reconnected using the same client ID and topic. A new checked echo advanced
the counter to 13 with failures still 1. The continuation of that same run
reported every tenth checkpoint from 20 through 90 with failures still 1:
78 verified exchanges after the interruption at checked 12, with no further
failure, reconnect or startup message in the supplied continuation.
This confirms one controlled offline/online recovery without an observed
board reset. Actual RF coverage-loss recovery and repeated-cycle reliability
remain unestablished.
The [recovery hardware record](network-protocol-examples.md#follow-up-controlled-radio-offon-recovery)
preserves the exact identity and event sequence. An earlier reported stop
on the same modem firmware remains unresolved.

### Native TLS 1.3 client

`net/tls.h` and `src/net/tls.cpp` implement a shared TLS 1.3 client.
The `Tls` DeviceIntrf wraps a connected TCP `SockIntrf`, following the layered
interface pattern. The existing socket TLS/DTLS protocol selections and credential
storage remain unsupported by lwIP; selecting that enum does not select this
client. The nRF91 modem's TLS/DTLS path is separate from this native client.

The client offers TLS 1.3 and `TLS_AES_128_GCM_SHA256`. A null
`TlsCfg_t::pCert` selects external PSK. In PSK mode, a non-null `pKeyAgree`
requires `psk_dhe_ke` with a fresh P-256 key pair and rejects a PSK-only server
response. Without this engine it offers only `psk_ke`, which has no forward
secrecy and requires server support for PSK without DHE. A non-null `pCert`
selects server certificates and requires P-256 key agreement, a DNS server
name, a trust-anchor configuration and empty PSK/identity fields. There is no
fallback between authentication profiles.

DTLS, early data, session resumption, client certificates and HelloRetryRequest
are not implemented. Unsupported negotiation fails. This is a limited TLS
profile; no complete TLS feature coverage or independent security audit is
claimed.

The caller supplies existing synchronous `HashEngine`, `MacEngine`, `AeadEngine`
and security-grade `RngEngine` instances. PSK-DHE additionally uses an enabled,
synchronous `KeyAgreeEngine` supporting P-256, configured with its secure RNG.
Its context must fit `CRYPTO_KEYCTX_MAX` and the alignment of `uint64_t` storage.
The engine validates the peer point; TLS clears its ephemeral context after
agreement and on failure/reset. No duplicate crypto implementation,
controller access, system allocation, RTTI or exceptions are introduced. Provider
errors, including BUSY, abort the connection; async providers are rejected.
PSKs contain 16..64 bytes, identities 1..128 bytes, and optional SNI at most
253 bytes. The application provisions and owns the credentials. SNI is a routing
hint; authentication is possession of the PSK. Use independently provisioned
high-entropy keys, not the public demo credential.

`TlsInit` consumes credentials and queues ClientHello. Call `TlsProcess` from
one foreground owner with a wrapping millisecond timestamp and current TCP-open
state. It performs at most one transport write and one read per call. Transport
calls must return synchronous byte counts; their own blocking duration still
applies. `Connected()` becomes true only after server Finished authentication
and submission of client Finished. Application data uses the normal `DeviceIntrf`
Rx/Tx helpers. Tx accepts at most 1024 plaintext bytes into its fixed output
buffer; retry the remainder. Accepted bytes are queued, not necessarily delivered.
This initial interface is polled; it does not publish TLS event callbacks.

`TlsDev_t` holds a 16645-byte input record buffer, a 1046-byte output buffer,
two internal 2048-byte handshake/transcript buffers, keys, connection state
and a fixed key-agreement context. Certificate mode also holds the DNS name
and certificate-verification state. Optional caller-owned work buffers in
`TlsCertCfg_t` allow larger certificate messages: up to 32768 bytes for one
handshake message and 65536 bytes for the transcript. Pointer and size must
both be supplied; disjoint storage must remain live until reset. The internal
2048-byte buffers remain in the context even when external buffers are used.
The receiver supports the TLS 1.3 maximum ciphertext record size. Messages
exceeding the configured buffers fail without allocation. Received tickets
are checked and discarded. Target linker maps determine total RAM use,
including crypto engines, stack and application buffers.

Handshake and pending-output deadlines use `TlsCfg_t::Timeout`. KeyUpdate is
handled, including requested responses. A conservative cap of 2^20 records per
traffic key aborts the connection before sequence reuse; the application can
reconnect. Bad authentication never exposes plaintext. Failed sessions wipe
record buffers, transcript and secrets, and require reinitialization. On failure
the caller must close the raw transport; this initial client does not send a
fatal TLS alert. `TlsClose` queues close_notify once output has drained;
continue processing until TLS_CLOSED, then close TCP. An unannounced TCP EOF
is an error, not an authenticated close. `TlsReset` wipes the context's sensitive
storage without closing the caller-owned transport.

Mbed TLS is not a dependency of this client. The earlier upstream Mbed TLS
installer addition has been removed; existing Nordic SDK and standalone PSA
crypto dependencies are unchanged. Existing external checkouts are not deleted.

Host validation: `python3 tests/net/run_tls.py` compiles the actual TLS and
software crypto sources at O0/O2 under ASan/UBSan. It checks fragmented records
and handshakes, malformed records, bad tags and Finished values, insecure/failed
RNG, deadlines including timer wrap, backpressure, EOF, key updates, size limits,
secret wiping, and the C header. OpenSSL 3 provides an independent live server
for 19/1024/4096/16000-byte reverse echoes, one-byte I/O, wrong-PSK rejection and
context reuse across connections in both PSK-only and P-256 PSK-DHE modes.
The O2 run also checks 20 consecutive PSK-DHE connections against one OpenSSL
process, verifying all four echo lengths on each connection.
DHE checks include malformed/duplicate shares, invalid peer points, missing
shares (downgrade rejection), key-context bounds, provider failure and wiping.
The host runner uses the existing micro-ecc checkout; `UECC_ROOT` can override
its location. The maintainer's H753 TLS hardware results are recorded below.

DTLS, broader certificate/algorithm support, credential-tag integration and
independent security review remain future work.
The shared protocol/crypto separation allows this component to move with the
communications code into Voci when the ecosystem is ready.

#### P-256 server-certificate profile

`include/crypto/x509.h` and `src/crypto/x509.cpp` verify a bounded DER X.509 v3
chain using the existing synchronous SHA-256 and `SignEngine` interfaces.
TLS uses that verifier for the server chain and verifies CertificateVerify
and Finished before exposing application data. The C API and `Tls` wrapper
use the same implementation. No certificate parser, crypto provider or MCU
implementation is embedded in MQTT.

The caller supplies `TlsCertCfg_t` with an enabled P-256 `SignEngine`, a
caller-owned array of DER CA certificates, a nonzero trusted UTC Unix time and
optional work buffers. `TlsCfg_t::pServerName` is used for SNI and DNS SAN
verification. Configurations and the name are copied by `TlsInit`; CA arrays,
DER bytes and work buffers must remain available until `TlsReset`. Time is
sampled by the application for each new connection. It must come from a trusted
clock or provisioning source; an unchecked network timestamp is not sufficient.

The first profile supports:

- Up to four ordered peer certificates and eight configured CA anchors, with
  at most 4096 DER bytes per certificate and 253 bytes per DNS reference name.
- Uncompressed P-256 public keys and ECDSA/SHA-256 signatures throughout the
  path. Leaf-to-root order is required; issuer and subject DER names must match.
- Certificate validity dates, CA/basicConstraints, path length, key usage and
  serverAuth extended key usage, including the selected configured anchor's
  restrictions and validity dates.
- ASCII DNS SAN matching without case. A wildcard can replace only the full
  leftmost label and matches one label. IP literals, trailing dots, Unicode
  names and common-name fallback are unsupported.

The selected CA is trusted by application configuration; its self-signature
is not needed to establish that trust. RSA, Ed25519, other curves/hashes,
alternate path building and certificate downloading are unsupported. Unknown
critical extensions fail. Name constraints, policy constraints/mappings and
inhibitAnyPolicy fail even when marked noncritical. No CRL or OCSP status is
fetched or checked, so successful validation does not establish revocation
status. `TLS_ERROR_CERTIFICATE` and `Tls::CertificateError()` report chain
verification failures separately from TLS record/protocol errors.

The new
[MqttCertDemo](../ARM/ST/STM32H7xx/STM32H753/exemples/MqttCertDemo/README.md)
project runs the unchanged shared MQTT protocol over this TLS profile and
H753 Ethernet TCP. Its generic setup pumps TLS in the foreground and waits
for authentication before MQTT initialization. It uses a generated local
P-256 CA/server certificate and runtime UTC provisioning through the physical
console. A missing CA header or missing UTC prevents connection startup;
there is no plaintext or time-validation fallback. The generic setup can also
layer native TLS over the selected LTE TCP or custom stream implementation.
Both nRF91 library projects include native TLS/X.509 source links, while their
existing `MqttTlsDemo` projects continue selecting modem TLS.

`tests/net/run_tls_cert.py` passed at O0/O2 with ASan/UBSan and OpenSSL 3.0.13.
It exercised direct, intermediate and included-root chains; 1/7/65536-byte TCP
transfers; 19/1024/4096/16000-byte authenticated echoes; and 20 reconnects to one
server. A roughly 3 KB leaf certificate succeeded with caller-owned buffers
and failed with the internal buffer limit. Wrong trust, hostname, time, key
usage and signatures were rejected. These runs used the shared TLS/X.509
implementation and real crypto with local OpenSSL peers.

`tests/net/run_native_tls_demo.py` checks
the new project's source links, real board-header syntax, provisioning helper,
UTC parser and timer wrap, pending/failed TLS setup and MQTT startup ordering
at O0/O2 with ASan/UBSan. Its setup tests substitute TLS and hardware operations;
they do not perform a cryptographic handshake. No fresh ARM compile/link or
native certificate hardware result is claimed by these host checks.

## Small web server

`HttpServer` (`include/net/http_server.h`, `src/net/http_server.cpp`) serves HTTP/1.1
on `SockIntrf`. It knows nothing of Ethernet: a network needs only a `SockIntrf`
port that implements `SockIntrfListen`. The application gives a table of routes
and the memory; it uses no heap. `exemples/net/http_server.cpp` is the example,
with the projects `EthernetHttpServer` for NUCLEO-H753ZI and LPCXpresso54628.

```cpp
static void StatusHandler(const HttpRequest_t *pReq, HttpResponse_t *pRsp, void *pCtx)
{
	pRsp->pType = "application/json";
	HttpPrintf(pRsp, "{\"uptime_ms\":%lu}\n", (unsigned long)TimerGetMilisecond(&s_Timer));
}

static const HttpRoute_t s_Routes[] = {
	// Path, methods (0 for GET), type, fixed body, its length, headers, handler, context
	{ "/", 0, "text/html", s_IndexPage, sizeof(s_IndexPage) - 1, nullptr, nullptr, nullptr },
	{ "/status", 0, nullptr, nullptr, 0, nullptr, StatusHandler, nullptr },
};

alignas(4) static uint8_t s_HttpMem[HTTP_SERVER_MEMSIZE(2, 1536)];
static const HttpServerCfg_t s_HttpCfg = {
	.Port = 80,
	.pRoutes = s_Routes,
	.NbRoute = sizeof(s_Routes) / sizeof(s_Routes[0]),
	.pMem = s_HttpMem,
	.MemSize = sizeof(s_HttpMem),
	.NbConn = 2,
	.Timeout = 0,
};

s_Http.Init(s_HttpCfg);
// Then, from the foreground, every 10 ms for example
s_Http.Process(TimerGetMilisecond(&s_Timer));
```

- A route matches the exact path of the request. A `nullptr` path matches any and
  goes last. It serves its fixed body, or a handler builds the response.
- GET routes also answer HEAD. A path with no route gets 404, a method the route
  does not list gets 405 with `Allow`.
- A handler builds its body in the free part of the connection buffer with
  `HttpPrintf`, or points `pData` at its own memory. It can set the status, the
  type and more header lines. `HttpParamGet` reads a query or a form body,
  `HttpHeaderGet` a header.
- It holds up the foreground while it runs, as any other event.

How it behaves:

- `BuffSize` limits one request, head and body together. Too long a head gets 431,
  too long a body 413. Browsers send 500 to 1000 bytes of head.
- Each connection answers one request and closes. `NbConn` requests are in progress
  at once and each uses a socket; four exist. When all are in use, the connection
  attempt of another client gets no answer and TCP tries again about a second later.
  A browser loading a page with many parts will show that delay.
- A peer sending no complete request by the time limit gets 408. One not taking
  the response is dropped at the same limit, without holding up the others.
- A pass sends at most one TCP window, about 5.8 KB, so the time between
  `Process` calls sets the rate. At 10 ms that is about 580 KB/s.
- When the network goes down, connections end and the server takes new ones when
  it returns, with nothing for the application to do.

It is plain HTTP, with no TLS and no authentication. Anyone reaching the port can
call the routes, so use it only on a network that is trusted. Not supported:
keep-alive, chunked transfers, and a client that closes its sending side before
reading the response (it gets none).

Memory for two connections of 1536 bytes is about 4 KB. `EthernetHttpServer` is
57.5 KB of code and constants on H753 in Release, against 49 KB for `EthernetDemo`.

## Shared MQTT client

`include/net/mqtt.h` and `src/net/mqtt.cpp` implement MQTT 3.1.1 over an
injected, already-connected synchronous `DevIntrf_t`. The C API keeps all state
in caller-owned `MqttDev_t`; the C++ `Mqtt : Device` wrapper calls that same
implementation and accepts `DeviceIntrf *`. It is a protocol client, not another socket driver.
Use a TCP SockIntrf or an authenticated Tls interface. No controller, lwIP,
broker or crypto implementation is copied into MQTT.

The initial profile supports clean-session CONNECT/CONNACK, optional username
and binary password, QoS 0/1 publish and receive, retained publications,
one-filter SUBSCRIBE and UNSUBSCRIBE, acknowledgements, PINGREQ/PINGRESP and
DISCONNECT. Topic names and filters are checked for UTF-8 and wildcard placement.
QoS 2, persistent sessions, automatic retransmission across reconnects, Will
messages, MQTT 5 and MQTT-SN are not implemented. Subscriptions must be renewed
after reconnect. Do not interpret a successful enqueue as broker delivery.

The client has one output packet, one outstanding acknowledged operation and
one received-message view. Each packet's Remaining Length is limited to 1024
bytes, including topic and packet identifier overhead. Both buffers and all
state are embedded in the context; no heap, exceptions, RTTI or RTOS is needed.
Outgoing calls copy their arguments and return false when busy or invalid.
Malformed, unsupported or oversized received packets fail the session.

Call `Process(now, transportOpen)` frequently from the same foreground owner
as IP/TLS. It makes at most one write and one read per call; underlying
synchronous transport blocking and MaxRetry still apply. Set MaxRetry to zero
for bounded polling. When TLS is selected, pump TLS before MQTT and pass the
TLS readiness state. Never interleave raw application writes on that stream.

`Message()` returns a borrowed topic/payload view; the topic is length-delimited,
not NUL terminated. Consume it promptly, then call `Release()`. For QoS 1,
Release accepts ownership and permits PUBACK to be sent. Holding a message
applies backpressure and prevents processing later packets, including PINGRESP.
QoS 1 may deliver duplicates; the application must tolerate them. `Busy()`
remains true until output and any required acknowledgement/control reply have
completed. After SUBACK, `Result()` is the granted QoS or 0x80 for a refused
subscription. A refused subscription does not close the MQTT connection.

Timeout covers CONNECT, pending output/acknowledgement and a partially received
packet. Timestamps wrap as uint32_t milliseconds; Timeout must be 1..INT32_MAX.
KeepAlive is in seconds; zero disables it. Failure wipes buffered credentials
and messages. The caller closes the transport and initializes a fresh session.
Reset does not close an injected transport. Disable pauses only the C++ pump;
deadlines continue to elapse. DISCONNECT completion means accepted by the
transport: with TLS, finish flushing its output and perform TLS close_notify
before closing TCP.

`python3 tests/net/run_mqtt.py` checks wire fixtures, partial transfers, binary
payloads, QoS acknowledgements, malformed packets, UTF-8, buffer bounds,
keepalive, timeout wrap, EOF and wiping at O0/O2 with ASan/UBSan, plus the C header.
With Mosquitto installed (or MOSQUITTO pointing to it), it also runs a localhost
broker test. The TLS variant requires OpenSSL 3 and the existing micro-ecc
checkout (UECC_ROOT overrides its path). It uses an OpenSSL TLS 1.3 PSK-DHE
endpoint forwarding to Mosquitto, because the tested Mosquitto 2.0.18 PSK
listener does not accept TLS 1.3. This is a host test, not a production proxy.

The H753 EthernetTcpDemo includes an optional MQTT subscribe/self-publish test.
See its README for broker setup and firmware configuration. Plaintext and
TLS-protected MQTT echo, broker/cable recovery and wrong-PSK rejection passed
the hardware checks recorded below. The earlier intermittent TLS failure remains
unresolved. Both nRF9160 and nRF91x1
library projects now include the shared MQTT header and source.

### LTE MQTT public-broker example

[LteMqttDemo](../ARM/Nordic/nRF91/nRF9160/exemples/LteMqttDemo/README.md)
links `exemples/lte/lte_mqtt.cpp` and runs the same shared MQTT client over the
nRF9160 TCP socket. Its default board is Thingy:91 with the existing
UART0 console bridge, at 1000000 baud. The default peer is `test.mosquitto.org:1883`;
the [broker's published settings](https://test.mosquitto.org/) identify this as
an unauthenticated plaintext MQTT listener.

The application generates a random client suffix with the existing Nordic RNG,
subscribes at QoS 1 to its own `iosonata/lte/<suffix>/echo` topic, and publishes
synthetic test payloads every 10 seconds. It checks the returned topic/payload
and subscribes again after reconnecting. The suffix avoids ordinary client/topic
collisions; it does not make a public topic private. Use this for connectivity
checks, not confidential telemetry or broker performance measurements.

This demo does not enable TLS. The public broker's encrypted listeners use
X.509 certificates, which are not part of the external-PSK profile. The native
certificate profile above has its own configured trust, time and algorithm
requirements. Changing the port to 8883 alone does not make this demo encrypted.
The nRF91 modem's separate credential/TLS operations remain available to an
application that explicitly configures and validates that path.

`python3 tests/net/run_lte_mqtt.py` passed host syntax with the actual Thingy:91
board header and Nordic RNG declaration using an empty `nrf.h` host stub.
O0/O2 ASan/UBSan checks use the actual application and shared MQTT client with
1/7/1024-byte stream fragments, both PUBACK/self-echo arrival orders, duplicate,
stale, retained, unrelated and malformed messages, QoS 0 rejection and
subscription downgrade/refusal. They also cover sequence/clock wrap, blocked
I/O and deadlines, random identity failure/stability, timer queue refusal and
socket/registration/modem recovery with fresh CONNECT and SUBSCRIBE. Target
interfaces are replaced by host test implementations.
The default target is `nrf9160`; `--target nrf91x1` selects the nRF9151/nRF9161
DK board configuration. That host variant also passed at O0/O2 with ASan/UBSan.

The shared MQTT wire suite and C header check also passed in this session.
Optional Mosquitto interoperability checks were skipped because the executable
was unavailable. Public-host DNS resolution was unavailable in the environment,
so these host checks add no live public-broker or fresh automated ARM
compile/link result. The maintainer's initial failed hardware run and successful
nRF9160 retest after the socket corrections are recorded below.

Protocol reference: [OASIS MQTT 3.1.1 plus Errata 01](https://docs.oasis-open.org/mqtt/mqtt/v3.1.1/errata01/os/mqtt-v3.1.1-errata01-os-complete.html).

## Shared CoAP client

`include/net/coap.h` and `src/net/coap.cpp` implement an RFC 7252 unicast client
over an injected, already-connected synchronous UDP `DevIntrf_t`. The C-callable
functions keep protocol state in caller-owned `CoapDev_t`; the C++
`Coap : Device` wrapper accepts `DeviceIntrf *` and calls those same functions.
As with MQTT, the shared
implementation is compiled from a `.cpp` file and has no separate C++ protocol
implementation. The client does not include controller access, lwIP or modem
calls.

### Supported operations and limits

The initial profile supports GET, POST, PUT and DELETE; confirmable (CON) and
non-confirmable (NON) requests; piggyback and separate responses; empty ACK;
Reset; and confirmable retransmissions. There is one outstanding request per
context (NSTART=1). Applications must coordinate multiple contexts addressing
the same server. Response codes in the 2.xx, 4.xx and 5.xx classes are delivered
as ordinary responses; an application decides which code it expects.

The client matches responses by the connected peer and its eight-byte token.
A piggyback ACK must also carry the current request message ID. An empty ACK
stops request retransmission while the client waits for a separate response.
Separate CON responses are acknowledged, including a CON response to a NON
request. A request using CON may also receive a separate NON response.

The complete datagram is limited to **1152 bytes**, including the four-byte
header, token, options and payload marker. There are at most **16 options**.
The receiver reads into a 1153-byte buffer so a truncated oversized datagram
cannot be accepted as a complete supported packet. State, the request/response
buffer, receive buffer and four duplicate records reside in the context. There
is no heap, exceptions, RTTI or RTOS dependency.

The client remembers the last four accepted CON response message IDs for up to
247 seconds. It acknowledges duplicates still in that cache without delivering
the response again. Older, evicted or expired unexpected CON responses may
receive Reset; the cache does not promise unlimited duplicate retention.

There is no DTLS, OSCORE, Observe, blockwise transfer, proxy, multicast, CoAP over
TCP or embedded server engine. The bounded `CoapEncode` and `CoapDecode` helpers
are also available for message encoding/decoding; they do not implement a
server. The native TLS stream wrapper cannot encrypt CoAP UDP traffic.

### Datagram transfers and ownership

Call `CoapInit` after the UDP socket is connected and set its `MaxRetry` to zero.
Each `RxData` must consume one datagram, discarding a truncated tail. Each
`TxData` must accept the complete datagram or return zero; negative asynchronous
results and short positive writes are unsupported and report a transport error.
The client pairs the normal StartRx/RxData/StopRx and StartTx/TxData/StopTx hooks
once per transfer. It does not accumulate reads or retry a partial write as if
the interface were a byte stream. The connected transport filters remote
addresses and ports; do not inject an unfiltered or shared receive stream.

`CoapProcess(now, transportOpen)` performs at most one datagram read and one
write per call. Call it frequently from the same foreground owner as IP, passing
the current socket `Connected()` result. Synchronous transport calls can still
block up to their configured timeout. Do not call the client from an ISR or
concurrent callback, and do not interleave another protocol's reads/writes on
its socket. There are no CoAP event callbacks in this initial implementation.

`Request()` copies options and payload before returning. Invalid requests return
false without starting an exchange; a busy rejection leaves the existing
exchange unchanged. A ready client can also be waiting for the peer's probing
rate limit; `RetryAfter(now)` reports that wait and `Request()` then returns
false with `COAP_ERROR_RATE`. `Response()` returns a borrowed view into
retained bytes.
Tokens, options and payloads are length-delimited, not NUL-terminated strings.
Consume the response before `Release`, `Cancel`, `Reset` or reinitialization.
Continue pumping while holding a response so duplicate CON packets can be
acknowledged. A pending ACK can keep `Busy()` true until the transport accepts
it, including after `Release()`.

`Release()` releases a response or failed exchange and preserves the peer's
message-ID, duplicate and probing-rate state for another request. `Cancel()`
abandons local request state but cannot undo an operation already sent. `Reset()` clears the
context without closing the caller-owned socket. A fresh initialization after
reset requires a fresh UDP endpoint, normally a closed/reopened socket with a
new ephemeral source port; do not reset message IDs on a live endpoint.
Carry any remaining `RetryAfter()` wait across endpoint replacement so a reset
does not bypass the rate limit for an unresponsive peer.
The C++ `Disable()` pauses the pump, while deadlines continue to elapse.

### Options, randomness and timing

Requests take an ordered array of raw option-value spans. Use one Uri-Path
option per path segment and one Uri-Query per query component. Values are
decoded bytes, not percent-encoded URI text, and an empty final Uri-Path
represents a trailing slash. The library does not hide a URI parser. Integer
request options use the shortest big-endian encoding; zero has an empty value.
Callers must supply valid normalized UTF-8 in string-valued request options.
The raw option helpers do not validate or normalize incoming text; applications
interpreting those spans as text must handle that themselves.
The supported request options are If-Match, Uri-Host, ETag, If-None-Match,
Uri-Port, Uri-Path, Content-Format, Uri-Query, Accept and Size1, with their
RFC-defined lengths and repetition rules. Uri-Path segments `.` and `..` are
rejected; normalize the path before constructing its options.

Responses expose ETag, Location-Path, Content-Format, Max-Age, Location-Query,
Size1 and unknown elective options. Unknown or invalid critical response
options fail the exchange; a CON response is rejected with Reset. Invalid or
misplaced elective options and surplus repetitions of non-repeatable elective
options are ignored. Response integer options may include leading zero bytes.
Unsupported reserved Location extensions (options 128, 132, 136 or 140 together
with Location-Path/Location-Query) reject the response under
[RFC erratum 4949](https://www.rfc-editor.org/errata/eid4949).
Malformed or unrelated packets do not replace a valid response or complete the
pending request. Oversized matching responses report a limit error.

The caller supplies an already-enabled synchronous instance of the existing
`RngEngine`. It generates the initial message ID, eight-byte request tokens and
the randomized initial retransmission interval. Provider errors report
`COAP_ERROR_RANDOM`; asynchronous providers are rejected. The H753 demo reuses
the existing STM32 hardware RNG. Plaintext CoAP has no peer authentication.
Message IDs advance through the 16-bit space. After exhausting that space, the
client requires a full 247-second quiet period after the last ID allocation or
request transmission before reusing IDs on that endpoint.

A CON request starts with a randomized 2..3-second acknowledgement timeout.
Up to four retries double that interval, preserving the same datagram, message
ID and token. Retransmissions end after the 45-second maximum transmit span;
the full acknowledgement wait can reach 93 seconds. An empty ACK ends those
retries but leaves the response deadline active. `CoapCfg_t::Timeout` bounds the
entire request from enqueue, including local send backpressure and separate
response waiting, and may shorten the exchange. It must be 1..INT32_MAX
milliseconds. Timestamps use wrapping `uint32_t` milliseconds. The H753 demo
sets 95 seconds so the normal confirmable retry schedule can finish.

`CoapCfg_t::ProbingRate` limits new requests to an unresponsive peer in bytes per
second; zero selects the RFC default of **1 byte/second**. Accepted request
datagrams and retransmissions accrue a wait measured from the first send.
Matching responses or Reset establish that the peer is responsive and clear
that wait. Timeout, `Release()` and `Cancel()` retain it. After a failed
exchange, wait for `RetryAfter(now)` to reach zero before another request;
the protocol continues to acknowledge duplicate responses while being pumped.
Applications using multiple contexts for one peer must coordinate their
combined traffic and preserve pending waits across resets.

The H753 demo explicitly sets `COAP_DEMO_PROBING_RATE` to 1024 bytes/second for
its controlled Ethernet LAN, an application-specific parameter permitted by
RFC 7252 section 4.8.1. This is not the library default. Set it to zero to use
the default 1-byte/second probing rate. Normal replies clear the wait, so this
parameter does not limit traffic to a responsive server.

### CoAP examples and checks

[EthernetCoapDemo](../ARM/ST/STM32H7xx/STM32H753/exemples/EthernetCoapDemo/README.md)
links the shared
`exemples/net/coap_demo.cpp`. It checks GET/POST/PUT/DELETE, binary CON/NON echoes,
an expected 4.04 and a delayed separate response, then continues without
resetting the board after reported network/exchange failures. Its README gives
the build settings, PC command and expected console lines.

[LteCoapDemo](../ARM/Nordic/nRF91/nRF9160/exemples/LteCoapDemo/README.md)
links `exemples/lte/lte_coap.cpp` through the existing nRF9160 modem UDP socket.
Its default board is Thingy:91, with the existing UART0 USB console bridge,
at 1000000 baud. `COAP_DEMO_PUBLIC_TEST = 1` sends read-only CON GET requests to
`coap.me:5683/test`; this public client-test service is described at
[coap.me/about](https://coap.me/about). It checks 2.05 Content and reports the
payload length without requiring a fixed public response body. This checks
DNS/UDP/CoAP reachability and does not replace the full helper exercise.

Set `COAP_DEMO_PUBLIC_TEST` to `0` and select a controlled, reachable helper
address for the same eight-step method/binary/separate-response exercise as
EthernetCoapDemo. The Ethernet PC's private `10.5.5.51` address needs an explicit
route or public UDP forwarding from ordinary cellular Internet. The default
request interval is 10 seconds, and unanswered-peer pacing retains the
library's 1-byte/second default. This is a standalone LTE test; it does not
start BLE.
The nRF9160 and nRF91x1 libraries include shared CoAP, and both target families
have dedicated demo projects listed above. The nRF9160 project uses its
existing secure-image CryptoCell RNG configuration. The nRF91x1
`LteCoapDemo` project reuses the same application for the nRF9151 DK and
nRF9161 DK; its ARM build and hardware validation remain pending.

`Python/coap_server.py` uses the independent aiocoap implementation for the PC
peer. It serves `/hello`, `/echo`, `/value` and `/slow`, with plaintext UDP on
5683. Install `aiocoap==0.4.17` in the Python environment, then pass the PC's
explicit interface address with `--host`. Its default loopback address serves host
tests. The helper is a test resource server, not an embedded IOsonata server or
an encrypted deployment service.

Host validation passed at O0/O2 with ASan/UBSan using the actual CoAP,
`DeviceIntrf` and `Device` sources. The checks include the C header and C++
lifecycle, fixed wire fixtures, 8000 bounded parser inputs, malformed options,
MID/token matching, exact 1152-byte acceptance and 1153-byte rejection, copied
request data and stable held responses. They also exercise ACK backpressure,
retransmission timing and stalled pumps, wrapping clocks, cache expiry,
message-ID reuse guard, probing-rate waits across failure/release/cancel,
Location-option erratum handling, transport failures and transfer-lock release.

Independent aiocoap 0.4.17 tests passed over real localhost UDP, both directly
and through a packet-loss proxy. They cover GET/POST/PUT/DELETE, CON/NON binary
echoes up to 1000 payload bytes, 4.04 and an empty ACK followed by a separate
CON response. Dropping the first piggyback response causes a request retry.
Dropping the first ACK for a separate response causes a server retransmission,
which the client acknowledges after the application has released its response.

Run `python3 tests/net/run_coap.py --require-interop` with aiocoap installed to
repeat all checks. Without that flag, a missing aiocoap dependency skips the
live interoperability checks explicitly. The runner does not download
dependencies. A host C++23 syntax check of the application with the actual H753
board configuration also passed.

`python3 tests/net/run_lte_coap.py` passed the LTE application host syntax check
with the actual Thingy:91 board header and Nordic RNG declaration, using an
empty `nrf.h` host stub. Its O0/O2 ASan/UBSan checks cover registration-loss
close/reopen, pacing retained across repeated modem faults and clock wrap,
30-second failed-initialization retry, timeout recovery retaining a live UDP
endpoint, timer queue refusal/coalescing and empty-host startup without LTE.
Both the public GET and full helper profiles pass; public-profile fixtures also
check the configured path, variable response content, response-code/size errors,
recovery and 10-second request spacing. The default target is `nrf9160`;
`--target nrf91x1` selects the nRF9151/nRF9161 DK board configuration, which also
passed at O0/O2 with ASan/UBSan. These use substitutes for target hardware.
The implementation environment could not resolve the public endpoints, so
those host checks did not establish public reachability. A subsequent
maintainer run of the new generic `CoapDemo` on nRF91x1 with modem firmware
`mfw_nrf91x1_2.0.1` registered on roaming LTE-M and reached 100 checked public
GET responses from `coap.me:5683` over plaintext UDP with `failures=0`.
The configured interval was 10000 milliseconds. Printed checkpoints at 1 and
every 10 responses through 100 each reported 2.05 Content and 66 payload
bytes; elapsed timestamps and packet/retransmission statistics were not
supplied. See the
[generic example hardware record](network-protocol-examples.md#hardware-evidence-for-the-generic-coap-example).
This repeated public GET check does not establish the controlled-helper
exercise, deliberate loss/recovery behavior or long-run stability. No fresh
automated ARM compile/link validation is claimed.

Protocol reference: [RFC 7252](https://www.rfc-editor.org/rfc/rfc7252.html).
Independent peer: [aiocoap 0.4.17](https://aiocoap.readthedocs.io/en/0.4.17/).

## NUCLEO-H753ZI bring-up

The MB1364 board contains a LAN8742A PHY and RJ45 connector CN14. Its RMII pins
use AF11:

| Signal | Pin |
|---|---|
| REF_CLK | PA1 |
| MDIO | PA2 |
| MDC | PC1 |
| CRS_DV | PA7 |
| RXD0 / RXD1 | PC4 / PC5 |
| TX_EN | PG11 |
| TXD0 / TXD1 | PG13 / PB13 |

Use the SDK's `external/lwip` checkout beside IOsonata. This work was validated
with lwIP 2.2.0, tag `STABLE-2_2_0_RELEASE`, commit
`0a0452b2c39bdd91e252aef045c115f88f6ca773`. IOcomposer source links and include
paths expect that SDK layout. lwIP remains an external dependency with its
upstream license; it is not copied into IOsonata.

1. Import the H753 library and `STM32H753/exemples/EthernetDemo/ioc` into
   IOcomposer. Build the library first, then the application with the matching
   Debug or Release configuration.
2. Assign a unique unicast MAC in `src/board.h`. The default
   `02:00:00:75:30:01` is a locally administered demonstration address;
   do not run multiple boards with that same address.
3. Connect ST-LINK for power/debug and open its USART3 virtual COM port at
   **1000000 baud, 8N1**. Debug uses semihosting; enable it in the debugger.
   Release runs without a debugger. The application console uses UART in both.
4. Connect CN14 to a LAN with a DHCP server. Expect the banner, then an IPv4
   address and negotiated link rate. Ping that address from a computer on the
   same LAN. `EthernetDemo` responds to ping without opening a client socket.
5. For echo transfers, import `EthernetUdpDemo` or `EthernetTcpDemo`. Set
   `NET_DEMO_HOST` in that project's `src/board.h` to the computer's LAN IPv4
   address. Both use port 2469. Run on the computer:

   ```sh
   python3 Python/net_echo.py --host 0.0.0.0 --port 2469
   ```

   Allow UDP and TCP port 2469 through the host firewall. Expect counter messages
   once a second and matching RX messages in the board console. TCP may split or
   combine messages; it is a byte stream.
6. Unplug/reconnect the cable, restart the echo server and reset the board.
   Verify DHCP recovery and socket reconnect. Check sustained traffic separately
   before drawing throughput conclusions.

Static IPv4 configuration is available by setting `s_IpCfg.bDhcp = false` in
`exemples/net/ethernet_demo.cpp` and supplying address, mask, gateway and DNS for
that LAN. There is no automatic static-address fallback after DHCP failure.

### Binary echo integrity run

Use the existing EthernetUdpDemo and EthernetTcpDemo projects. In their
`src/board.h`, set `NET_DEMO_TEST_COUNT` to `6000` and keep `NET_DEMO_HOST`
set to the computer running the echo server. Build and flash one project at
a time. Start the server before resetting the board:

```sh
python3 Python/net_echo.py --quiet
```

The test sends deterministic binary payloads of 1, 15, 16, 17, 255, 256, 257,
1024 and 1472 bytes. TCP also tests 4096 bytes, handling partial sends and
arbitrary receive splits. Every received byte and UDP datagram length is
checked. One message is outstanding at a time, with a 10 ms foreground
service interval; this tests sustained integrity, not maximum throughput.

Expect `Echo checked 100/6000` progress lines followed by `Echo PASS` with
message/byte counts and elapsed milliseconds. A mismatch, unexpected length,
5-second message timeout, network loss or socket disconnect ends the run with
`Echo FAIL`. A name lookup/connect failure also ends the run. Reset to retry;
the test does not silently reconnect and discard an unfinished exchange.
Keep the cable and server connected for this test. Use `NET_DEMO_TEST_COUNT 0`
to return to the text demo and its reconnect behavior.

### DNS hostname check

For a public Internet check, set `NET_DEMO_HTTP_TEST` to `1` in
EthernetTcpDemo's `src/board.h`, rebuild and reset the board. This selects
`example.com` over TCP port 80 regardless of `NET_DEMO_HOST` and
`NET_DEMO_TEST_COUNT`. No Python echo server or local DNS record is needed.
The board uses the DNS server supplied by DHCP, sends one HTTP GET request,
and prints the status line followed by `DNS/HTTP PASS`. Set the flag back to
`0` to restore the selected echo mode.

This is a bounded connectivity check, not an HTTP client implementation: it
validates an HTTP/1.0 or HTTP/1.1 status line with code 200-599, then closes.
A redirect or error response still demonstrates a response over the network;
the code is printed for inspection. It does not validate the body, follow
redirects or authenticate the server. DNS/connect failure, malformed status,
early disconnect or a 15-second deadline ends the check with `DNS/HTTP FAIL`.
Public service availability and LAN filtering can affect the result.

Create or use a LAN DNS A record for the computer running `net_echo.py`.
Verify with `nslookup <hostname>` that the answer is that computer's LAN IPv4
address, using the same DNS server provided to the board by DHCP. Then replace
the numeric `NET_DEMO_HOST` with that hostname, rebuild and reset the board to
clear the stack's DNS cache. A successful echo run now exercises DNS lookup
before opening the socket. A computer name that works only through mDNS
(`.local`) or a local hosts file is insufficient: this lwIP profile uses
unicast DNS and does not enable mDNS name resolution.

## Validation

```sh
python3 tests/net/run.py
python3 tests/net/run_http.py
sudo python3 tests/net/run_http_tap.py
python3 tests/net/run_echo.py
python3 tests/stm32h7/run_ethernet.py
python3 tests/stm32h7/run.py
```

`LWIP_ROOT` can select a different local lwIP checkout. Host tests require GCC;
Arm compilation needs GNU Arm GCC. Register models require Python `unicorn`
and `pyelftools`.

`run_echo.py` requires no MCU or lwIP checkout. It checks the example's binary
test state with simulated partial transfers, corruption, extra/short data,
refused sends and timeout across timer wrap, at O0/O2 with ASan/UBSan. It also
checks the Python server using local UDP and TCP sockets in normal/quiet mode.
The HTTP checks cover partial writes, fragmented status lines, final buffered
data after TCP close, malformed/oversized replies, connect failure and timeout.
These checks validate the test code; they do not establish board results.

The host suite runs 484 checks per configuration with simulated Ethernet and
Wi-Fi interfaces at O0 and O2. It switches interfaces, verifies UDP exchange
with the new MAC address and checks callback restoration. The Wi-Fi model
reports zero rate while connected and a stale rate after disconnect.

The packet tests execute the real lwIP sources with an independent Ethernet
packet peer under AddressSanitizer and UndefinedBehaviorSanitizer at O0/O2.
They cover ARP, ICMP echo, DHCP with address-conflict probes, DNS, UDP boundaries
and truncation, TCP multi-segment traffic, connect timeout, link loss/recovery,
close/reopen, event-queue refusal and a late DNS result after socket reuse.
They also cover deferred callbacks during DNS/connect/send waits, receive
callbacks after TCP send-buffer exhaustion, and DHCP lease expiry/recovery
while the physical link remains up.
The listening tests connect to the port from the packet peer: data both ways,
connections in turn, a peer finding all sockets in use, a reset, unread data at
close, peers gone without answering the close, link loss and `IpClose`.
They do not emulate the physical Ethernet controller.

`run_http.py` runs `HttpServer` on a model of the socket at O0/O2 with ASan and
UBSan: bad requests, the limits of the buffer, requests and responses in small
pieces, time limits across timer wrap and 200000 damaged or random requests.

`run_http_tap.py` needs Linux, root and `/dev/net/tun`. It builds
`exemples/net/http_server.cpp` for the computer with the real server, IP service
and lwIP under ASan and UBSan, on a TAP interface in place of the Ethernet driver.
`http.client` and `curl` then connect over the kernel TCP stack: a 300000 byte page
compared byte for byte, a POST refused while the client is still sending, eight
clients at once, 400 connections in turn, slow and stalled clients and resets. It
checks the server, not an MCU or its driver, and its timing says nothing of an MCU.

The separate H753 register model executes the production driver at O0/Os with
cache maintenance enabled and disabled. It checks descriptors, ring exhaustion
and wraparound, buffer-address restoration, invalid frames, ownership/lifecycle,
interrupt notifications, PHY negotiation and bounded initialization failures.
It does not model real cache coherence or the physical MAC/DMA bus.

The full H753 runner builds the library and nine bare-metal applications in
Debug/Release with and without hard-float. It also checks DMA section placement,
Ethernet/USB vector selection, unused networking removal and the existing
startup/UART/timer/USB register tests. These automated checks are separate from
the hardware results below.

### NUCLEO-H753ZI hardware results, October 21, 2026

The maintainer ran EthernetDemo, EthernetUdpDemo and EthernetTcpDemo with the
LAN8742A RMII PHY on CN14 and USART3/ST-LINK VCP at 1000000 baud, 8N1.
The LAN negotiated 100 Mbit/s and DHCP assigned `10.5.5.54`. Initial link-up
appeared around 2 seconds and the address around 11 seconds after startup.
The exact flashed commit, compiler and Debug/Release profile were not recorded.

| Check | Observed result |
|---|---|
| ICMP echo | 20 sent, 20 received, zero loss; RTT min/avg/max 1.000/1.330/1.631 ms |
| UDP echo | Both directions confirmed with `Python/net_echo.py`; replies 8-64 were consecutive after a startup gap |
| TCP echo | Matching board TX/RX messages and host receipts |
| TCP server restart | New connection on source port 64862; message numbering continued at 52 without resetting the board |
| Cable recovery | Link down at 160 s, link restored at 189 s, DHCP and TCP restored at 196 s; new source port 64863 and matching replies 102-107 without resetting the board |

Temporary diagnostics showed no application event-queue refusals in these logs.
Those diagnostics have been removed. The example retains its explicit static
1024-byte UART TX FIFO so startup and message bursts print complete lines.

The initial UDP text log received replies 0-3 together but did not show replies
4-7; the cause was not established. Later binary integrity runs against
`10.5.5.51:2469` passed on the same board on October 21, 2026:

| Protocol | Messages verified | Bytes each direction | Elapsed time |
|---|---:|---:|---:|
| UDP | 6000 | 2207018 | 120030 ms |
| TCP | 6000 | 4445400 | 120068 ms |

These runs checked every payload byte with no reported corruption or timeout.
UDP lengths ranged from 1 to 1472 bytes; TCP also exercised 4096-byte messages.
They used one outstanding message and a 10 ms service interval, so they are
sustained integrity results, not maximum-throughput measurements or UDP burst
queue tests. The numeric-IP tests did not exercise DNS.

A subsequent EthernetTcpDemo public DNS/HTTP check resolved `example.com`,
connected to TCP port 80, received `HTTP/1.1 200 OK`, and printed
`DNS/HTTP PASS`. This confirms public hostname resolution and routed TCP
traffic on the board; it is plaintext HTTP, not TLS or certificate validation.
The exact flashed commit and build profile were not supplied with this log.
DHCP lease expiry/address changes, maximum throughput, burst load and
D-cache-enabled operation still need hardware tests.

### Native TLS hardware results, October 21, 2026

The maintainer built and ran EthernetTcpDemo's TLS mode on NUCLEO-H753ZI
against OpenSSL at `10.5.5.51:2469`, with the board at `10.5.5.54`.
The demo selects the existing H7 AES/HASH and STM32 RNG providers.
The exact flashed commit, compiler version and build profile were not supplied.

| Check | Observed result |
|---|---|
| TLS 1.3 external PSK | `TLS authenticated: AES-128-GCM/SHA-256, PSK-only` |
| Encrypted reverse echo | Verified counter reached 1000 before server interruption and 1300 after recovery |
| Server restart | Transport error 7, retries while unavailable, new authenticated session and continued echo checks without board reset |
| Wrong PSK | Repeated peer error 8; no authenticated session or successful echo shown |
| Correct PSK restored | Automatic authentication and verified echo checks resumed through 700 without board reset |
| Cable interruption | Network-down notification, DHCP recovery, a new authenticated TLS session and verified echoes resumed through 600 without resetting the board |

The maintainer subsequently clean-built and ran P-256 PSK-DHE mode. The console
reported `TLS authenticated: AES-128-GCM/SHA-256, PSK-DHE P-256`, verified echoes
through 1200 before an interruption, and resumed through 1600 after server
recovery. Cable removal produced a network-down notification; DHCP recovery
was followed by a new authenticated session and verified echoes through 1800
without resetting the board.

A later run had unexpected timeout (6), transport (7), and peer-alert (8)
failures with the correct PSK and no intentional cable changes. Restarting
OpenSSL restored service. After board timing diagnostics and OpenSSL
`-state -msg` logging were added, the maintainer could not reproduce the issue.
The cause remains unresolved; no uninterrupted soak duration was supplied.
These observations do not establish long-run stability. Capture both logs before
restarting the server if the failure recurs. The demo diagnostics distinguish
engine enable, TCP connect and TLS init failures and record pre-failure counters.

These are initial interoperability and recovery results, not certificate
validation, maximum-throughput measurements or a security audit. The running
firmware establishes a successful maintainer build; a fresh automated ARM build
was not completed in the implementation session.

### MQTT hardware results, October 21, 2026

EthernetTcpDemo connected to the broker at 10.5.5.51 over plaintext TCP,
subscribed to iosonata/h753/echo at QoS 1 and verified 200 returned messages.
Stopping the broker produced transport error 2 and TCP retries every three
seconds. Restarting it restored the connection and subscription; verified
counts continued through 400. Cable removal then produced Network down;
DHCP recovery restored MQTT and its subscription, with echoes through 500.
Neither recovery required a board reset. The exact build profile was not supplied.

The subsequent MQTT-over-TLS run used TLS 1.3 external PSK with P-256 PSK-DHE:
board `10.5.5.54` to the PC at `10.5.5.51:8883`, then
`Python/mqtt_tls_bridge.py` to Mosquitto on `127.0.0.1:1883`. The board
authenticated TLS, subscribed at QoS 1 and verified returned MQTT payloads.

| Check | Observed result |
|---|---|
| Broker stop/restart | Transport error 7. TLS could authenticate to the helper while the broker remained unavailable, then transport closed. After the broker returned, MQTT subscribed again and verified echoes reached 200. |
| Cable removal/reconnection | DHCP returned. The first TLS handshake lost transport; the next authenticated successfully, MQTT subscribed again and verified echoes reached 300 without a board reset. The failed handshake's cause was not established. |
| Wrong PSK | Repeated peer-alert error 8; no authenticated MQTT subscription or new successful echoes. |
| Correct PSK restored | TLS authenticated, MQTT subscribed again and verified echoes reached 400 without a board reset. |

A separate apparent recurrence was a confirmed port mismatch: packet capture
showed the board connecting to TCP 1883 and the PC returning RST while TLS was
listening on 8883. Correcting the firmware port restored service. This does not
explain or close the older intermittent TLS issue described above, or the single
failed handshake after cable recovery.

The exact flashed commit and build profile were not supplied. These maintainer
results establish hardware interoperability and the observed recovery cases;
they are not an uninterrupted soak test or a fresh automated ARM compile/link
result. The EthernetTcpDemo README documents the helper and wrong-key setup.

### nRF9160 MQTT hardware results

The maintainer ran `LteMqttDemo` with modem firmware
`mfw_nrf9160_1.2.8`. The console showed successful roaming LTE-M registration,
then three socket-initialization failures with no successful broker connection.
That initial run did not demonstrate MQTT subscription or a verified self-echo.
It provided evidence of a running application and LTE
registration, not successful DNS, TCP or MQTT operation.

The original `error=0 result=0` fields described the shared MQTT state before
initialization. They did not expose the native socket failure or establish a
firmware-version cause. The application now labels those fields `mqtt_error`
and `mqtt_result`, prints `MQTT TCP connecting` before the attempt and labels
failed socket setup `socket initialization`. The nRF91 port separates its
30-second per-address connection timeout from the example's 100-millisecond
send wait, explicitly retries IPv4 after unsuccessful IPv6-only results and
records native failure details before cleanup.

The maintainer's retest after commit `68aae178` succeeded with the same
`mfw_nrf9160_1.2.8` modem firmware and a 115200-baud console. The board registered
on roaming LTE-M and connected to `test.mosquitto.org:1883`. It printed its
generated client ID and topic, subscribed at QoS 1 and reported verified echo
counts of 1 and then 10, both with `failures=0`. Each checked exchange requires
the outgoing PUBACK and the matching returned payload.

This establishes plaintext MQTT-over-LTE hardware operation for that nRF9160
run. The log does not identify the cause of the initial failures or separate
the effects of the connection timeout and IPv4 fallback changes. Recovery after
broker or registration loss, an extended soak and TLS are not established by
this log. It does not establish nRF91x1 hardware operation or fresh automated
ARM compile/link validation.

## References

- [ST MB1364-H753ZI-E01 schematic](https://www.st.com/resource/en/schematic_pack/mb1364-h753zi-e01-schematic.pdf)
- [STM32H7 reference manual RM0433](https://www.st.com/resource/en/reference_manual/rm0433-stm32h742-stm32h743753-and-stm32h750-value-line-advanced-armbased-32bit-mcus-stmicroelectronics.pdf)
- [ST AN4839: Cortex-M7 cache and DMA](https://www.st.com/resource/en/application_note/an4839-level-1-cache-on-stm32f7-series-and-stm32h7-series-stmicroelectronics.pdf)
- [lwIP raw API](https://www.nongnu.org/lwip/2_2_x/raw_api.html)

## Related guides

- [MQTT and CoAP examples](network-protocol-examples.md): medium selection, target projects and peer setup.
- [Bluetooth](bluetooth-user-guide.md): BLE gateway and nRF91 modem build variants.
- [Getting Started](getting-started.md): IOcomposer setup and library builds.
