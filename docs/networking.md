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

An application waits for `SockIntrfReady()`, opens the appropriate socket,
and injects it into the shared protocol. `SockIntrfReady()` is true once the
LAN interface has its IPv4 address (`IpReady()`), or once the nRF91 modem is
registered (`LteRegistered()`). A local server and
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

A loss of LTE registration ends the open sockets, as a link loss does on the
LAN: `SockIntrfConnected()` returns false and the socket EvtCB gets
`DEVINTRF_EVT_STATECHG` before `LTE_EVT_UNREGISTERED` reaches the application.
The handle stays until `SockIntrfClose()`, so data left can still be read. A
modem fault ends them too and drops their handles, since the modem library is
stopped: a close after the modem restart cannot close a new socket that got the
same handle. An LTE application that uses no socket does not link the socket
port.

After a modem fault the LTE subsystem starts the modem again by itself, as the
Wi-Fi station joins its access point again: `LteInit()` runs from the LTE work
with the configuration of the last `LteInit()`, after a wait on `pTimer` of 2 s,
doubled after each start that fails or faults again before registration, up to
60 s. Registration sets the wait back to 2 s. Without `pTimer` the restart is
queued at once. An application that turned the modem on itself, with its own
modem settings, does it again from its `LTE_EVT_MODEM_FAULT` handler, which
replaces the restart. `python3 tests/net/run_lte_core.py` checks the socket end
and the restart with the actual LTE core, with and without the socket port
linked.

### LTE example targets

MQTT and CoAP over LTE use the same example sources as Ethernet and Wi-Fi,
`exemples/net/mqtt_client.cpp` and `exemples/net/coap_client.cpp`, with the
shared protocols and the nRF91 modem socket port. `LTE_DEMO_RAT` in `board.h`
selects LTE. The projects select the target library and board pins.

| Target | Library | MQTT examples | CoAP example | Default UART0 console |
| --- | --- | --- | --- | --- |
| nRF9160, Thingy:91 | `IOsonata_nRF9160` | [MqttDemo](../ARM/Nordic/nRF91/nRF9160/exemples/MqttDemo/README.md), [MqttTlsDemo](../ARM/Nordic/nRF91/nRF9160/exemples/MqttTlsDemo/README.md) | [CoapDemo](../ARM/Nordic/nRF91/nRF9160/exemples/CoapDemo/README.md) | RX P0.19 / TX P0.18 through the nRF52840 USB bridge |
| nRF9151 DK or nRF9161 DK | `IOsonata_nRF91x1` | [MqttDemo](../ARM/Nordic/nRF91/nRF91x1/exemples/MqttDemo/README.md), [MqttTlsDemo](../ARM/Nordic/nRF91/nRF91x1/exemples/MqttTlsDemo/README.md) | [CoapDemo](../ARM/Nordic/nRF91/nRF91x1/exemples/CoapDemo/README.md) | RX P0.26 / TX P0.27 through VCOM0 |

The consoles use 1000000 baud, 8N1 and no flow control. The nRF9160 projects also
provide an nRF9160 DK pin selection. The nRF91x1 projects follow that target's
existing LteUdp settings, including `NRF9120_XXAA`, its `nrf9120` linker script
and hard-float modem library. `LteMqttDemo` and `LteCoapDemo`, which ran the
same protocols over LTE only, were removed in 0.15. The maintainer's nRF91x1
hardware results for `LteMqttDemo` and for `MqttDemo` and `CoapDemo` are
recorded in the
[MQTT and CoAP example guide](network-protocol-examples.md#validation-status).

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
`PollLink()` every 250 ms; the Wi-Fi station joins its access point again
from it. An event-driven driver can leave this hook null and signal
`DEVINTRF_EVT_STATECHG` when its cached state changes.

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

Call `SockIntrfInit()` after `SockIntrfReady()`, here `IpReady()`, becomes true.
Initialization resolves the host and connects TCP within the configured
timeout; UDP selects a remote peer.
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
Listening ports stay open in lwIP through `IpClose()`, as lwIP itself stays
initialized, so a server listens again on its port after `IpInit()`. lwIP would
refuse to bind the port while connections made on it are in TIME_WAIT, up to
two minutes.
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

The ESP32-C6 and nRF7120x managed libraries use the default queue. On
[nRF71](../ARM/Nordic/nRF71/src/wifi_ipc_nrf71.cpp), the BELLBOARD
interrupt calls `WifiCheckStatus()` to queue work for the receive mailbox.
If the queue is full, the next status check retries. The
[station driver](../ARM/Nordic/nRF71/src/wifi_nrf71.cpp) handles scans,
association and reconnect on the same foreground owner.

## ESP32-C6 Wi-Fi

The C6 station uses the IOsonata packet engine. The public `Wifi : NetIntrf :
DeviceIntrf` interface, C handles, `WifiEvtQue`/`AppEvtHandlerQue`, existing
Crypto implementation and shared lwIP implementation remain in use. There is
one foreground owner for association, WPA, frame delivery, IP and sockets.
The MAC ISR records events and queues bounded foreground work.

### Implementation and dependencies

- `wifi_mac_packet_esp32c6.cpp` owns PHY/clock acquisition, modem SRAM access,
  RX descriptors, frame TX, MAC interrupts, inline CCMP key slots and reset/release. It is in the
  MCU library; `WifiMacPacketTest` links this same implementation. It includes
  the register map of the chip's MAC generation: offsets, values and setup
  tables (`wifi_mac_reg_esp32c6.h` for the C6, `wifi_mac_reg_esp32c61.h` for
  the C61 and C5, `wifi_mac_reg_esp32c3.h` for the C3). Registers, descriptors and key entries are described in the
  [MAC register notes](../RISCV/Espressif/ESP32C/ESP32C6/exemples/WifiMacPacketTest/register-notes.md).
- `wifi_station_esp32c6.cpp` scans channels 1..11, selects a compatible AP,
  performs Open System authentication and association, checks deadlines and
  beacon loss, and reports connection/disconnection through the existing API.
- `src/net/wifi_wpa.cpp` is the WPA2-Personal key exchange: the PMK from the
  passphrase, the 4-way handshake and the group key handshake, with PSK or
  PSK-SHA256 key management. It is generic code on the Crypto engines with
  no allocation and no timer. The station gives it the received EAPOL frames
  and the transmission results, sends the frames it builds and installs the
  keys it delivers. Link-up follows the acknowledgement of message 4 and key
  installation.
- `wifi_sta_frame_esp32c6.cpp` owns bounded TX queues, Ethernet/802.11 framing,
  PTK/GTK/IGTK storage, CCMP packet numbers and protected management frames.
  The TX queue follows the UART and USB transmit paths: a frame put in the
  queue goes to the MAC at once when `DevIntrf_t::bTxReady` shows it free,
  the transmit completion in the MAC interrupt sends the next frame or
  A-MPDU, and an empty queue gives the transmitter back and reports
  `DEVINTRF_EVT_TX_FIFO_EMPTY`. The MAC reads the frames in place from the
  queue, which lives in the packet engine's DMA memory. The result of an
  EAPOL message goes to the supplicant at the next foreground pass.
  Packet encryption and authentication use the MAC on interface 0;
  group-management BIP-CMAC uses the station's Crypto object.
  Key changes wait for TX completion and discard queued old-key RX data.
  Link-up waits for hardware key-table readback. Authentication failure,
  replay, cleartext data and unsupported frame formats are discarded.
- `wifi_esp32c6.cpp` keeps the existing frame-oriented `DeviceIntrf` operations
  and four-frame receive CFIFO. Accepted TX is copied before return. A full
  queue returns zero to IP; link loss flushes received frames. Synchronous
  DNS/TCP waits advance bounded native radio work through this receive path.

Run `python3 Installer/install_esp32_ble.py` for the pinned files in
`external/esp32-ble` beside IOsonata. The Wi-Fi projects use the C6 PHY archive
and ROM maps in `external/esp32-ble/esp32c6`, the same files the BLE examples
link; they do not link the Bluetooth controller archives installed with them.
The station, MQTT, CoAP and packet-test projects link only
`libIOsonata_ESP32C6.a` and `libphy.a`. They use the normal C6 Direct Boot,
ROM/API and PHY linker scripts. No `libcore`, `libnet80211`, `libpp`, `libespnow`,
`libmesh`, ROM pp or ROM net80211 code is linked, and no WPA supplicant source
is installed: the key exchange is built from `src/net/wifi_wpa.cpp`. A full
ESP-IDF installation is unnecessary. Shared IP requires `external/lwip` 2.2.0.

The installer verifies pinned hashes and repairs missing files. Build the C6
library project in IOcomposer before the example.

### Supported station profile

The first native profile is a single always-awake 2.4 GHz station, channels
1..11, 20 MHz. Up to seven data frames wait to be sent, and one more place
is kept for EAPOL. The queue drains from the transmit completion in the MAC
interrupt. While it has no room for a data frame, a frame received for IP
stays in the interface: its reply would not fit. The MAC interrupt reports it
again (`DEVINTRF_EVT_RX_DATA`) when it frees a place. A frame from IP that
finds the queue full waits for a place while a transmission is in the MAC, up
to 5 ms, and is refused after that, or at once when nothing is in the MAC
(frames waiting for keys or for the supplicant). The selected
AP must permit the 1 Mbps rate; an AP configured to exclude legacy rates is
refused. When the AP has HT Capabilities and the WMM Parameter element, the
station asks for 802.11n (HT) and WMM. If the AP takes them, data frames are
QoS data, TID 0, and use HT MCS 0 to 7 (one spatial stream, 6.5 to 65 Mbps,
or 7.2 to 72.2 Mbps with the short guard interval when the AP receives it) in
place of the OFDM rates. On such an association the station accepts the block
ack agreements the AP asks for (ADDBA, immediate block ack, up to two TIDs,
buffer size up to 6, no A-MSDU in them), so the AP can send its QoS data of
those TIDs in A-MPDUs; the MAC answers them with a block ack. A frame that
arrives before an earlier one of its TID is kept until that one arrives, until
a block ack request of the AP gives it up, or for 100 ms; IP gets the frames
of a TID in sequence order and the CCMP replay check follows that order. A
DELBA from the AP ends its agreement after IP has the kept frames; a new
pairwise key drops the kept frames, which were decrypted with the old one.
A-MSDU frames from the AP are received.
The station also asks the AP for an agreement for the QoS data it sends
(TID 0, immediate block ack, buffer size 8) once a data frame is queued
behind another one. On it, the data frames that wait go in one A-MPDU at an
HT rate: up to eight MPDUs within the buffer size of the agreement, the
AP's A-MPDU length and about 4 ms at the rate (half the vendor limit: 3245
bytes at MCS 0, 4800 at MCS 1, 9600 at MCS 2, 12800 at MCS 3, up to 32767 at
MCS 7), with empty delimiters for the AP's MPDU start spacing. The A-MPDU
ends where the queue memory wraps; the frames after it go in the next one.
The AP answers with a block ack; the MPDUs missing
from it are sent again, and one given up is followed by a block ack request.
A refused request, no response within one second or a DELBA from the AP
leaves the frames one by one until the next association.
Otherwise the station uses the 802.11b/g rates and non-QoS data, and refuses
ADDBA requests. Management and EAPOL frames go at the lowest
basic rate of the AP. Data frames start at MCS 1 (13 Mbps) on an HT association
and at 12 Mbps otherwise, or the highest rate of the AP below it, and the rate
follows the ACKs (AARF): it rises one step after ten frames acknowledged at
their first transmission, up to eighty after a raise that failed, and falls
after two that were not. A frame that gets no ACK is sent up to seven times
in all: twice at the rate, twice at the rate below, then at the lowest rate.
Each transmission waits AIFSN slots, then a backoff drawn from the contention
window of the first transmission, doubled for each one after it, up to its
maximum. On a WMM association data frames take AIFSN and the window of the
AP's AC_BE, management frames those of AC_VO, from the association response
and then from each beacon (AIFSN at least 2, window at most 1023 slots;
admission control and TXOP limits are not used). Otherwise AIFSN is 2 and the
window 15 to 1023 slots. While the AP asks for ERP protection, each OFDM or
HT frame or A-MPDU goes after an RTS at the AP's highest DSSS or CCK basic
rate and the AP's CTS, so that 802.11b stations defer. 2, 5.5 and 11 Mbps
use the short preamble when the AP capability allows it and its ERP element
does not ask for the long one.
The association advertises the 802.11b/g rate set, HT (short guard interval
at 20 MHz, A-MPDU up to 16383 bytes) and WMM as above, and no HE, 40 MHz,
power-save (U-APSD), roaming or coexistence capability. There is no SoftAP
or simultaneous BLE/Wi-Fi support in this profile.

Connections require WPA2-Personal with CCMP for both pairwise and group data.
PSK and PSK-SHA256 are supported. An 8..63 printable-character passphrase or
64 hexadecimal PMK digits is accepted. PMF is negotiated when available;
`bPmfRequired` refuses APs without it. PMF uses pairwise CCMP, group BIP-CMAC
and SA Query. GTK renewal retains per-key packet numbers on repeated installs.
WPA3-only, SAE, Enterprise, OWE, WEP/TKIP and open-network association are
unsupported. A WPA2/WPA3 transition AP can be used through its WPA2 profile.
Scan results can report unsupported networks without allowing association.

Country codes are checked against the existing pinned table. This initial
channel profile requires non-DFS permission for channels 1..11 and at least the
retained PHY calibration table's 20 dBm ceiling. TX/ACK powers come from that
PHY table; there is no new power-control driver or country/802.11d adaptation.
This does not establish product RF certification or measured output power.

### Events, deadlines and lifetime

`WifiInit` acquires resources. With an access point in `WifiCfg_t::Network`
it also starts joining it; without one the application calls `WifiConnect`.
`WifiScan` and `WifiConnect` are asynchronous. Notifications copy inline data before queueing;
callbacks record state and queue further operations instead of changing the
station lifecycle inline. Scan results are bounded to 24 APs, the strongest
heard; selection of the strongest compatible AP is independent of that public
list capacity.

Scanning uses 300 ms per channel. Authentication and association each allow
three requests separated by one second. WPA has a 15-second deadline; ten
seconds without a matching AP beacon reports link loss. Explicit disconnect
sends a deauthentication frame, protected when PMF was negotiated, before local
cleanup. Errors and refusal status/reasons print through the existing SysLog.

With an access point in `WifiCfg_t`, the interface keeps the link as an
Ethernet driver does. `PollLink()`, which IP calls in the foreground, joins it
again after a failure or a loss and starts the station again after an error
that stops it (`Status().Error`). Each failure doubles the wait before the
next attempt, from 2 seconds up to 60 seconds; a connection brings it back to
2 seconds. `Reset()` closes the station and initializes it again with the
saved configuration, keeping the event callback, as the Ethernet drivers do.
`Rate()` gives the data rate of the station while the link is up, 0 while it
is down. `WifiClose` clears the saved configuration, credentials included.

Wi-Fi reads the running C6 SYSTIMER count for elapsed deadlines. It allocates
no Timer device or hardware alarm and adds no timer callback to a peripheral
driver. The key exchange has no timer of its own; the station's handshake
deadline covers it. IP and application
reporting retain their existing shared Timer device. The C6 exposes only
trigger 0 on each Timer. The station example uses its device event callback
alongside IP's trigger callback, and resumes an application tick on the same
trigger when IP releases it. The web server, MQTT and CoAP examples give their
20 ms pump a second Timer (`HTTP_DEMO_PUMP_TIMER_DEVNO`,
`MQTT_DEMO_PUMP_TIMER_DEVNO`, `COAP_DEMO_PUMP_TIMER_DEVNO`); on a timer with
more than one trigger they use trigger 1 of the IP timer.

The station takes its key exchange nonces from the radio random number
sampler, which gives RF entropy while the PHY runs. `CryptoRngEsp32Radio`
(`crypto_rng_esp32radio.h`, in the C6, C61, C5 and C3 libraries) gives the
same bytes to an application as an `RngEngine`: `Random()` fails, with the
buffer wiped, while the PHY is off (`Esp32PhyRunning()`), and `IsSecure()`
follows the PHY. It turns on no SAR ADC entropy source, unlike `Crypto` on the
C6 and C3, so it does not disturb the radio. The MQTT and CoAP examples of
the ESP32 boards select it.

While scanning, connecting or connected, `WifiCheckStatus` keeps the existing
foreground queue active. This detects an absent AP even when radio interrupts
stop. Consequently, this version does not sleep the CPU while associated.
Every dispatch is bounded and other application events continue to run. No
alternate task, context switch or change to `AppRun`/`AppWait` is introduced.

Static MAC DMA storage is 18576 bytes: eight RX buffers of 2048 bytes, one TX
buffer of 2048 bytes, descriptors and guards. Frame queues and key records are
also static, and so is the key exchange data (`WifiWpaDev_t`). Nothing is
allocated: `WifiCfg_t` has no memory pools.

Stop sockets and IP before `WifiClose`. The station resets DMA before releasing
keys, buffers, PHY and clock ownership. Packet guard/clock verification errors are preserved
in `CloseError` even if hardware resources have already been released; inspect
`bOwned` to determine whether the caller must retain storage. Already queued
notifications must drain before reinitialization. No UART, timer, NVM, MPSL,
shared interrupt, PHY or Crypto driver was modified for host tests.

### Examples and validation

Use the existing managed [WifiStationDemo](../RISCV/Espressif/ESP32C/ESP32C6/exemples/WifiStationDemo/README.md),
[MqttDemo](../RISCV/Espressif/ESP32C/ESP32C6/exemples/MqttDemo/README.md),
[CoapDemo](../RISCV/Espressif/ESP32C/ESP32C6/exemples/CoapDemo/README.md) and
[WifiHttpServer](../RISCV/Espressif/ESP32C/ESP32C6/exemples/WifiHttpServer/README.md).
Build the complete MCU library first and the application second, using matching
Debug or Release configurations. The generic applications and protocol layers
are shared with other network interfaces.

```sh
python3 tests/esp32/check_wifi_station.py --output /tmp/c6-wifi-check
```

The local batch runs native association/WPA/encrypted-frame/lwIP integration,
system services, logging, PHY/regulatory checks, C/C++ interface
and application recovery checks, generic protocols, packet-format sanitizers
and real GNU firmware links from managed source/options. It saves one log per
check and `results.json`; no workflow is invoked. Dependencies are GCC/G++,
a RISC-V GCC, Unicorn, pyelftools and cryptography. Pass
`--prefix /path/to/riscv-none-elf-` when needed.

`run_wifi_native.py` executes production station/WPA/Crypto/frame/IP code at
O0 and Os. Only packet-engine hardware operations, entropy and elapsed time
are fixtures. A known-credential independent peer exercises association,
EAPOL TX completion, both PSK variants, PMF, GTK renewal, rejected malformed
or unauthenticated traffic, reconnect, DHCP, ARP, DNS and UDP/TCP echoes through
software-encrypted 802.11 frames. The full-MTU UDP case sends 1472 payload bytes.
A burst of eight echo requests through lwIP, with the first reply held in the
MAC, checks that the eighth request waits in the interface and that the MAC
interrupt, run in the middle of the foreground, reports it again; the wait of
a frame for a full queue is checked the same way.
`tests/net/run_wifi_wpa.py` runs the key exchange alone on the host, at O0 and
O2 with sanitizers. The logging and country checks execute the adapters
without any MAC archive object. `run_wifi_regulatory.py --reference <file>`
compares the country table with the ESP-IDF source it was taken from.

`run_wifi_mac_packet.py` separately runs descriptor/interrupt/recycling cases
against the actual managed packet-test Debug/Release ELFs. The model remains a
model; neither suite establishes RF timing or physical station interoperability.

On an ESP32-C6-DevKitC-1-N8, `WifiMacPacketTest` passed beacon RX, RX list
exhaustion and recovery, broadcast TX, directed TX with ACK and probe
responses. On 2026-12-21 `WifiStationDemo` scanned, associated on channel 11,
completed the WPA2-Personal handshake with the IOsonata key exchange and
obtained an address through DHCP, with CCMP done by the MAC in both
directions. The same day `WifiHttpServer` served its page and answered pings
with small and 1400-byte payloads, and `WifiMacPacketTest` had ACKs at all
DSSS, CCK, OFDM and HT MCS 0 to 7 rates. On 2026-12-22 `WifiHttpServer`
associated with 802.11n and WMM, got its address over QoS data and answered
100 of 100 1400-byte pings. On 2026-12-23 and 24 `WifiStationDemo`, with an
access point asking for ERP protection, sent its HT frames and A-MPDUs after
an RTS, had block acks for A-MPDUs of up to six MPDUs from MCS 1 to MCS 6
with the short guard interval, and answered 160 of 160 1400-byte pings sent
eight at a time (155 of 160 before received frames were held for a free
place). Not yet run on the board: the wait of a frame from IP for a place,
loss of the access point and reconnection, key renewal, PMF, PSK-SHA256 and a
second access point.

### ESP32-C61, ESP32-C5 and ESP32-C3

The same station, key exchange and packet engine build for the C61
([WifiStationDemo](../RISCV/Espressif/ESP32C/ESP32C61/exemples/WifiStationDemo/README.md),
[WifiHttpServer](../RISCV/Espressif/ESP32C/ESP32C61/exemples/WifiHttpServer/README.md),
[WifiMacPacketTest](../RISCV/Espressif/ESP32C/ESP32C61/exemples/WifiMacPacketTest/README.md)).
The C61 Wi-Fi MAC is version 3 (version 2 on the C6). Its register offsets,
TX slot and block ack layout, setup values and MAC SRAM window are in
`wifi_mac_reg_esp32c61.h`; `wifi_mac_packet_esp32c6.cpp` selects that header,
the modem clocks and reset and the PHY channel function at build time;
`wifi_mac_packet_format.cpp` parses the 56-byte C61 receive metadata. The
[C61 register notes](../RISCV/Espressif/ESP32C/ESP32C61/exemples/WifiMacPacketTest/register-notes.md)
list each difference and where it comes from. The C61 crypto engine is not
ported, so the key exchange uses the software Crypto engines; CCMP is done by
the MAC. `run_wifi_mac_packet.py`, `run_wifi_mac_tx.py`, `run_wifi_mac_crypto.py`
and `run_wifi_mac_tx_status.py` run on the C61 images with the C61 register
map, and `test_wifi_mac_packet_format.py` builds the parser for both chips.
Not yet run on a C61 board; the A-MPDU, block ack request and protection words
of the C61 were not traced and are those of the C6.

The C5 MAC is also version 3 and takes the C61 register map
(`wifi_mac_reg_esp32c61.h`) with a few C5 values:
MAC delays, beamforming setup, a power table of three bytes per rate, a wider
MAC SRAM window and a 40 or 48 MHz crystal
([C5 register notes](../RISCV/Espressif/ESP32C/ESP32C5/exemples/WifiMacPacketTest/register-notes.md)).
The C5 [WifiStationDemo](../RISCV/Espressif/ESP32C/ESP32C5/exemples/WifiStationDemo/README.md),
[WifiHttpServer](../RISCV/Espressif/ESP32C/ESP32C5/exemples/WifiHttpServer/README.md)
and [WifiMacPacketTest](../RISCV/Espressif/ESP32C/ESP32C5/exemples/WifiMacPacketTest/README.md)
use 2.4 GHz only. The library default crystal descriptor of the C5 takes the
crystal the chip detected (40 or 48 MHz). The same models run on the C5
images. Not yet run on a C5 board.

The C3 MAC is of an older generation than the C6 one (no HE, no TX power
words, no MPDU count) and has its own register map,
`wifi_mac_reg_esp32c3.h`. The engine keeps the C6 logic; where the C3 MAC
needs other steps (TX words, BSSID and own address, the block ack window in
the starting sequence number word) it takes a branch selected by that header.
`wifi_mac_packet_format.cpp` parses the 44-byte C3 receive metadata and its
four-byte trailer. The C3 Wi-Fi MAC runs on the radio clocks it shares with
Bluetooth LE; the C3 System Core counts the radio users and keeps the radio
domain on while one of them runs. The
[C3 register notes](../RISCV/Espressif/ESP32C/ESP32C3/exemples/WifiMacPacketTest/register-notes.md)
list each difference, where it comes from and how the engine was compared
with the vendor code under emulation: its channel setup state, and its TX
words for every rate and for A-MPDUs. The C3
[WifiStationDemo](../RISCV/Espressif/ESP32C/ESP32C3/exemples/WifiStationDemo/README.md),
[WifiHttpServer](../RISCV/Espressif/ESP32C/ESP32C3/exemples/WifiHttpServer/README.md)
and [WifiMacPacketTest](../RISCV/Espressif/ESP32C/ESP32C3/exemples/WifiMacPacketTest/README.md)
link from the project files. `run_wifi_mac_packet.py` and
`test_wifi_mac_packet_format.py` run on the C3; the other MAC models hold
C6 and C61 words and do not. Not yet run on a C3 board.

## nRF71 Wi-Fi

On nRF7120 and nRF7120E, start with
[WifiScan](../ARM/Nordic/nRF71/nRF7120x/exemples/WifiScan/README.md)
for a passive scan of 2.4 and 5 GHz or
[WifiStationDemo](../ARM/Nordic/nRF71/nRF7120x/exemples/WifiStationDemo/README.md)
for a WPA2-Personal connection and DHCP. Install lwIP 2.2.0 in
`external/lwip` beside IOsonata. Run `python3 Installer/install_nrf71_wifi.py`
and clean and rebuild the nRF7120x library.

`WifiInit` starts the LMAC and UMAC ROM firmware. It writes changed Wi-Fi
settings to WICR page 0, including the shared RAM addresses. **These
settings persist across resets.** The linker reserves 64 KiB of RAM2 for
the mailboxes, scan list and frame buffers. Reserve KMU slots 128 through
179 for Wi-Fi. The key loader uses empty slots, transfers keys to the radio
and revokes the slots it provisioned. See the
[board notes](../ARM/Nordic/nRF71/nRF7120x/exemples/WifiStationDemo/README.md#before-flashing)
before flashing.

Set device 0 and a two-letter country code or `00`. With `WifiCfg_t.Network`
empty, call `Scan()` when the station is idle. BELLBOARD interrupts queue
work through `WifiEvtQue`. After the `WIFI_EVT_SCAN_DONE` callback returns,
call `ScanResults()` to read or discard up to 32 results before another
scan or a connection request.

`Connect()` runs a directed scan and selects the strongest compatible
access point matching the SSID and optional BSSID and channel. The driver
handles authentication and association. The shared `WifiWpa` code handles
WPA2-Personal with CCMP, PSK or PSK-SHA256 and protected management frames
with BIP-CMAC. The driver reserves one of four transmit buffers for EAPOL.
The link comes up after the four-way exchange, key transfer, controlled
port authorization and firmware carrier indication. The driver returns
received Ethernet frames through `NetIntrf`. DHCP and sockets use the
shared IP layer.

Supply `WifiCfg_t.Network` to connect on startup and rejoin after a lost
link. The IP service calls `NetIntrfPollLink` every 250 ms. This checks
timeouts and retries after 2, 4, 8, 16, 32 and then 60 seconds. A successful
connection resets the interval. For manual reconnection, leave the startup
network empty and use `Connect()` and `Disconnect()`. Close IP before
`Close()` stops the Wi-Fi cores and releases shared RAM access.

The [scan](../tests/nordic/run_nrf71_wifi.py),
[station](../tests/nordic/run_nrf71_wifi_station.py) and
[application](../tests/nordic/run_nrf71_wifi_apps.py) tests passed in Debug
and Release for both parts with simulated firmware and network peers.
The UART tests cover a full 32-entry scan, credential entry, DHCP and ping
before and after manual reconnect. The automatic reconnect test drops the
link on channel 44, leaves the first scan empty and returns the access
point on channel 6. The DHCP server refuses the old address. With the new
lease, the HTTP server answers requests again, CoAP completes a second GET
and MQTT repeats the QoS 1 echo over TCP and
[TLS 1.3](../ARM/Nordic/nRF71/nRF7120x/exemples/MqttTlsDemo/README.md#register-test).
Board tests on both bands and live server checks are pending.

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
examples. The LPCXpresso54628 runs EthernetDemo, EthernetHttpServer and the
MQTT and CoAP client examples (MqttDemo, CoapDemo). No hardware result yet.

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
shared `exemples/net/mqtt_client.cpp` application over the modem's TLS 1.2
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
[MQTT and CoAP example guide](network-protocol-examples.md#mqtt-over-modem-tls)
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

The MQTT client example now separately logs and counts a non-retained exact-topic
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

The H753
[MqttTlsDemo](../ARM/ST/STM32H7xx/STM32H753/exemples/MqttTlsDemo/README.md)
project, named `MqttCertDemo` before 0.15, runs the unchanged shared MQTT
protocol over this TLS profile and
H753 Ethernet TCP. The MQTT client example pumps TLS in the foreground and waits
for authentication before MQTT initialization. It uses a generated local
P-256 CA/server certificate and runtime UTC provisioning through the physical
console. A missing CA header or missing UTC prevents connection startup;
there is no plaintext or time-validation fallback. The example layers native
TLS over LTE TCP and Wi-Fi TCP the same way. The nRF7120x Wi-Fi project
uses CRACEN Lite for random numbers. ESP32-C6, C61, C5 and C3 use the radio RNG.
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
with the projects `EthernetHttpServer` for NUCLEO-H753ZI and LPCXpresso54628, and
`WifiHttpServer` for the
[nRF7120 DK](../ARM/Nordic/nRF71/nRF7120x/exemples/WifiHttpServer/README.md)
and [ESP32-C6](../RISCV/Espressif/ESP32C/ESP32C6/exemples/WifiHttpServer/README.md)
Wi-Fi stations. The network selection in `board.h` uses
`WIFI_DEVNO` for the Wi-Fi station, with its access point in `wifi_config.h`,
`ETHERNET_PINS` for Ethernet. The rest of the example is the same for both,
and its `/status` gives `Rate()` of either as `link_mbps`.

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
  it returns, with nothing for the application to do. That includes the IP service
  closed and started again, as the Wi-Fi setup does after a timeout or a fault.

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

MQTT over Ethernet, Wi-Fi and LTE runs in the MqttDemo and MqttTlsDemo
projects of `exemples/net/mqtt_client.cpp`, described in the
[MQTT and CoAP example guide](network-protocol-examples.md). The MQTT test
that H753 EthernetTcpDemo had, plaintext or over TLS 1.3 PSK, was removed in
0.15; its hardware results are recorded below. Both nRF9160 and nRF91x1
library projects include the shared MQTT header and source.

### MQTT over LTE

The nRF91 [MqttDemo](../ARM/Nordic/nRF91/nRF9160/exemples/MqttDemo/README.md)
runs `exemples/net/mqtt_client.cpp`, the same source as on Ethernet and Wi-Fi,
over the modem TCP socket. The default peer is `broker.emqx.io:1883`, the
[EMQX public broker](https://www.emqx.com/en/mqtt/public-mqtt5-broker), an
unauthenticated plaintext MQTT listener; test.mosquitto.org, the earlier
default, closed most connections on December 25, 2026. The client ID and topic carry a random
suffix per boot; the suffix avoids ordinary client/topic collisions and does
not make a public topic private. Use this for connectivity checks, not
confidential telemetry or broker performance measurements.
[MqttTlsDemo](../ARM/Nordic/nRF91/nRF9160/exemples/MqttTlsDemo/README.md)
selects the modem's TLS on port 8883. The
[MQTT and CoAP example guide](network-protocol-examples.md) describes both and
their host checks.

`LteMqttDemo`, which ran the same MQTT client over LTE only from
`exemples/lte/lte_mqtt.cpp`, was removed in 0.15. Its hardware runs below led
to the nRF91 socket corrections.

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

CoAP over Ethernet, Wi-Fi and LTE runs in the CoapDemo projects of
`exemples/net/coap_client.cpp`, described in the
[MQTT and CoAP example guide](network-protocol-examples.md#coap-check).
`EthernetCoapDemo`, which ran the helper exercise on H753 Ethernet only from
`exemples/net/coap_demo.cpp`, was removed in 0.15; the H753 CoapDemo runs the
same exercise with `COAP_DEMO_PUBLIC_TEST = 0`.

The nRF91 [CoapDemo](../ARM/Nordic/nRF91/nRF9160/exemples/CoapDemo/README.md)
runs `exemples/net/coap_client.cpp`, the same source as on Ethernet and Wi-Fi,
over the modem UDP socket. `COAP_DEMO_PUBLIC_TEST = 1` sends read-only CON GET
requests to `californium.eclipseprojects.io:5683/test`, the public Californium
server of the Eclipse IoT sandbox; coap.me, the earlier default, did not
answer on UDP 5683 on December 25, 2026. It checks 2.05 Content and reports
the payload length without requiring a fixed public response body. This checks
DNS/UDP/CoAP reachability and does not replace the full helper exercise.

Set `COAP_DEMO_PUBLIC_TEST` to `0` and select a controlled, reachable helper
address for the same eight-step method/binary/separate-response exercise as on
Ethernet. The Ethernet PC's private `10.5.5.51` address needs an explicit
route or public UDP forwarding from ordinary cellular Internet. The default
request interval is 10 seconds, and unanswered-peer pacing retains the
library's 1-byte/second default. `LteCoapDemo`, which ran the same client over
LTE only from `exemples/lte/lte_coap.cpp`, was removed in 0.15.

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

`python3 tests/net/run_net_clients.py` runs the CoAP client with the actual
nRF91, STM32H753 and ESP32-C6 board headers: both profiles, registration or
link loss with close and reopen, pacing kept across repeated faults and clock
wrap, a modem fault without an application restart (the LTE subsystem restarts
the modem), pump queue refusal and coalescing, and an empty host. These use
substitutes for target hardware. A maintainer run of `CoapDemo` on nRF91x1
with modem firmware
`mfw_nrf91x1_2.0.1` registered on roaming LTE-M and reached 100 checked public
GET responses from `coap.me:5683` over plaintext UDP with `failures=0`.
The configured interval was 10000 milliseconds. Printed checkpoints at 1 and
every 10 responses through 100 each reported 2.05 Content and 66 payload
bytes; elapsed timestamps and packet/retransmission statistics were not
supplied. See the
[CoAP client hardware record](network-protocol-examples.md#hardware-evidence-for-the-coap-client-example).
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
clients at once, 400 connections in turn, slow and stalled clients and resets,
then the IP service closed and started again with a request and a page in
progress, after which both servers must answer. It checks the server, not an MCU
or its driver, and its timing says nothing of an MCU.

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

These runs used the MQTT test of EthernetTcpDemo, removed in 0.15.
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
result. `tests/net/run_mqtt.py` still runs the shared MQTT client over this TLS
profile through `Python/mqtt_tls_bridge.py` on the host.

### nRF9160 MQTT hardware results

The maintainer ran `LteMqttDemo` (removed in 0.15; `MqttDemo` runs the same
MQTT client over LTE) with modem firmware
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
