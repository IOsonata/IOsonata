# MQTT and CoAP client examples

`MqttDemo` and `MqttTlsDemo` run `exemples/net/mqtt_client.cpp`;
`CoapDemo` runs `exemples/net/coap_client.cpp`. Each example is one source, as
the web server `exemples/net/http_server.cpp` is: it starts the network that
`board.h` picks, opens its socket once `SockIntrfReady()` is true and gives it
to the shared MQTT or CoAP client as a `DeviceIntrf *`. The protocol code does
not depend on the modem, Ethernet or Wi-Fi driver.

These are the only MQTT and CoAP examples. `LteMqttDemo` and `LteCoapDemo`
(LTE only), `EthernetCoapDemo` (H753 Ethernet only) and the MQTT test of
`EthernetTcpDemo` were removed in 0.15: the projects below replace them.
`EthernetTcpDemo` keeps its UDP/TCP echo, DNS/HTTP and TLS 1.3 PSK echo tests.

## Projects and files

| Target | Library | MQTT project | MQTT over TLS project | CoAP project | Default network |
| --- | --- | --- | --- | --- | --- |
| nRF9160, Thingy:91 or DK | `IOsonata_nRF9160` | [MqttDemo](../ARM/Nordic/nRF91/nRF9160/exemples/MqttDemo/README.md) | [MqttTlsDemo](../ARM/Nordic/nRF91/nRF9160/exemples/MqttTlsDemo/README.md) | [CoapDemo](../ARM/Nordic/nRF91/nRF9160/exemples/CoapDemo/README.md) | LTE-M |
| nRF9151 DK or nRF9161 DK | `IOsonata_nRF91x1` | [MqttDemo](../ARM/Nordic/nRF91/nRF91x1/exemples/MqttDemo/README.md) | [MqttTlsDemo](../ARM/Nordic/nRF91/nRF91x1/exemples/MqttTlsDemo/README.md) | [CoapDemo](../ARM/Nordic/nRF91/nRF91x1/exemples/CoapDemo/README.md) | LTE-M |
| NUCLEO-H753ZI | `IOsonata_STM32H753` | [MqttDemo](../ARM/ST/STM32H7xx/STM32H753/exemples/MqttDemo/README.md) | [MqttTlsDemo](../ARM/ST/STM32H7xx/STM32H753/exemples/MqttTlsDemo/README.md) | [CoapDemo](../ARM/ST/STM32H7xx/STM32H753/exemples/CoapDemo/README.md) | Ethernet with DHCP |
| LPCXpresso54628 | `IOsonata_LPC54628` | [MqttDemo](../ARM/NXP/LPC546xx/LPC54628/exemples/MqttDemo/README.md) | - | [CoapDemo](../ARM/NXP/LPC546xx/LPC54628/exemples/CoapDemo/README.md) | Ethernet with DHCP |
| nRF7120 DK | `IOsonata_nRF7120x` | [MqttDemo](../ARM/Nordic/nRF71/nRF7120x/exemples/MqttDemo/README.md) | [MqttTlsDemo](../ARM/Nordic/nRF71/nRF7120x/exemples/MqttTlsDemo/README.md) | [CoapDemo](../ARM/Nordic/nRF71/nRF7120x/exemples/CoapDemo/README.md) | Wi-Fi with DHCP |
| ESP32-C6 | `IOsonata_ESP32C6` | [MqttDemo](../RISCV/Espressif/ESP32C/ESP32C6/exemples/MqttDemo/README.md) | [MqttTlsDemo](../RISCV/Espressif/ESP32C/ESP32C6/exemples/MqttTlsDemo/README.md) | [CoapDemo](../RISCV/Espressif/ESP32C/ESP32C6/exemples/CoapDemo/README.md) | Wi-Fi with DHCP |
| ESP32-C61 | `IOsonata_ESP32C61` | [MqttDemo](../RISCV/Espressif/ESP32C/ESP32C61/exemples/MqttDemo/README.md) | [MqttTlsDemo](../RISCV/Espressif/ESP32C/ESP32C61/exemples/MqttTlsDemo/README.md) | [CoapDemo](../RISCV/Espressif/ESP32C/ESP32C61/exemples/CoapDemo/README.md) | Wi-Fi with DHCP |
| ESP32-C5 | `IOsonata_ESP32C5` | [MqttDemo](../RISCV/Espressif/ESP32C/ESP32C5/exemples/MqttDemo/README.md) | [MqttTlsDemo](../RISCV/Espressif/ESP32C/ESP32C5/exemples/MqttTlsDemo/README.md) | [CoapDemo](../RISCV/Espressif/ESP32C/ESP32C5/exemples/CoapDemo/README.md) | Wi-Fi with DHCP, 2.4 GHz |
| ESP32-C3 | `IOsonata_ESP32C3` | [MqttDemo](../RISCV/Espressif/ESP32C/ESP32C3/exemples/MqttDemo/README.md) | [MqttTlsDemo](../RISCV/Espressif/ESP32C/ESP32C3/exemples/MqttTlsDemo/README.md) | [CoapDemo](../RISCV/Espressif/ESP32C/ESP32C3/exemples/CoapDemo/README.md) | Wi-Fi with DHCP |

`MqttTlsDemo` uses the TLS of the modem on the nRF91 boards. On NUCLEO-H753ZI
(Ethernet, named `MqttCertDemo` before 0.15) and on nRF7120x, ESP32-C6,
C61, C5 and C3 (Wi-Fi) it uses the native TLS 1.3 client of IOsonata over TCP.

| File | Responsibility |
| --- | --- |
| `exemples/net/mqtt_client.cpp` | Network start, MQTT identity, subscription, publication, payload checks and session recovery; TLS of the modem or of IOsonata |
| `exemples/net/coap_client.cpp` | Network start, CoAP public GET or controlled-helper requests, response checks and exchange recovery |
| Target `src/board.h` | Pins, network selection, timers, RNG provider and peer configuration |

The nRF91 `MqttTlsDemo` also links `exemples/net/net_demo_tls_ca.h` and
`net_demo_tls_ca.cpp`, which declare and hold the public demonstration CA.
The native TLS `MqttTlsDemo` projects instead link `net_demo_tls_trust.h` and
`net_demo_tls_trust.cpp`; the preparation helper generates their public DER CA
header beside `board.h`. The private CA/server keys remain on the test PC.

What the examples need from the network is in the library: `SockIntrfReady()`
(net/sock_intrf.h), the network interfaces that keep their link, IP, and the
LTE subsystem, which ends the open sockets at a loss of registration and
starts the modem again after a fault. The protocol implementations remain
`src/net/mqtt.cpp` and `src/net/coap.cpp`; the C++ `Mqtt : Device` and
`Coap : Device` wrappers accept `DeviceIntrf *`.

## Build and start

1. Import the selected MCU's `lib/ioc` project into IOcomposer.
2. Import its `exemples/MqttDemo/ioc`, `exemples/MqttTlsDemo/ioc` or
   `exemples/CoapDemo/ioc` project as listed above.
3. Configure the application's `src/board.h` for the board and peer.
4. Build the library first, then the application with matching Debug or Release
   configurations. For Nordic, use the bare-metal library configuration.
5. Program the intended MCU and reset it with the diagnostic console open.

The target variants use the same IOcomposer project names. Use separate
workspaces when keeping several variants of the same example imported.
The library must contain the committed MQTT/CoAP source links; refresh or reopen
an older workspace import and rebuild the library if those links are stale.

| Board | Console | Additional setup |
| --- | --- | --- |
| Thingy:91 | UART0 RX P0.19 / TX P0.18 | Keep the working nRF52840 UART-to-USB bridge; program the nRF9160 application |
| nRF9160 DK | UART0 RX P0.28 / TX P0.29, VCOM0 | Select `NRF9160_DK` instead of `NORDIC_THINGY91` in the board header |
| nRF9151 DK / nRF9161 DK | UART0 RX P0.26 / TX P0.27, VCOM0 | Use the nRF91x1 library and existing `NRF9120_XXAA` target configuration |
| NUCLEO-H753ZI | USART3 through ST-LINK VCP | Connect CN14 to Ethernet and assign a unique MAC address |
| LPCXpresso54628 | Flexcomm 0 through LPC-Link2 VCOM | Connect the RJ45 jack to Ethernet and assign a unique MAC address |
| nRF7120 DK | UARTE20 P1.00 TX / P1.01 RX | See the [station setup](../ARM/Nordic/nRF71/nRF7120x/exemples/WifiStationDemo/README.md) before flashing |
| ESP32-C6 | UART0 GPIO16/17 | Set the access point in `wifi_config.h` |
| ESP32-C61 / C5 | UART0 GPIO4 TX / GPIO5 RX | Set the access point in `wifi_config.h` |
| ESP32-C3 | UART0 GPIO21 TX / GPIO20 RX | Set the access point in `wifi_config.h` |

All consoles run at 1000000 baud, 8N1 without flow control, from `UART_DEVNO`
and `UART_PINS` of `board.h`, with a static 1024-byte UART TX FIFO. A timer
trigger queues the foreground pump every 20 milliseconds through the event
queue; no protocol work runs in the timer interrupt.

Nordic projects retain the existing `external/nrfx` and
`external/sdk-nrfxlib` layout, Cortex-M33 hard-float settings and modem library.
The nRF9160 project selects `gcc_nrf9160_xxaa.ld` and the `nrf9160/hard-float`
modem library; nRF91x1 selects `gcc_nrf9120_xxaa.ld` and `nrf9120/hard-float`.
The selected `CryptoRngNrfInstance()` requires the existing secure-image
configuration. Do not define `NRF_TRUSTZONE_NONSECURE` in the library or example.

H753 projects use the existing `external/lwip` dependency and
`gcc_stm32h753xx.ld`. Preserve `.eth_dma` in AXI SRAM at `0x24000000`, because
Ethernet DMA cannot access DTCM. The LAN8742A uses RMII, PHY address 0 and
TXD1 on PB13. Debug requires semihosting enabled; Release can run without the
debugger. The selected RNG is `CryptoRngStm32Instance()`.

## Selecting the network

`board.h` picks the network the way the sensor examples pick SPI or I2C; the
rest of the example is the same for all:

| `board.h` | Network | Timer | Projects |
| --- | --- | --- | --- |
| `ETHERNET_PINS` | `Ethernet` and IP | `IP_TIMER_DEVNO` | NUCLEO-H753ZI, LPCXpresso54628 |
| `WIFI_DEVNO` | `Wifi` station and IP, access point in `wifi_config.h` | `IP_TIMER_DEVNO` | nRF7120x, ESP32-C6, C61, C5, C3 |
| `LTE_DEMO_RAT` | LTE modem, with `LTE_DEMO_RAT_PREF` and `LTE_DEMO_APN` | `LTE_TIMER_DEVNO` | nRF9160, nRF91x1 |

Trigger 0 of the timer is the one of IP, or of the modem waits; trigger 1 runs
the pump. A board whose timers have one trigger (ESP32) gives the pump a timer
of its own with `MQTT_DEMO_PUMP_TIMER_DEVNO` or `COAP_DEMO_PUMP_TIMER_DEVNO`,
as `HTTP_DEMO_PUMP_TIMER_DEVNO` does for the web server.

The example starts the network once, at boot:

- Ethernet and the Wi-Fi station are a `NetIntrf` that brings its link up after
  Init and keeps it while IP polls it. Ethernet negotiates with its PHY. The
  Wi-Fi station joins the access point of its configuration, joins it again
  after a failure or a loss (after 2 seconds, the wait doubling after each
  failure up to 60 seconds) and starts again after an error that stops it.
  `IpInit` follows. A link loss ends the open sockets.
- LTE: `LteInit` starts the modem and the attach. PSM, eDRX and release
  assistance are not requested for these continuous checks. A loss of
  registration ends the open sockets, and the LTE subsystem starts the modem
  again after a fault (after 2 seconds, doubling up to 60 seconds).

A start that fails is reported on the console and the example stops there; a
board run with a failed start needs a reset. The pump then opens the socket
once `SockIntrfReady()` is true: the IPv4 address on Ethernet and Wi-Fi,
registration on LTE. The console reports the address (`Ethernet IPv4 ...`,
`Wi-Fi IPv4 ...`) or `Network ready`, and `Network down` at a loss.

For Ethernet configure `ETHERNET_PINS`, `ETHERNET_MAC_ADDR` and
`ETHERNET_PHY_ADDR`. For Wi-Fi set `WIFI_DEVNO`, then the country, SSID and
password of a WPA2-Personal access point in `wifi_config.h`. DHCP is enabled by
default through `MQTT_DEMO_DHCP` or `COAP_DEMO_DHCP`. For static addressing,
disable DHCP and set `<X>_DEMO_IP_ADDR`, `<X>_DEMO_NETMASK`,
`<X>_DEMO_GATEWAY` and `<X>_DEMO_DNS`. On the LAN the socket allows a
10000-millisecond DNS/connect wait and stream-send wait; on LTE the modem gives
DNS and connect their own wait and the send wait is 100 milliseconds. The
20-millisecond pump period is a scheduling interval, not a maximum duration for
a blocking network operation. `MQTT_DEMO_RNG_HEADER` and `MQTT_DEMO_RNG()` (or
the `COAP_` ones) name the random generator; without them the example uses the
`Crypto` engine of the MCU (the ROM RNG on LPC54628). The ESP32 boards select
`CryptoRngEsp32RadioInstance()` (`crypto_rng_esp32radio.h`): the radio random
number sampler that the Wi-Fi station takes its key exchange nonces from. It
gives bytes only while the PHY runs and fails before, and it turns on no SAR
ADC entropy source, which the C6 Wi-Fi library keeps off while Wi-Fi runs. So
the MQTT example draws its client ID once the network is first ready, not at
boot, on every board, and CoAP draws its tokens per request.

Each MCU library has one `SockIntrf` implementation, the modem one on nRF91
and the lwIP one on the others, so the selection is not a runtime network
selector.

### Interface requirements of the protocols

Protocol data flows through the socket, or through the TLS layer over it,
using the existing MQTT or CoAP implementation. The socket object lives for the
whole program. A lost connection stays disconnected until the example has
called Close and then Init again, even if the network itself has recovered, so
that a short interruption still produces fresh protocol initialization.

For MQTT, the interface must provide an ordered byte stream and support partial
reads and writes. For CoAP, it must preserve UDP-style message boundaries:
one write submits one whole datagram and one read returns at most one datagram.
A partial datagram write is a failure, not a request to send the remaining
bytes as another message. Receive truncation must be detectable. A raw UART
or SPI interface does not acquire these network semantics merely by being a
`DeviceIntrf`.

The examples use synchronous transfer results and set `MaxRetry` to zero for
bounded polling. A zero result means no progress yet; a negative transfer
result indicates failure. An interrupt-driven implementation whose negative
return means pending completion needs a suitable synchronous adapter before
it can be given to these protocol clients.

The ESP32-C6 station implementation and
[WifiStationDemo](../RISCV/Espressif/ESP32C/ESP32C6/exemples/WifiStationDemo/README.md)
supply `Wifi : NetIntrf`, scan/connect requests and an IP integration example.
C6 [MqttDemo](../RISCV/Espressif/ESP32C/ESP32C6/exemples/MqttDemo/README.md) and
[CoapDemo](../RISCV/Espressif/ESP32C/ESP32C6/exemples/CoapDemo/README.md) select
the Wi-Fi station and run the same example sources as the H753 projects. All
traffic uses the existing `SockIntrf` and IP service. A link loss ends the
socket, so the protocol resets and reopens, also after a brief interruption.

Both examples link with the GNU toolchain in Debug and Release, and pass the
host protocol, setup and recovery tests. The station has associated and
obtained an address on the board; MQTT and CoAP traffic and recovery over C6
Wi-Fi still require board validation. The CMSIS Wi-Fi file under
`DriverTemplates` still returns unsupported operations, and the
`DEVINTRF_TYPE_WIFI` identifier alone does not implement network access.

### Connection replacement

An interface pointer is selected for a connection, not exchanged beneath an
active protocol session. When the selected medium or endpoint is lost, report
it as unavailable, let the application reset its protocol state, close the old
connection, and open a fresh one. MQTT then sends a new CONNECT and subscribes
again. CoAP uses a fresh endpoint when its context is reset and preserves any
remaining unanswered-peer pacing delay in the application.

Changing the pointer cannot migrate an established TCP or MQTT session.
The current MQTT client uses clean sessions; the example has no durable
publication queue. Application delivery policy across reconnects remains
explicit. If a custom interface provides authenticated TLS, finish its
handshake before presenting it as connected to MQTT. `MqttDemo` and `CoapDemo`
default to plaintext TCP and UDP. The nRF91 `MqttTlsDemo` uses modem TLS
with CA-chain and hostname verification. The H753, nRF7120x and ESP32 `MqttTlsDemo`
use the shared native TLS client with CA-chain, DNS SAN and validity-date checks.
CoAP remains
plaintext; these examples do not enable DTLS or OSCORE.

## MQTT check

All `MqttDemo` targets default to the same settings:

```cpp
#define MQTT_DEMO_HOST "broker.emqx.io"
#define MQTT_DEMO_PORT 1883
#define MQTT_DEMO_INTERVAL 10000U
```

The [EMQX public broker page](https://www.emqx.com/en/mqtt/public-mqtt5-broker)
lists 1883 as unencrypted TCP and warns that every message is visible to
other users. The earlier default, test.mosquitto.org, closed most connections
before CONNACK on December 25, 2026, from the board and from `mosquitto_sub`
alike, while broker.emqx.io accepted the first CONNECT; set `MQTT_DEMO_HOST`
back to `"test.mosquitto.org"` if preferred. The nRF91 `MqttTlsDemo` stays on
test.mosquitto.org, because its CA is Mosquitto's. A public test needs no
broker on the PC, but the selected network must provide DNS and outbound TCP
access. For repeatable failure and recovery testing, use a broker you control.

The application uses eight random bytes from the configured RNG to make a
16-hex-digit suffix. The client ID is `iosnet<suffix>` and the topic is
`iosonata/demo/<suffix>/echo`. They remain stable during that boot, including
reconnections. Each board therefore has its own test topic without placing a
SIM identifier, device serial number or credential in a public publication.

After connecting, the application subscribes to that exact topic at QoS 1
and publishes synthetic sequence-numbered data. A checked exchange requires
both the broker's PUBACK and a matching returned topic and payload. The first
publication follows subscription; later publications are at least 10 seconds
apart. Retained or unrelated-topic messages do not count as live echoes, and
old QoS 1 duplicates do not increment the counter. A subscription grant below
QoS 1 fails this particular test even though the shared client supports QoS 0.

The example ignores one additional case without ending the session: a
non-retained QoS 0 publication on the exact test topic whose complete payload
is byte-for-byte identical to the current payload, after that QoS 1 exchange
has fully completed. The application must already have received the matching
QoS 1 self-echo and the broker's PUBACK, completed its pending acknowledgements
and counted the exchange (`!s_Waiting && s_EchoReceived`). The extra copy never
satisfies an outstanding echo and never increments the checked counter.
Starting a new publication or resetting the session revokes this eligibility.
Other non-retained QoS 0 publications on the exact test topic still fail.

Ignored copies have a separate counter, logged on the first and every tenth:

```text
MQTT extra QoS 0 copy ignored <count>, checked=<count>
```

This is an example policy applied through the same shared MQTT client on
each medium. It does not change MQTT parsing or establish where an additional
publication originated.

The public topic is not private or authenticated. Another broker client can
read or publish to it. To observe the exact topic from a PC, substitute the
suffix printed by the board:

```sh
mosquitto_sub -h broker.emqx.io -p 1883 \
  -t 'iosonata/demo/SUFFIX_FROM_CONSOLE/echo' -q 1 -v
```

The observer is optional. Keep it read-only while the board verifies payloads.
Use the application's checked-message counter, not successful socket writes,
as evidence of the round trip.

The keepalive is 60 seconds. Protocol operations and PUBACK/echo completion
use 30-second deadlines. Session failure closes the endpoint and permits a
fresh connection after the retry delay and network readiness. The existing
nRF91 port separately allows 30 seconds for each TCP connection attempt,
then applies the example's 100-millisecond send wait; DNS has its own modem
wait. Thus opening an endpoint can take longer than a foreground pump period.

Changing port 1883 to 8883 does not configure security. The public broker's
encrypted listeners use X.509 certificates. The native IOsonata TLS client
has separate external-PSK and limited P-256 certificate profiles; the latter
requires configured CA data, a matching DNS name and trusted UTC. Its algorithm
profile is not a promise of compatibility with every public broker chain.
See [shared networking documentation](networking.md) for the separate native
TLS and nRF91 modem credential paths.

### Echo failure diagnostics

When an incoming publication on the live test topic fails the echo check,
the application prints the reason before its existing failure summary:

```text
MQTT echo match=<0|1> done=<0|1>
MQTT echo rejected: <reason> qos=<n> dup=<0|1> len=<bytes> expected_seq=<8hex>
MQTT echo payload hex (<shown>/<total> bytes): <hex>
```

The short first line reports whether the complete received payload matches
the current payload (`match`) and whether the current QoS 1 exchange has
fully completed (`done`). It does not decode a missing sequence suffix from
the console capture.

Reasons distinguish the QoS, length, prefix, sequence encoding and a sequence
ahead of the expected value. The hex dump shows at most 32 payload bytes.
A sequence ahead also prints:

```text
MQTT echo sequence received=<8hex>
```

Capture those lines with the client ID, exact topic and subsequent failure
summary. They identify the rejected publication; the strict QoS 1 and payload
integrity checks remain in place. Retained messages, other topics and normal
old QoS 1 duplicates remain excluded from a live echo check. A different
client can publish to the same topic on this public broker, including when
the board uses TLS, but this possibility alone does not establish the cause
of an observed mismatch. The initial modem-TLS log below predates these
detailed diagnostics and does not identify the rejected packet.

### MQTT over modem TLS

The separate `MqttTlsDemo` projects for nRF9160 and nRF91x1 select the modem's
TLS 1.2 socket. They link the same `mqtt_client.cpp` and shared MQTT client
as `MqttDemo`. The example stores the CA, then opens and authenticates the
stream before MQTT starts on it; the modem does the TLS. Existing plaintext
example settings remain available.

The new board headers include `net_demo_tls_ca.h` and select:

```cpp
#define MQTT_DEMO_TLS_SEC_TAG 42420
#define MQTT_DEMO_TLS_CA_CERT g_NetDemoMosquittoCa
#define MQTT_DEMO_TLS_REPLACE_CA 0
#define MQTT_DEMO_HOST "test.mosquitto.org"
#define MQTT_DEMO_PORT 8883
#define MQTT_DEMO_INTERVAL 10000U
```

The [broker's service page](https://test.mosquitto.org/) lists port 8883 as
TLS without a required client certificate. The example requires peer
verification and supplies the configured hostname to the modem. Use the DNS
hostname whose identity the server certificate establishes; substituting a
numeric address changes the identity being checked. A TLS failure returns no
usable stream and never falls back to plaintext. This selection requires the
LTE modem; it is refused at compile time on another network.

#### Credential preparation

Reserve tag **42420** for this demo's CA. It is a persistent modem credential
slot, so do not share it with another application's trust configuration.
At startup the example starts LTE, checks that `LteDisconnect()` has put the
radio offline, prepares the CA, then checks `LteConnect()`. The example stops
if any step fails. The modem keeps the CA across its restarts after a fault,
and MQTT socket reconnections reuse it.

- With `MQTT_DEMO_TLS_REPLACE_CA = 0`, an existing CA at the selected tag is
  reused when reported present. Presence alone does not show that it matches
  the compiled CA. A false presence result can also mean credential listing
  failed; setup then attempts the configured CA write. Use only the dedicated
  tag owned by this demo.
- If no CA exists, the configured PEM string is written. Set
  `MQTT_DEMO_TLS_CA_CERT` to `nullptr` to require an already-provisioned CA.
- Setting `MQTT_DEMO_TLS_REPLACE_CA = 1` explicitly replaces the CA entry in
  that tag. Other credential types are not deleted. Return the setting to
  zero after provisioning to avoid rewriting it on each modem initialization.

The supplied `g_NetDemoMosquittoCa` is the public CA from
[the broker's HTTPS certificate link](https://test.mosquitto.org/ssl/mosquitto.org.crt),
retrieved on October 22, 2026. Its DER SHA-256 fingerprint is:

```text
FC:9E:45:E2:8F:6F:49:87:FD:14:81:E1:46:BC:FC:31:12:4E:F2:FA:BF:20:AB:04:7E:3F:85:92:C2:2B:65:39
```

The certificate records validity from June 9, 2020, 11:06:39 UTC through
June 7, 2030, 11:06:39 UTC. It is public test data, not a private key or a
production trust policy. Changing the broker requires its corresponding CA
and hostname configuration; an existing tag is not updated merely by changing
the compiled PEM string.

#### Verification scope and checks

The modem verifies the certificate chain and configured hostname, but does
not verify server certificate expiry. Nordic documents this limitation for
[nRF9160 firmware 1.2.8](https://nsscprodmedia.blob.core.windows.net/prod/software-and-other-downloads/dev-kits/nrf9160-dk/release_notes_modemfirmware/mfw_nrf9160_1.2.8_release_notes.txt)
and [nRF91x1 firmware 2.0.1](https://nsscprodmedia.blob.core.windows.net/prod/software-and-other-downloads/sip/nrf91x1-sip/nrf91x1-lte-modem-firmware/release-notes/mfw_nrf91x1_2.0.1_release_notes.txt).
This example does not add certificate validity-date enforcement. Expiration
alone is therefore not an expected-rejection test for this profile.

After a successful open the security label is
`TLS 1.2, CA/hostname verified`. Then require a QoS 1 subscription and a
checked self-echo, which requires both PUBACK and the matching returned
topic/payload. The client ID, topic, keepalive, timing and reconnect behavior
are the same as the plaintext example. Reconnection performs a fresh TLS
open before MQTT CONNECT and re-subscription.

For negative checks, use an unused dedicated tag with
`MQTT_DEMO_TLS_CA_CERT = nullptr` to exercise missing credentials, or a separate
owned tag containing a valid CA that does not trust the broker. The default
configured CA would otherwise automatically populate a missing tag. A
hostname check needs a reachable TLS server with a trusted CA and a mismatched
configured hostname; a nonexistent DNS name only tests name resolution.
There must be no MQTT subscription or new checked echo after failure. Restore
the correct configuration and verify a fresh session. Capture native socket
diagnostics and the modem firmware version with the result; host substitutes
cannot establish the modem's cryptographic behavior.

The public listener authenticates the server to this connection; it does not
authenticate the MQTT user or make public topics private. It is not mutual
TLS. The shared native TLS 1.3 PSK and P-256 certificate profiles remain
separate from modem TLS; the modem profile does not select or validate either
native implementation. Shared DTLS is not provided. The nRF91x1 hardware result and unresolved echo-check
failures are recorded below. nRF9160 modem-TLS hardware validation and fresh
automated ARM compile/link validation remain unestablished.

### One-shot LTE recovery test

The nRF91x1 `MqttTlsDemo` has an optional automatic radio-off/on test. Its
`src/board.h` leaves it disabled by default:

```cpp
#define MQTT_DEMO_LTE_RECOVERY_TEST 0
```

Set the value to `1`, rebuild and program the application, then leave the board
powered throughout the test. Use the existing VCOM0 console at 1000000 baud,
8N1 without flow control. The test runs automatically; the terminal records
its progress.

1. Capture the modem firmware, client ID, topic and at least one verified
   QoS 1 echo before the interruption.
2. Keep the session connected and the LTE network ready for 120 seconds.
   Closing the session before the test starts resets this arming interval.
   The timer measures connection age; it does not prove that MQTT has
   subscribed or verified an echo.
3. The example calls `LteDisconnect()` to put the radio offline, then holds it
   offline for 60 seconds measured from completion of that call. The
   application event queue and protocol handler continue running. MQTT
   observes the unavailable network, closes its session and starts its normal
   30-second reconnect delay.
4. The example calls `LteConnect()` to restore the radio. Network readiness
   remains blocked until fresh registration is observed after the accepted
   radio-on command; a stale cached registered state cannot reopen MQTT.
5. Require a fresh `TLS 1.2, CA/hostname verified` connection, a QoS 1
   subscription to the same boot's topic and a checked counter higher than
   the pre-loss value. The first checked echo of the new session is logged.

The test's progress messages are:

```text
LTE recovery test: radio off in 120 s of connected session
LTE recovery test: radio off for 60 s
LTE recovery test: radio on; waiting for registration
LTE recovery test: registration restored; waiting for MQTT
```

The final line confirms registration, not MQTT recovery; require the new
verified echo as well.

The deliberate interruption normally adds one application failure. A nonzero
failure counter during this test is expected; the pass requires successful
operation before and after the interruption without a board reset. The
existing reconnect delay must have elapsed and the network must be ready
before a new connection starts. Registration, DNS and TLS can add further
delay after the radio-on command.

The test runs once per boot. Normal reconnections cannot start another
intentional interruption. Return `MQTT_DEMO_LTE_RECOVERY_TEST` to `0` and
rebuild for ordinary continuous operation. Its default remains off, and the
other supplied examples retain their existing settings.

If radio-off fails, the test reports an abort rather than a successful outage.
A failed radio-on command leaves readiness blocked and is retried after
30 seconds. If fresh registration is not observed within 180 seconds after
an accepted radio-on command, the test ends inconclusive (`registration
unverified`) and the session follows `SockIntrfReady()` from there on. This
does not reset the board. A modem fault during the interruption or the
re-attachment also ends the one-shot test; the LTE subsystem starts the modem
again.
`offline notification missing; loss unverified` means the expected
unregistration was not observed; the example still attempts to restore the
radio. An aborted or unverified test is not evidence of a successful recovery.

This exercises controlled modem offline/online recovery through the existing
LTE API. A coverage-loss test instead needs actual RF attenuation or a
suitable shielded enclosure while board power and execution continue.
`RRC idle` alone is normal LTE behavior and does not establish disconnection.
Record actual loss and restored registration for that separate test.

The [host checks](#lte-recovery-control-checks) validate the optional control
with modem substitutes. A subsequent
[nRF9151 DK hardware capture](#follow-up-controlled-radio-offon-recovery)
confirms one commanded radio-off/on cycle with TLS/MQTT recovery. A fresh
automated ARM compile/link result remains unestablished.

### MQTT over shared native TLS certificates

The H753 `MqttTlsDemo` sets `MQTT_DEMO_TLS_SERVER_NAME`, which selects
TLS 1.3 of IOsonata over the Ethernet TCP socket. The nRF7120x and ESP32
projects use the TCP socket of the Wi-Fi station. The example layers
`Tls : DeviceIntrf` over that socket, pumps TLS before MQTT and starts MQTT
only after the handshake authenticates the server. MQTT receives the TLS interface through
its ordinary injected `DeviceIntrf *`. `board.h` contains configuration; the
protocol and certificate processing remain in shared sources.

The initial native certificate profile requires P-256 ECDSA/SHA-256 throughout
the certificate chain and P-256 key agreement, with AES-128-GCM/SHA-256 TLS 1.3.
It validates the configured CA path, DNS subjectAltName and certificate dates.
No RSA chains, client certificates, TLS 1.2, DTLS, CRL or OCSP checking are
implemented in this profile. The nRF91 modem TLS profile remains separate and
retains its documented verification behavior.

For a controlled test from the repository root:

```sh
python3 Python/mqtt_cert_demo.py prepare \
  --output ../mqtt-cert-demo --hostname iosonata.test
mosquitto -c ../mqtt-cert-demo/mosquitto.conf -v
```

The helper generates a local CA and server certificate, a TLS 1.3 Mosquitto
configuration and a public DER trust header in the H753 `MqttTlsDemo/src`.
For nRF7120x and ESP32, use `--header` to select
`MqttTlsDemo/src/net_demo_tls_trust_generated.h` in the board project. The private
keys stay outside the repository. The generated header is ignored by Git;
without it, the project compiles and reports missing configuration before
starting the network. Set `MQTT_DEMO_HOST` to the PC's reachable LAN address,
`MQTT_DEMO_PORT` to 8883 and `MQTT_DEMO_TLS_SERVER_NAME` to the generated DNS name.
The TCP address and verified certificate name are configured separately. A
hostname mismatch is not bypassed by connecting to a numerical address.

Build the library and clean/rebuild the new application after generating the
header, then provision time and read the console:

```sh
python3 Python/mqtt_cert_demo.py console --port /dev/cu.usbmodemYOUR_STLINK
```

This helper needs pyserial. Select the serial device for the board; its default
rate is the H753 project's 1000000 baud. The console accepts `time <Unix seconds>`
from the physically trusted commissioning PC. No connection opens until UTC is
set. The foreground pump reads at most 32 console bytes per pass, rejects
malformed/overflowing commands, and advances UTC with the monotonic timer across
wrap. Time changes while an endpoint is active are rejected. Reset clears UTC,
so it must be provisioned again. There is no build-time date or unauthenticated
network-time fallback. For deployed firmware, supply a trusted clock or an
authenticated commissioning method with suitable accuracy and persistence.

The new project's README contains full configuration, storage and hardware
checks. The example allocates 8192-byte handshake and 12288-byte
transcript work buffers in addition to the TLS context. It logs
`TLS 1.3, CA/hostname/time verified` only after authentication, then uses the
same MQTT subscription, PUBACK/echo checks and retry policy as the other MQTT
projects. A failed TLS attempt reports both `error` and `certificate_error`.

The native selection works over LTE TCP and Wi-Fi TCP as well as Ethernet;
the library and application must include the shared TLS/X.509 files, trust
source and chosen crypto engines. The three network library projects now link
TLS/X.509. No native-certificate LTE or Wi-Fi hardware result is claimed.
`MQTT_DEMO_TLS_SERVER_NAME` and `MQTT_DEMO_TLS_SEC_TAG` together are refused at
compile time.

## CoAP check

All supplied targets default to a public read-only profile:

```cpp
#define COAP_DEMO_PUBLIC_TEST 1
#define COAP_DEMO_HOST "californium.eclipseprojects.io"
#define COAP_DEMO_RESOURCE "test"
#define COAP_DEMO_PORT 5683
#define COAP_DEMO_INTERVAL 10000U
#define COAP_DEMO_PROBING_RATE 0U
```

The Eclipse IoT sandbox runs this public Californium CoAP server for testing
clients ([iot.eclipse.org sandboxes](https://iot.eclipse.org/projects/sandboxes/)).
The earlier default, [coap.me](https://coap.me/about), answered "port
unreachable" on UDP 5683 on December 25, 2026; set `COAP_DEMO_HOST` back to
`"coap.me"` once it answers again. This profile sends a confirmable GET with
Uri-Host and one Uri-Path segment. `COAP_DEMO_RESOURCE` contains that single raw segment, without a
leading slash, URL scheme, query or fragment. It must contain 1..255 bytes and
must not be `.` or `..`.

A checked response has code 2.05 Content and at most 1024 payload bytes. Its
body can change, so the public check reports its length rather than comparing
it with fixed content. This is a connectivity and CoAP GET check; it does not
establish the full helper exercise below. Public service availability and the
selected network's UDP policy can affect the result.

### Controlled helper exercise

Set `COAP_DEMO_PUBLIC_TEST` to `0` and point `COAP_DEMO_HOST` at a reachable
server you control. On that server, use Python 3.10 or newer:

```sh
python3 -m venv .venv-coap
. .venv-coap/bin/activate
python3 -m pip install aiocoap==0.4.17
python3 Python/coap_server.py --host SERVER_INTERFACE_IP --port 5683 --verbose
```

Replace `SERVER_INTERFACE_IP` with an address assigned to that server. The
helper binds one concrete address, not `0.0.0.0` or `::`; its loopback default
is for host tests. Allow UDP 5683 through the server's firewall. On macOS the
application firewall checks the interpreter binary itself, not the `python3`
link or the venv: allow the path that
`python3 -c 'import sys,os; print(os.path.realpath(sys.executable))'` prints,
or switch the firewall off for the test. Check with
`aiocoap-client coap://SERVER_INTERFACE_IP/hello` on the server.

Keep the server on the board's own subnet. A router between two local networks
can pass a ping from the computer to the board yet drop the UDP that the board
sends to the computer; the board then times out with error 5 and no request
reaches the server.

The eight-step cycle checks:

| Step | Request | Expected response |
| --- | --- | --- |
| 1 | CON GET `/hello` | 2.05 and `IOsonata CoAP` followed by newline |
| 2 | CON POST `/echo` | 2.05 and the exact binary request bytes |
| 3 | NON POST `/echo` | 2.05 and the same binary bytes |
| 4 | CON PUT `/value` | 2.04, empty body |
| 5 | CON GET `/value` | 2.05 and the stored binary bytes |
| 6 | CON DELETE `/value` | 2.02, empty body |
| 7 | CON GET `/value` | 4.04, empty body |
| 8 | CON GET `/slow` | Empty ACK, then a separate CON 2.05 with `separate response` followed by newline |

Binary lengths rotate through 1, 16, 257 and 900 bytes across cycles. The
helper's `/value` resource is shared and volatile; use one board per helper
instance and avoid modifying that resource during the check. All requests
remain at least `COAP_DEMO_INTERVAL` apart. The helper has no authentication
or persistent storage.

For Ethernet on the same LAN, use the server's LAN address. A private address
such as `10.5.5.51` is not directly reachable through ordinary cellular
Internet. LTE needs a public/routed server, an explicit VPN/private-APN route,
or a suitable router forwarding UDP 5683 to the PC. With forwarding, the board
uses the router's reachable address and the helper binds the PC's own address.
Carrier or upstream NAT can prevent that forwarding arrangement.

### CoAP recovery and limits

The client keeps one exchange outstanding. Its configured operation deadline
is 95 seconds; a silent confirmable request can consume roughly 93 seconds
of retransmission time before failure. An explicit transport or Reset error
can be reported sooner. Protocol failures can release the exchange while
retaining the live UDP endpoint; transport loss closes it and requires a new
endpoint and protocol initialization.

`COAP_DEMO_PROBING_RATE = 0` selects the library default of one byte per second
for an unanswered peer. Successfully transmitted request bytes, including
retransmissions, can impose an additional wait before the next request. The
application retains that wait across connection replacement and also observes
its minimum retry delay. The default is appropriate for these public-network
checks; a controlled LAN test may explicitly choose another rate. It does not
limit normal requests when the peer responds.

The shared client supports unicast GET/POST/PUT/DELETE, CON/NON, piggyback and
separate responses, retransmission, Reset and duplicate CON acknowledgement.
It has a maximum complete datagram of 1152 bytes and at most 16 options. It
does not implement DTLS, OSCORE, Observe, blockwise transfer, multicast,
proxying, CoAP over TCP or an embedded server engine. See
[networking documentation](networking.md) for ownership, option and timing
details.

## Validation status

The examples became self-contained on December 24, 2026: the network start
moved from `net_demo.cpp` into each example, and the library took over the
socket end at a loss of LTE registration and the modem restart after a fault.
The host checks were rewritten with library substitutes
(`tests/net/client_stubs/client_host.h`) and passed at O0/O2 with
ASan/UBSan:

| Runner | Checks |
| --- | --- |
| `run_net_clients.py` | MQTT and CoAP protocol tests over two substitute socket peers, with the actual board headers of nRF7120x, nRF9160, nRF91x1, STM32H753, LPC54628 and ESP32-C6, C61, C5, C3, the MQTT client ID drawn at the first network-ready and its failed draw retried, CoAP public and helper profiles, empty host; `client_setup_test.cpp` for both examples on Ethernet, Wi-Fi (one trigger per timer, pump on its own timer) and LTE: start sequence, pump queueing, coalescing and refused queue, readiness logs, loss and return, failed starts |
| `run_mqtt_tls_demo.py` | MQTT test with the nRF9160 and nRF91x1 `MqttTlsDemo` boards; CA provisioning scenarios with default, existing-only and replace settings; radio-off test scenarios with plain and modem TLS; network compile guards; nRF91 socket and LTE core tests |
| `run_native_tls_demo.py` | MQTT test over a TLS layer with the H753, nRF7120x and ESP32 `MqttTlsDemo` boards; console UTC, its wrap, handshake before MQTT and reconnect on Ethernet, Wi-Fi and LTE, missing CA; provisioning helper |

The setup test peer answers as an MQTT broker, so each scenario also checks a
QoS 1 echo after a start, a return and a radio-off test.
`tests/esp32/run_rng_radio.py` runs the radio RNG engine with the PHY state and
the sampler as substitutes, and three source mutants fail it. ESP32-C6, C61, C5
and C3 `MqttDemo` and `CoapDemo` link with the GNU toolchain, and LPC54628 ones
with the ARM toolchain (`tests/lpc/peripheral_link.py`); the STM32H753 and
nRF91 projects compile with the ARM toolchain. The C61 and C5 have no board
to run on.

First board runs of the new structure, ESP32-C6 on Wi-Fi, December 25, 2026,
with the radio RNG:

| Example | Peer | Result |
| --- | --- | --- |
| `MqttDemo` | `test.mosquitto.org:1883` | First run: client ID after `Wi-Fi IPv4`, subscribed, first QoS 1 echo with `failures=0`. Later runs ended before CONNACK (`MQTT FAIL: session ended, mqtt_error=2`); `mosquitto_sub` from the same network needed three and then four CONNECTs to get one accepted |
| `MqttDemo` | `broker.emqx.io:1883` | 50 checked QoS 1 echoes with `failures=0` over about 8 minutes. Three boots gave three client IDs: `934b581d778def84`, `d453266059fb7fa8`, `179df0eb8bb1df0c` |
| `CoapDemo` | `coap.me:5683` | Timeout (error 5); `aiocoap-client coap://coap.me/test` got "port not open" from the same network |
| `CoapDemo` | `californium.eclipseprojects.io:5683` | 30 public GET checks with `failures=0`, payloads of 59 to 62 bytes. During a later run, 1000 pings of 1400 bytes at 10 ms got 996 replies, no duplicates, average 29 ms; the exchanges of that run timed out while `aiocoap-client` from the Mac got no answer from the server either |
| `CoapDemo` | `Python/coap_server.py` on the same subnet | All eight steps and `CoAP methods, CON/NON and separate response verified`; with the server stopped after step 4, two timeouts, then the cycle again from step 1 without a reset; 16-byte and 257-byte cycles checked (`checked 20`, `checked 30`) after the macOS firewall of the server had blocked five exchanges. A second run from boot: 70 exchanges with `failures=0`, nine cycles, two of them with 900-byte payloads (exchanges 25 to 32 and 57 to 64), each echo and stored value compared byte for byte |

These are the first CoAP exchanges over lwIP UDP on a board. With the server
on another subnet, behind a second access point, no request from the board
reached it (`tcpdump` on the server saw nothing) although pings from the
server reached the board. Recovery after a Wi-Fi loss was not run: the access
point could not be switched off. The records below were made with the earlier
`net_demo.cpp` structure.

Run the example checks from the repository root:

```sh
python3 tests/net/run_net_clients.py
python3 tests/net/run_net_clients.py --protocol mqtt --target nrf9160
python3 tests/net/run_net_clients.py --protocol coap --target stm32h753
```

The runner accepts `--protocol mqtt|coap|all` and
`--target nrf9160|nrf91x1|stm32h753|lpc54628|esp32c6|esp32c61|esp32c5|esp32c3|all`.
The original plaintext-example default matrix, before the ESP32 and LPC54628
boards were added, passed:

| Check | Result |
| --- | --- |
| All six project source links and actual application/setup board headers | Host syntax passed for nRF9160, nRF91x1 and STM32H753 |
| MQTT application with the actual shared protocol implementation | O0/O2 ASan/UBSan passed for all three target configurations |
| CoAP public and helper profiles with the actual shared protocol implementation | O0/O2 ASan/UBSan passed for all three target configurations |
| Empty-host startup guard for both protocols | O0/O2 ASan/UBSan passed on the first target configuration |
| LTE, Ethernet and custom setup implementations | O0/O2 ASan/UBSan passed with hardware substitutes |

This run completed 28 sanitized runtime builds. Protocol fixtures inject
different `DeviceIntrf` implementations and check fresh protocol sessions
after endpoint replacement. CoAP checks also cover all eight helper steps,
public response bounds, datagram boundaries, duplicate acknowledgements and
retained probing delay through repeated loss and clock wrap. Setup fixtures
exercise startup, initialization retries, network status and deferred pumping.

The hardware interfaces in this automated run are host substitutes. These
checks do not perform an ARM compile/link, a live public-server session or a
hardware test. Subsequent maintainer-supplied hardware evidence is recorded
below with its observed scope.

The established protocol tests remain available separately:

```sh
python3 tests/net/run_mqtt.py
python3 tests/net/run_coap.py --require-interop
python3 tests/net/run_nrf91_socket.py
```

Their existing results and dependencies are documented in
[networking.md](networking.md).

### Native certificate example checks

```sh
python3 tests/net/run_native_tls_demo.py
python3 tests/net/run_tls_cert.py
```

The native example runner passed 22 runtime binaries at O0/O2 with ASan/UBSan:
12 setup binaries across LTE, Ethernet and Wi-Fi with configured or missing CA
data, plus the shared MQTT application with the board header of each of the
five native `MqttTlsDemo` projects. It checks UTC
gating, malformed/overlong commands, timer wrap, connection changes, TLS
initialization failure and deferred MQTT startup. No MQTT CONNECT or verified
peer message is produced while the lower interface is opening or after setup
fails. Each reconnection starts a fresh MQTT deadline and subscription.

It also checked the `MqttTlsDemo` projects of NUCLEO-H753ZI and ESP32-C6,
C61, C5 and C3 with the native TLS/X.509 links of their libraries and of the
nRF91 libraries, the actual board headers with and without a generated CA,
native setup syntax with both Nordic board configurations, conflicting
TLS-selection rejection, and locally generated P-256 credentials with OpenSSL
hostname verification. A serial substitute checked UTC commands, acknowledgment,
retry after a board startup prompt and console cleanup in the PC helper.
The setup fixture scripts TLS state and substitutes hardware. Real TLS and
certificate cryptography are exercised separately by `run_tls_cert.py`.
No fresh ARM compile/link, Mosquitto listener execution or native-certificate
board result is established by the setup runner.

### Modem TLS profile checks

Run the dedicated profile checks from the repository root:

```sh
python3 tests/net/run_mqtt_tls_demo.py
python3 tests/net/run_mqtt_tls_demo.py --target nrf9160
python3 tests/net/run_mqtt_tls_demo.py --target nrf91x1
```

The initial modem TLS profile validation passed for both target configurations:

| Check | Result |
| --- | --- |
| Actual board headers with the application, setup and CA sources | Six host syntax checks passed |
| Modem TLS selected with Ethernet or a custom medium | Both unsupported selections rejected at compile time |
| Secure MQTT application with the actual shared client | Four O0/O2 ASan/UBSan binaries passed |
| Credential preparation and network setup | Six O0/O2 ASan/UBSan binaries passed across 24 scenario executions |
| Actual nRF91 socket port with modem substitutes | Two O0/O2 ASan/UBSan binaries passed |

This completed 12 sanitized runtime binaries and 30 runtime process
executions. Setup checks cover missing/stored CA credentials, explicit
replacement, the pre-provisioned-only setting, initialization/radio-off/write/
post-write-check/reattach failures, retry timing with clock wrap, TLS-only
stream opens, datagram rejection, partial-open cleanup and recovery after
socket, registration or modem faults. Socket reconnections are checked to
avoid repeated CA writes. The existing plaintext example matrix was also
rerun successfully across all 28 sanitized runtime builds after this change.

These checks use host substitutes for the modem. They do not perform an ARM
compile/link, a modem TLS handshake, certificate authentication or a live
broker session, and do not validate modem firmware behavior. The plaintext
MQTT and CoAP hardware records below do not establish TLS operation.

The echo diagnostic update passed `run_net_clients.py --protocol mqtt`
(14 sanitized runtime builds) and the full `run_mqtt_tls_demo.py` runner
at O0/O2 with ASan/UBSan. The application fixture checks all five rejection
reasons, metadata and payload bytes captured before release, empty and binary
payloads, and the 32-byte sample limit. A valid MQTT QoS 0 publication confirms
that an application rejection can have `mqtt_error=0 mqtt_result=0`. Accepted
duplicates, retained messages and other topics produce no rejection diagnostic.
These results validate the diagnostics, not the cause of the hardware failure.

The additional QoS 0 copy policy also passed
`run_net_clients.py --protocol mqtt` (14 sanitized runtime builds) and
`run_mqtt_tls_demo.py` (12 binaries and 30 process executions), at O0/O2 with
ASan/UBSan for all configured targets. The fixtures check ignoring an exact
copy after a completed exchange, rejection while acknowledgements remain
pending, changed payload bytes or length, and revoked eligibility after the
next publication or a session reset. These are host checks; they add no ARM
compile/link, hardware or live-broker result and do not resolve the incomplete
hardware payload captures or console truncation.

### LTE recovery control checks

The expanded `run_mqtt_tls_demo.py` runner passed with 16 O0/O2 ASan/UBSan
runtime binaries and 50 runtime process executions. Four added setup binaries
cover plain LTE and modem TLS at both optimization levels, contributing
20 recovery scenario executions.

The recovery fixtures check continuous connected-endpoint arming, resetting
the timer after an early loss or endpoint replacement, the 60-second off
interval, continued foreground processing and clock wrap. They exercise stale
or premature registration, radio-off failure, paced radio-on retries, missing
offline notification, the 180-second registration timeout and subsequent LTE
reinitialization, and modem faults during each active recovery phase. The
test also verifies that the one-shot cannot repeat after reconnecting and
that a normal radio cycle does not repeat credential preparation.

The actual nRF91x1 board configuration with recovery enabled passed host
syntax checking. Selecting the recovery option with Ethernet or a custom
medium was rejected at compile time. The existing
`run_net_clients.py --protocol mqtt` matrix also passed all 14 O0/O2
ASan/UBSan runtime builds across the three target applications and the LTE,
Ethernet and custom setup configurations.

These checks use modem and hardware substitutes. They do not establish an
ARM compile/link, a physical radio cycle, a live TLS handshake or broker
session, or RF coverage-loss recovery. The earlier 990-echo hardware record
did not exercise this optional control.

### Hardware evidence for the modem TLS MQTT example

The maintainer ran `MqttTlsDemo` on nRF91x1 with modem firmware
`mfw_nrf91x1_2.0.1`. The console reported `TLS CA stored under tag 42420`,
roaming LTE-M registration and a connection to `test.mosquitto.org:8883`
labelled `TLS 1.2, CA/hostname verified`. The client ID was
`iosnetd92521fd559d5c03` and the QoS 1 subscription used
`iosonata/demo/d92521fd559d5c03/echo`.

The log contains successful self-echo checks and repeated application failures:

| Session | Observed result |
| --- | --- |
| Initial TLS/MQTT session | Printed checked counter 1; the later failure reported checked 4 and failures 1. |
| First automatic reconnect | Fresh verified TLS connection and QoS 1 subscription; checked 5 with failures 1, then a failure at checked 5 and failures 2. |
| Second automatic reconnect | Fresh verified TLS connection and QoS 1 subscription; checked 6 with failures 2, then a failure at checked 6 and failures 3. |

All three failures reported `echo payload or QoS mismatch` with
`mqtt_error=0 mqtt_result=0`. The application followed its configured
30-second reconnect policy after the first two failures. Those zero fields
describe the shared MQTT client's state; they do not explain the application's
rejected echo. The example already ignores retained messages, other topics
and normal old QoS 1 duplicates. That initial log does not identify the
rejected QoS, payload or sequence, and the underlying cause remains unresolved.
Use the [echo failure diagnostics](#echo-failure-diagnostics) to capture a
recurrence; adding diagnostics does not establish a fix.

This establishes initial CA provisioning, TLS/MQTT interoperability, six
checked self-echoes and the two observed automatic session reconnections on
the tested nRF91x1 hardware. It does not establish a clean extended run,
deliberate broker or radio-loss recovery, wrong-CA/hostname rejection or
nRF9160 modem-TLS operation. No fresh automated ARM compile/link validation
is claimed.

#### Follow-up: received QoS 0 publication

A later run with the same modem firmware reported reuse of the stored CA at
tag 42420, a verified TLS connection, a QoS 1 subscription and checked echo 1
with no failures. Client `iosnet172bbd285c24efa7` used topic
`iosonata/demo/172bbd285c24efa7/echo`. The new diagnostic then reported:

```text
MQTT echo rejected: QoS qos=0 dup=0 len=22 expected_seq=00000004
```

This identifies the rejection as a received publication reporting QoS 0.
The payload hex line and failure summary were truncated in the supplied
console capture. The visible bytes resemble the demo payload prefix, but do
not include its sequence suffix. `expected_seq` is the application's expected
value, not a decoded received sequence or a verified-echo count. The capture
does not establish the full payload, the publication's origin or a cause for
the missing console bytes. It also does not establish that the earlier three
failures rejected the same kind of message.

The maintainer subsequently supplied a run using client
`iosnet00c6a7784c9623aa` and topic `iosonata/demo/00c6a7784c9623aa/echo`.
The continued log spans three sessions in that same run. Each rejected
publication reported QoS 0 and length 22:

| Session | Checked counter before rejection | Expected sequence at rejection | Failure counter |
| --- | --- | --- | --- |
| Initial session | 1 | `00000001` | 1 |
| First reconnect | 2 | `00000002` | 2 |
| Second reconnect | Progressed through 6 | `00000006` | 3 |

The second supplied payload dump contains 40 hex characters, while 22 bytes
require 44. Other payload dumps and failure summaries are also cut off. These
captures do not establish byte equality with the demo's current payload or
the full received sequence. The publication's origin and the console
truncation cause remain unresolved, and no PC observer result has been
provided.

The application still publishes at QoS 1 and requires a QoS 1 SUBACK result.
Its additional-copy policy above applies only after a completed QoS 1
exchange and an exact full-payload comparison. The historical captures do not
prove that their rejected packets meet those conditions, so they do not
establish a hardware fix. An independent PC subscriber can capture the QoS,
length and complete payload without relying on the board console:

```sh
mosquitto_sub -h test.mosquitto.org -p 1883 -V mqttv311 -q 1 \
	-t 'iosonata/demo/00c6a7784c9623aa/echo' \
	-F 'qos=%q len=%l hex=%x'
```

Use the topic printed by the current board run; a new boot selects a new
random topic. This observer uses the public plaintext listener, while the
board stays on TLS port 8883. The command only subscribes. A matching QoS 0
capture would independently establish broker-delivered traffic to that
subscriber; it would not identify the original publisher. The
[Mosquitto client manual](https://mosquitto.org/man/mosquitto_sub-1.html)
documents these output fields. Those earlier captures do not establish a fix.

#### Follow-up: continued run without failures

A later maintainer capture used client `iosnetbd19c00cd4898c0a` with
`mfw_nrf91x1_2.0.1`. It reported reuse of the stored CA at tag 42420,
roaming LTE-M registration and `test.mosquitto.org:8883` with
`TLS 1.2, CA/hostname verified`. The QoS 1 subscription used
`iosonata/demo/bd19c00cd4898c0a/echo`, followed by:

```text
MQTT QoS 1 echo checked 1, failures=0
MQTT QoS 1 echo checked 10, failures=0
```

The maintainer then supplied the continuation of this same client/topic run.
Every tenth checkpoint from 20 through 990 also reported `failures=0`.
The last supplied checkpoint was:

```text
MQTT QoS 1 echo checked 990, failures=0
```

This establishes 990 verified QoS 1 self-echoes with zero reported failures
in the supplied run. No extra-copy, rejection or reconnect line appears in
the continued capture, so it does not demonstrate the additional-copy path
or resolve the earlier publication origin and console truncation. No measured
elapsed time was supplied. Deliberate recovery and negative CA/hostname
checks remain unestablished by this run.

#### Follow-up: reported stop on modem firmware 2.0.4

A separate run with `mfw_nrf91x1_2.0.4` and client
`iosnetd4f4b120106ac424` reached checked counter 20 with `failures=0`
before the maintainer reported a stop. Its supplied console log contained no
recovery-test progress messages. The debugger screenshot showed SIGTRAP and
address `0xdeadbeee`, without a usable backtrace or captured fault registers.
The cause and any relationship to the optional radio test remain unresolved;
that screenshot alone does not establish a CPU or modem fault.

#### Follow-up: controlled radio-off/on recovery

The maintainer subsequently ran the optional recovery test on the nRF9151 DK
with `mfw_nrf91x1_2.0.4`. Setup reused the stored CA under tag 42420 and
registered on roaming LTE-M. The connection used `test.mosquitto.org:8883`
with `TLS 1.2, CA/hostname verified`, client
`iosnet8a18d4bde00366c4` and topic
`iosonata/demo/8a18d4bde00366c4/echo`.

The initial capture records the complete controlled interruption and first
recovered exchange:

| Stage | Observed result |
| --- | --- |
| Before interruption | The 120-second arming message appeared, MQTT subscribed at QoS 1, and checked counters 1 and 10 reported zero failures. |
| Radio off | The 60-second radio-off message was followed by `Network down`, `MQTT FAIL: network down` at checked 12 and failures 1, then `Unregistered, state 0`. |
| Radio restored | The radio-on message was followed by registration state 2, fresh roaming LTE-M registration and `Network ready`. |
| Protocol recovered | A new verified TLS connection and QoS 1 subscription used the same client ID and topic. The next verified echo reported checked 13 with failures still 1. |

This passes one commanded modem offline/online recovery of MQTT over TLS.
The unchanged client ID and topic, continuing checked counter and absence
of another startup banner support recovery in the same application run,
without an observed board reset. The single reported failure was the expected
response to the deliberate network interruption.

The maintainer then supplied the continuation of the same client/topic run.
Every tenth checkpoint from 20 through 90 reported `failures=1`. The checked
counter therefore establishes 78 verified exchanges after the interruption
at checked 12. The continuation contains no additional failure, reconnect or
startup message.

The 120-second arming period and 60-second off hold are the configured values
printed by the test; the capture has no timestamps to measure them
independently. Actual RF coverage-loss recovery, repeated-cycle reliability
and long-term stability remain unestablished by this single-cycle capture.
This result does not diagnose or resolve the earlier reported stop.

### Hardware evidence for the MQTT client example

The maintainer's first hardware log for the new `MqttDemo` reports nRF91x1
with modem firmware `mfw_nrf91x1_2.0.1`. It registered on roaming LTE-M,
reported network ready and connected to `test.mosquitto.org:1883` over
plaintext TCP. The client ID was `iosnet0201acf5a919bd59` and the topic was
`iosonata/demo/0201acf5a919bd59/echo`. A QoS 1 echo was checked at counter 1
with `failures=0`.

This confirms one successful MQTT round trip for the MQTT client's
LTE path on the tested nRF91x1 hardware. Recovery, an extended run and TLS
are not established by this log. No fresh automated ARM compile/link result
is claimed.

### Hardware evidence for the CoAP client example

The maintainer's first hardware log for the new `CoapDemo` reports nRF91x1
with modem firmware `mfw_nrf91x1_2.0.1`. The startup banner identified
`Generic CoAP over LTE UDP` (now `CoAP over LTE UDP`) and the public read-only
GET profile. The modem
registered on roaming LTE-M, and the application reported network ready.
The console then showed:

```text
CoAP UDP peer coap.me:5683, plaintext, interval 10000 ms
CoAP public GET checked 1 code=2.05 bytes=66 failures=0
CoAP public GET smoke test verified
```

The maintainer subsequently supplied the continued log through checked
counter 100. The printed checkpoints at 1 and every 10 responses through
100 all reported 2.05 Content, 66 payload bytes and `failures=0`. The last
checkpoint was:

```text
CoAP public GET checked 100 code=2.05 bytes=66 failures=0
```

This confirms 100 application-checked public CoAP GET responses over LTE UDP
on the tested nRF91x1 hardware, with zero reported application failures and
a configured 10000-millisecond request interval. The log contains no elapsed
timestamps or packet/retransmission statistics. It does not establish the
full controlled-helper exercise, deliberate loss/recovery behavior or
long-run stability. The test uses plaintext UDP; DTLS and OSCORE are not
implemented. No fresh automated ARM compile/link result is claimed.

### Hardware evidence from the original examples

The maintainer supplied these MQTT-over-LTE results for `LteMqttDemo`, removed
in 0.15:

| Target | Modem firmware | Observed result |
| --- | --- | --- |
| nRF9160 | `mfw_nrf9160_1.2.8` | Roaming LTE-M, `test.mosquitto.org:1883`, QoS 1 subscription and verified echoes at 1 and 10, both with `failures=0` |
| nRF91x1 | `mfw_nrf91x1_2.0.1` | Roaming LTE-M, `test.mosquitto.org:1883`, QoS 1 subscription and verified echo at 1 with `failures=0` |

The nRF91x1 log identified client `iosltee282c3c1af8e35d7` and topic
`iosonata/lte/e282c3c1af8e35d7/echo`. That confirms the original LTE example
and its shared MQTT/socket path on the tested nRF91x1 hardware. The log does
not establish an extended run, recovery test, TLS test or a run of the new
`MqttDemo`.

H753 MQTT/TLS results likewise belong to the MQTT test of EthernetTcpDemo,
removed in 0.15.
These records do not substitute for testing the new `MqttDemo` and `CoapDemo`
applications. The earlier intermittent H753 TLS issue remains unresolved;
the confirmed port-mismatch incident did not establish its cause or fix.

## Related guides

- [Networking](networking.md): sockets and protocol implementation limits.
- [Bluetooth](bluetooth-user-guide.md): gateway applications and nRF91 modem build variants.
- [Getting Started](getting-started.md): library and application builds.
