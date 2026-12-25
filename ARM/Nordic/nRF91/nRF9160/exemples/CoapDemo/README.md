# CoapDemo: Nordic Thingy:91 or nRF9160 DK

This project runs the new shared CoAP application in
`exemples/net/coap_client.cpp`. The example starts the network
`src/board.h` picks, opens its socket once `SockIntrfReady()` is true and gives
it to the shared protocol client; `src/board.h` contains configuration only.
The same application source runs on Ethernet, the Wi-Fi station and LTE.

See the [MQTT and CoAP example guide](../../../../../../docs/network-protocol-examples.md) for transport selection,
public peers, custom interfaces and the shared checks. The LTE-only and
Ethernet-only MQTT and CoAP examples it replaces were removed in 0.15.

## Build and connect

Import these IOcomposer projects:

1. `ARM/Nordic/nRF91/nRF9160/lib/ioc`, named `IOsonata_nRF9160`.
2. `ARM/Nordic/nRF91/nRF9160/exemples/CoapDemo/ioc`, named `CoapDemo`.

Build the library first, then the application using matching **Debug** or
**Release** configurations. Refresh/reopen the library project if an older
workspace import has stale source links. Each target has a project named
`CoapDemo`; use separate workspaces when keeping several target variants
imported.

The default console is Thingy:91 UART0, RX P0.19 and TX P0.18, at
**1000000 baud, 8N1, no flow control**. Keep the working nRF52840 Connectivity
Bridge or HciController firmware that forwards this UART to USB. This
application does not start a BLE or HCI host. Program the nRF9160 application
using the normal Thingy:91 setup and open the console before resetting it.

For the nRF9160 DK, select `NRF9160_DK` instead of `NORDIC_THINGY91` in
`src/board.h`. The console then uses UART0 RX P0.28 and TX P0.29 through VCOM0.
The timer is RTC0: trigger 0 supplies modem waits and trigger 1 drives the
foreground application pump.

The projects retain `NRF9160_XXAA`, Cortex-M33 Thumb hard-float, GNU C++23,
no exceptions and no RTTI. They link the existing Nordic modem library from
`external/sdk-nrfxlib/nrf_modem/lib/cellular/nrf9160/hard-float` and use
`ARM/Nordic/nRF91/ldscript/gcc_nrf9160_xxaa.ld`. Preserve the existing SDK layout
with `external/nrfx` and `external/sdk-nrfxlib` beside IOsonata.

Use the bare-metal library configurations, not the TaktOS variants. The board
selects `CryptoRngNrfInstance()`, whose CryptoCell provider requires secure
access. Keep the existing secure-image configuration and do not define
`NRF_TRUSTZONE_NONSECURE` in either the library or application.

`LTE_DEMO_RAT` selects the LTE modem. `LTE_DEMO_APN` defaults to
`nullptr`; set the SIM provider's APN string if required. `LTE_DEMO_RAT` and
`LTE_DEMO_RAT_PREF` both select LTE-M. After a modem fault the LTE subsystem
starts the modem again by itself. The SIM needs data service, DNS and
outbound access to the chosen peer. The setup code disables requested PSM,
eDRX and RAI for these continuous protocol checks.

The existing nRF91 socket port allows 30 seconds per connection attempt and
then applies the example's 100-millisecond send wait. DNS has its own modem
wait. Failed IPv6-only address attempts can be followed by an explicit IPv4
lookup. Preserve any `nRF91 socket ...` diagnostics with the registration and
application log.

## Peer and protocol configuration

Edit the settings in `src/board.h`, then rebuild the application.

The defaults are a read-only confirmable GET to
`californium.eclipseprojects.io:5683`, resource `/test`, with `COAP_DEMO_INTERVAL = 10000U`. A success is a 2.05 Content
response with at most 1024 payload bytes; public content can change, so its
body is not compared against a fixed string. The test uses plaintext UDP,
with no DTLS or OSCORE.

For full method, binary-echo and separate-response checks, set
`COAP_DEMO_PUBLIC_TEST` to `0` and `COAP_DEMO_HOST` to the reachable address
of your `Python/coap_server.py` instance. The shared guide describes all eight
steps and the helper setup. `COAP_DEMO_PROBING_RATE = 0U` selects the library's
default one-byte/second rate for unanswered peers; recovery after large
unanswered requests can therefore take longer than the minimum retry delay.

`board.h` picks the network for the same example source: `ETHERNET_PINS`,
`WIFI_DEVNO` (access point in `wifi_config.h`) or `LTE_DEMO_RAT`. The target
library must have that network; it is not a runtime selector. See the shared
guide.

## Validation

Run the new host checks from the repository root:

```sh
python3 tests/net/run_net_clients.py --protocol coap --target nrf9160
```

The host checks use substitutes for hardware and do not replace an ARM
compile/link or a board run. New-project validation results are recorded in
the shared guide. Previous nRF9160 and H753 hardware results apply to their
original examples; they do not establish a hardware result for this new
project.
