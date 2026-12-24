# MqttDemo: nRF9151 DK or nRF9161 DK

This project runs the new shared MQTT application in
`exemples/net/mqtt_client.cpp`. The example starts the network
`src/board.h` picks, opens its socket once `SockIntrfReady()` is true and gives
it to the shared protocol client; `src/board.h` contains configuration only.
The same application source runs on Ethernet, the Wi-Fi station and LTE.

See the [MQTT and CoAP example guide](../../../../../../docs/network-protocol-examples.md) for transport selection,
public peers, custom interfaces and the shared checks. The LTE-only and
Ethernet-only MQTT and CoAP examples it replaces were removed in 0.15.

## Build and connect

Import these IOcomposer projects:

1. `ARM/Nordic/nRF91/nRF91x1/lib/ioc`, named `IOsonata_nRF91x1`.
2. `ARM/Nordic/nRF91/nRF91x1/exemples/MqttDemo/ioc`, named `MqttDemo`.

Build the library first, then the application using matching **Debug** or
**Release** configurations. Refresh/reopen the library project if an older
workspace import has stale source links. Each target has a project named
`MqttDemo`; use separate workspaces when keeping several target variants
imported.

The nRF9151 DK and nRF9161 DK use UART0 through the interface MCU's
**VCOM0**, RX P0.26 and TX P0.27, at **1000000 baud, 8N1, no flow control**.
Program the selected nRF91x1 application target using the normal DK setup,
then reset it with the console open. RTC0 trigger 0 supplies modem waits and
trigger 1 drives the foreground application pump.

The project retains the existing nRF91x1 `LteUdp` target settings:

| Setting | Value |
| --- | --- |
| Target definition | `NRF9120_XXAA` |
| CPU and ABI | Cortex-M33, Thumb, hard-float |
| Linker script | `ARM/Nordic/nRF91/ldscript/gcc_nrf9120_xxaa.ld` |
| Modem library | `external/sdk-nrfxlib/nrf_modem/lib/cellular/nrf9120/hard-float` |
| C++ | GNU C++23, no exceptions, no RTTI |

The `nrf9120` names are the existing SDK/compiler selections for this port.
Keep the `external/nrfx` and `external/sdk-nrfxlib` layout used by the other
nRF91x1 examples; startup and modem shared-memory placement come from the
existing library and linker script.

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

The defaults are `MQTT_DEMO_HOST = "test.mosquitto.org"`, TCP port `1883`
and `MQTT_DEMO_INTERVAL = 10000U`. The application generates a boot-stable
`iosnet<16-hex-suffix>` client ID and subscribes to
`iosonata/demo/<16-hex-suffix>/echo` at QoS 1. It publishes synthetic data
and verifies its own returned topic and payload together with the broker's
PUBACK. A subscription alone is not a completed echo check.

The public test needs no local Mosquitto process. It uses plaintext TCP;
changing the port to 8883 does not configure TLS or certificate authentication.
For repeatable broker-restart tests, configure a reachable broker you control.
The shared guide explains the expected counters and connection recovery.

`board.h` picks the network for the same example source: `ETHERNET_PINS`,
`WIFI_DEVNO` (access point in `wifi_config.h`) or `LTE_DEMO_RAT`. The target
library must have that network; it is not a runtime selector. See the shared
guide.

## Validation

Run the new host checks from the repository root:

```sh
python3 tests/net/run_net_clients.py --protocol mqtt --target nrf91x1
```

The host checks use substitutes for hardware and do not replace an ARM
compile/link or a board run. New-project validation results are recorded in
the shared guide. Previous nRF9160 and H753 hardware results apply to their
original examples; they do not establish a hardware result for this new
project.
