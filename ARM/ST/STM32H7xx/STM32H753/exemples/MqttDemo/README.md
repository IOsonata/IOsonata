# MqttDemo: NUCLEO-H753ZI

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

1. `ARM/ST/STM32H7xx/STM32H753/lib/ioc`, named `IOsonata_STM32H753`.
2. `ARM/ST/STM32H7xx/STM32H753/exemples/MqttDemo/ioc`, named `MqttDemo`.

Build the library first, then the application using matching **Debug** or
**Release** configurations. Refresh/reopen the library project if an older
workspace import has stale source links. Each target has a project named
`MqttDemo`; use separate workspaces when keeping several target variants
imported.

Connect CN14 to a DHCP-enabled Ethernet LAN. The console is USART3 through
ST-LINK VCP at **1000000 baud, 8N1, no flow control**. Debug requires
semihosting enabled; Release can run without the debugger. Both configurations
use the existing `gcc_stm32h753xx.ld` linker script. Its `.eth_dma` section is
in AXI SRAM at `0x24000000`; Ethernet DMA cannot access DTCM.

Keep the SDK's `external/lwip` checkout beside IOsonata. The existing H753
library supplies the MAC/DMA driver and shared lwIP socket implementation.
The target configuration retains `STM32H753xx`, GNU C++23, no exceptions and
no RTTI.

`ETHERNET_PINS` selects the Ethernet interface. The board uses LAN8742A RMII with PHY address 0 and TXD1
on **PB13**, not PG14. Assign a distinct unicast `ETHERNET_MAC_ADDR` to every
board. `MQTT_DEMO_DHCP` defaults to `true`.
For a static address, set it to `false` and configure `MQTT_DEMO_IP_ADDR`,
`MQTT_DEMO_NETMASK`, `MQTT_DEMO_GATEWAY` and `MQTT_DEMO_DNS` for the attached LAN.
Internet endpoints also require working routing and DNS.

The board selects the existing `CryptoRngStm32Instance()` provider. Timer
DevNo 9 (TIM2, `IP_TIMER_DEVNO`) runs the shared IP service, as in the H753 web server;
the foreground protocol pump runs every 20 milliseconds.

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
python3 tests/net/run_net_clients.py --protocol mqtt --target stm32h753
```

The host checks use substitutes for hardware and do not replace an ARM
compile/link or a board run. New-project validation results are recorded in
the shared guide. Previous nRF9160 and H753 hardware results apply to their
original examples; they do not establish a hardware result for this new
project.
