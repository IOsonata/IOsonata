# CoapDemo: LPCXpresso54628

The CoAP client example, [exemples/net/coap_client.cpp](../../../../../../exemples/net/coap_client.cpp),
on the Ethernet of the LPCXpresso54628. The same source runs on the Wi-Fi station
and on LTE; see the [MQTT and CoAP example guide](../../../../../../docs/network-protocol-examples.md#coap-check).

Import `ioc` together with `../../lib/ioc` in IOcomposer. Build the IOsonata_LPC54628
library and the application in matching configurations. The SDK needs lwIP in
`external/lwip` beside IOsonata; built with lwIP 2.2.0.

`src/board.h` sets the RMII pins of the NXP SDK enet examples, the LAN8720A at MDIO
address 0 and a locally administered MAC address; set a distinct address for each
board on the same network. Virtual timer 0 (CTIMER3, `IP_TIMER_DEVNO`) runs the IP
service and the 20 ms pump. Tokens and message IDs come from the ROM RNG through
`Crypto`. `COAP_DEMO_DHCP` defaults to `true`; for a static address set it to
`false` and set `COAP_DEMO_IP_ADDR`, `COAP_DEMO_NETMASK`, `COAP_DEMO_GATEWAY` and
`COAP_DEMO_DNS`.

Connect the RJ45 jack of the board to a LAN with a DHCP server and Internet access.
The console is Flexcomm 0 on the LPC-Link2 VCOM at 1000000 baud, 8N1. The default is
the public read-only GET of `californium.eclipseprojects.io:5683/test`. Set `COAP_DEMO_PUBLIC_TEST` to `0`
and `COAP_DEMO_HOST` to a computer running `Python/coap_server.py` for the eight
helper steps. Expected console output: `Ethernet started, waiting for IPv4`,
`Ethernet IPv4 <address>`, then `CoAP public GET checked 1 code=2.05 ...` and
`CoAP public GET smoke test verified`.

Status: Debug and Release build and link (`tests/lpc/peripheral_link.py`), and the
host checks of `tests/net/run_net_clients.py` pass with this board header. No
hardware result yet.
