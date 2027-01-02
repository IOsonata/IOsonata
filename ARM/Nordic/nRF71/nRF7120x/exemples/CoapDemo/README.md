# nRF7120 DK CoAP client

Follow the [station setup and WICR and KMU notes](../WifiStationDemo/README.md).
Set the country and WPA2-Personal credentials in this project's
[wifi_config.h](src/wifi_config.h) locally. Build [CoapDemo](ioc/) and
the [library](../../lib/ioc/) with matching part and configuration.

Open the first DK virtual COM port at 1000000 baud, 8N1. After DHCP,
check the GET request and response. [board.h](src/board.h) selects the
public test resource `coap://californium.eclipseprojects.io:5683/test`
and a 10 second interval. Set the host, port and resource there to use
a local server.

See the [protocol examples](../../../../../../docs/network-protocol-examples.md)
for the console commands. Live server checks on the DK are pending.
