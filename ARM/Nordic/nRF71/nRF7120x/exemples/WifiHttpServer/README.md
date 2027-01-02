# nRF7120 DK Wi-Fi HTTP server

Follow the [station setup and WICR and KMU notes](../WifiStationDemo/README.md).
Set the country and WPA2-Personal credentials in this project's
[wifi_config.h](src/wifi_config.h) locally. Build [WifiHttpServer](ioc/)
and the [library](../../lib/ioc/) with matching part and configuration.

Use the first DK virtual COM port at 1000000 baud, 8N1. After DHCP, open
the printed address in a browser on the same LAN. HTTP uses TCP port 80.
The page displays the station status and toggles DK LED1 on P4.08.
To test from a shell, replace `ADDRESS` with the DK IPv4 address.

```sh
curl http://ADDRESS/status
curl 'http://ADDRESS/hello?name=IOsonata'
curl -X POST http://ADDRESS/led
```

The second request returns `Hello IOsonata`. Repeat the POST to restore
the LED. After a loss of link, use the address printed when DHCP completes
again. The LED and LAN checks on the DK are pending.

## Register test

The [application test](../WifiStationDemo/README.md#register-tests) checks
the page and the address and link rate in `/status`. A GET on `/led` must
return 405 and leave P4.08 unchanged. A POST must return 204 and toggle
only bit 8 of the port output register.

The test delays transmit completions and checks six ICMP replies. It then
drops the link with three transmissions pending and two HTTP requests
incomplete. After the station obtains a new address it checks ping,
`/status` and a second POST to restore the output.
