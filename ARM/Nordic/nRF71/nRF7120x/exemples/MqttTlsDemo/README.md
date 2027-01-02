# nRF7120 DK MQTT over TLS

Follow the [station setup and WICR and KMU notes](../WifiStationDemo/README.md).
Set the country and WPA2-Personal credentials in this project's
[wifi_config.h](src/wifi_config.h) locally.

1. From the IOsonata root prepare a local Mosquitto broker and the public
   trust header for the DK.

   ```sh
   python3 Python/mqtt_cert_demo.py prepare --output ../mqtt-cert-demo \
       --hostname iosonata.test \
       --header ARM/Nordic/nRF71/nRF7120x/exemples/MqttTlsDemo/src/net_demo_tls_trust_generated.h
   ```

2. Set `MQTT_DEMO_HOST` in [board.h](src/board.h) to the broker's LAN
   address. The default is `10.5.5.51` on TCP port 8883. Keep
   `MQTT_DEMO_TLS_SERVER_NAME` equal to the certificate name `iosonata.test`.
   Keep the private keys on the broker host.
3. Build the [library](../../lib/ioc/), then clean and rebuild
   [MqttTlsDemo](ioc/) in the same configuration. Without the public CA
   header the application reports the missing certificate before starting
   the network.
4. Start the broker and follow the
   [TLS instructions](../../../../../../docs/network-protocol-examples.md#mqtt-over-shared-native-tls-certificates).
   Use the first DK virtual COM port at 1000000 baud, 8N1. Supply the
   current UTC time with `time <Unix seconds>` when prompted.
5. Check the TLS handshake, MQTT connection, subscription and echoed
   messages. Live broker checks on the DK are pending.

## Register test

Install the [test dependencies](../WifiStationDemo/README.md#register-tests).
With no CA header, the station application tests check that MqttTlsDemo
reports the missing certificate and leaves Wi-Fi off.

For the TLS exchange, generate the test certificates and public header
in step 1. Keep the default broker address `10.5.5.51` and name
`iosonata.test`. Leave the SSID and password empty. Rebuild the library
and MqttTlsDemo in Debug and Release, then run from the IOsonata root.

```sh
python3 tests/nordic/run_nrf71_wifi_apps.py --part nrf7120e --tls-dir ../mqtt-cert-demo
```

Use `--part nrf7120` for the nRF7120 builds. The test uses `server.pem`
and `server.key` with an in-memory OpenSSL server. It needs no DK or
running broker. It enters `time 0` through UARTE20 and checks that the
client rejects it and waits for a valid UTC time before connecting. It
then supplies the current time and checks the TLS 1.3 handshake, MQTT
subscription, QoS 1 echo and final PUBACK.

After a simulated loss of link and a change of IPv4 address, the client
uses the time it has kept since the first UTC command. The test checks
a new TLS handshake, subscription to the same topic and the second QoS 1
echo and PUBACK.
