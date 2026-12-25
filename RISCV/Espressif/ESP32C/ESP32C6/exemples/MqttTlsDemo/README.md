# ESP32-C6 MQTT over TLS 1.3 through Wi-Fi

This managed IOcomposer project runs the MQTT client example
`exemples/net/mqtt_client.cpp` over the native TLS 1.3 client of IOsonata and
a TCP socket of the Wi-Fi station. It is the
[MqttDemo](../MqttDemo/README.md) of this board with
`MQTT_DEMO_TLS_SERVER_NAME` set in [src/board.h](src/board.h), and the same
source and TLS profile as the
[NUCLEO-H753ZI MqttTlsDemo](../../../../../../ARM/ST/STM32H7xx/STM32H753/exemples/MqttTlsDemo/README.md)
on Ethernet. MQTT starts only after the handshake has authenticated the server.

The profile uses P-256 ECDHE, ECDSA/SHA-256 certificates and
`TLS_AES_128_GCM_SHA256`. It checks the configured CA chain, the certificate
validity dates and the DNS subjectAltName. RSA chains, client certificates and
TLS 1.2 are not implemented, so the example connects to a local broker with
the P-256 credentials that the helper generates, not to a public broker.

Not yet run on a board.

## Prepare the local broker and the trust anchor

Use a computer with OpenSSL and Mosquitto on the subnet of the board. From the
repository root:

```sh
python3 Python/mqtt_cert_demo.py prepare \
  --output ../mqtt-cert-demo \
  --hostname iosonata.test \
  --header RISCV/Espressif/ESP32C/ESP32C6/exemples/MqttTlsDemo/src/net_demo_tls_trust_generated.h
mosquitto -c ../mqtt-cert-demo/mosquitto.conf -v
```

The helper writes the private CA and server keys to the output directory and
only the public CA to `src/net_demo_tls_trust_generated.h`, which Git ignores.
Without that header the example reports the missing TLS configuration and does
not connect. Set `MQTT_DEMO_HOST` in [src/board.h](src/board.h) to the LAN
address of the computer; `MQTT_DEMO_TLS_SERVER_NAME` must match `--hostname`.
Allow TCP port 8883 through the firewall of the computer; see the
[guide](../../../../../../docs/network-protocol-examples.md#mqtt-over-shared-native-tls-certificates)
for the details of the listener.

## Build and run

1. From the repository root, run `python3 Installer/install_esp32_ble.py`.
   Keep lwIP 2.2.0 in `external/lwip` beside IOsonata.
2. Edit [src/wifi_config.h](src/wifi_config.h): country, test AP SSID and
   password, WPA2-Personal/CCMP. Keep real credentials out of commits.
3. Import `ESP32C6/lib/ioc` and this `ioc` directory into IOcomposer. Build the
   library first, then `MqttTlsDemo`, with matching Debug or Release
   configurations. Clean and rebuild the application after generating the
   header.
4. Connect a 3.3 V UART adapter to GPIO16 TX, GPIO17 RX and common ground,
   program using the normal C6 Direct Boot procedure and reset.
5. The certificate check needs the UTC time, given on the console at each
   boot. The helper sends the time of the computer and shows the console at
   1000000 baud:

   ```sh
   python3 Python/mqtt_cert_demo.py console --port /dev/cu.usbserial-YOUR_ADAPTER
   ```

A successful session prints:

```text
MQTT QoS 1 echo through Wi-Fi
Native TLS waiting for UTC: time <Unix seconds>
Wi-Fi started, waiting for IPv4
Waiting for the network
TLS UTC set from console
Wi-Fi IPv4 ...
MQTT connecting: 10.5.5.51:8883
MQTT peer 10.5.5.51:8883, TLS 1.3, CA/hostname/time verified, client iosnet...
MQTT subscribed: iosonata/demo/.../echo QoS=1
MQTT QoS 1 echo checked 1, failures=0
```

No connection opens before the time is set. The client ID, the TLS key share
and the TLS random values come from the radio RNG
(`CryptoRngEsp32RadioInstance()`), which gives random bytes once Wi-Fi runs;
the handshake starts after the station has its address.

The TLS state and its 8 KB handshake and 12 KB transcript buffers add about
43 KB of RAM to the MqttDemo image. Timers, recovery and the Wi-Fi profile are
those of [MqttDemo](../MqttDemo/README.md).

## Board checks

- Repeated echoes, then stop and restart the broker: a new TLS session and
  subscription follow without a board reset.
- Switch the access point off and on: `Network down`, then a new address, TLS
  session and subscription.
- A different CA, a wrong `MQTT_DEMO_TLS_SERVER_NAME` or a time outside the
  certificate validity must fail before MQTT subscribes; `Native TLS ended`
  gives `error` and `certificate_error`.

## Host checks

```sh
python3 tests/net/run_native_tls_demo.py
python3 tests/esp32/check_wifi_station.py --output /tmp/c6-wifi-check
```

The first checks the project links, the board header with and without a
generated CA and the MQTT application over a substitute TLS layer. The second
also links this image from the managed project sources.
