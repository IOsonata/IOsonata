# ESP32-C5 MQTT over TLS 1.3 through Wi-Fi

The [C6 MqttTlsDemo](../../../ESP32C6/exemples/MqttTlsDemo/README.md) built for
the ESP32-C5: [exemples/net/mqtt_client.cpp](../../../../../../exemples/net/mqtt_client.cpp)
over the native TLS 1.3 client of IOsonata on the C5 Wi-Fi station, 2.4 GHz only. It is
the [MqttDemo](../MqttDemo/README.md) of this board with
`MQTT_DEMO_TLS_SERVER_NAME` set in [src/board.h](src/board.h). Broker,
certificate profile, UTC provisioning and checks are those of the C6 example.

Not yet run on a C5 board.

## Build and run

1. From the repository root run
   `python3 Installer/install_esp32_ble.py --target esp32c5`. Keep lwIP 2.2.0
   in `external/lwip` beside IOsonata.
2. Generate the broker credentials and the public CA header of this project:

   ```sh
   python3 Python/mqtt_cert_demo.py prepare \
     --output ../mqtt-cert-demo \
     --hostname iosonata.test \
     --header RISCV/Espressif/ESP32C/ESP32C5/exemples/MqttTlsDemo/src/net_demo_tls_trust_generated.h
   mosquitto -c ../mqtt-cert-demo/mosquitto.conf -v
   ```

   Set `MQTT_DEMO_HOST` in [src/board.h](src/board.h) to the LAN address of
   the computer.
3. Edit [src/wifi_config.h](src/wifi_config.h): country, test AP SSID and
   password (a 2.4 GHz access point). Keep real credentials out of commits.
4. Import `ESP32C5/lib/ioc` and this `ioc` directory into IOcomposer. Build
   the library first, then `MqttTlsDemo`, with matching Debug or Release
   configurations.
5. Connect a 3.3 V UART adapter: adapter RX to GPIO4, adapter TX to GPIO5, ground. Flash with
   the C5 Direct Boot procedure and reset, then give the UTC time with
   `python3 Python/mqtt_cert_demo.py console --port <serial device>`.

The TLS state and its buffers add about 43 KB of RAM to the MqttDemo image.
