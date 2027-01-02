# nRF7120 DK MQTT client

Follow the [station setup and WICR and KMU notes](../WifiStationDemo/README.md).
Set the country and WPA2-Personal credentials in this project's
[wifi_config.h](src/wifi_config.h) locally. Build [MqttDemo](ioc/) and
the [library](../../lib/ioc/) with matching part and configuration.

Open the first DK virtual COM port at 1000000 baud, 8N1. Check DHCP,
the broker connection, subscription, QoS 1 publish and received message.
[board.h](src/board.h) selects `broker.emqx.io` on TCP port 1883 and
a 10 second interval. Use only public test data with this broker.
For a private broker with server authentication see
[MqttTlsDemo](../MqttTlsDemo/README.md).

See the [protocol examples](../../../../../../docs/network-protocol-examples.md)
for the topics and console commands. Live broker checks on the DK are pending.
