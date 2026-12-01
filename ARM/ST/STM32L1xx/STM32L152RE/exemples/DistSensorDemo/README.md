# NUCLEO-L152RE with X-NUCLEO-53L0A1

Plug the shield onto the Nucleo Arduino headers. Leave the two satellite
connectors empty. The demo polls the center VL53L0X at its power-up address
0x29 on I2C1, with SDA on PB9 (D14) and SCL on PB8 (D15).

In IOcomposer, import the STM32L152RE library and this example from their
respective `ioc` directories. Build both in Release and flash
`ioc/Release/DistSensorDemo.hex` with ST-LINK. Open the ST-LINK virtual COM
port at 1000000 baud, 8N1, and press reset. The demo prints the sensor address,
then the distance in millimetres, signal rate and ambient rate five times per
second. Move a target in front of the center sensor to check the reading.
Debug uses semihosting.
