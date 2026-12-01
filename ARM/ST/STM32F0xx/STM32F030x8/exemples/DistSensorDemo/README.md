# STM32F0308-DISCO with X-NUCLEO-53L0A1

Connect the shield with jumpers and leave its two satellite connectors empty.
The demo polls the center VL53L0X at its power-up address 0x29 on I2C1.

| STM32F0308-DISCO | Shield |
| --- | --- |
| 3V | +3V3 (CN6 pin 4) |
| GND | GND (CN6 pin 6) |
| PB7, I2C1 SDA | D14 / SDA (CN5 pin 9) |
| PB6, I2C1 SCL | D15 / SCL (CN5 pin 10) |

Connect PA9 (USART1 TX) to the RX input of a 3.3 V USB-UART adapter and
connect its ground to board ground. Power the Discovery through ST-LINK USB.

In IOcomposer, import the STM32F030x8 library and this example from their
respective `ioc` directories. Build both in Release and flash
`ioc/Release/DistSensorDemo.hex` with ST-LINK over SWD. Open the adapter port
at 1000000 baud, 8N1, and press reset. Move a target in front of the center
sensor. The demo prints distance in millimetres, signal rate and ambient rate
five times per second. Debug uses semihosting.
