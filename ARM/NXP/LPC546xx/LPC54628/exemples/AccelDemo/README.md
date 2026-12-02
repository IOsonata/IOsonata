# LPCXpresso54628 accelerometer

Import this directory's `ioc` project and the LPC54628 library project in
`../../lib/ioc` into IOcomposer. Build both in the same configuration.
The console uses LPC-Link2 VCOM at 1000000 baud, 8N1.

The onboard MMA8652FC uses Flexcomm 2 at 100 kHz on P3_23 (SDA) and P3_24
(SCL). The project reads WHO_AM_I at address 0x1D, selects +/-2 g and
50 Hz continuous sampling, then prints XYZ in milligravity every 200 ms.
Rest the board flat and turn it over. The axis normal to the board should
read about 1000 mg in magnitude and reverse sign.

The driver accepts a synchronous I2C DeviceIntrf. It supports polled XYZ,
three ranges (+/-2, 4 and 8 g), and all eight output data rates. The driver
reads all six axis bytes in one transfer. UpdateData returns false when a
new sample is unavailable or the transfer is short.
