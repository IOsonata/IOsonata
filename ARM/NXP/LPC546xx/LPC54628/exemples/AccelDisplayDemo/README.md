# LPCXpresso54628 accelerometer display

Import `ioc` and the LPC54628 library at `../../lib/ioc` into IOcomposer.
Build both with the same configuration. Debug and Release use the LPC-Link2
virtual serial port at 1000000 baud, 8N1 for startup messages.

The TFT displays three signed acceleration readings in mg. Tilt the board to
move the bars. Positive readings extend right of the white zero tick and
negative readings extend left. A full bar represents 1000 mg. The numbers
continue through the accelerometer's +/-2 g range. With the board resting
flat, the axis perpendicular to the board should show about 1000 mg in
magnitude. Turning it over should reverse that reading.

The example uses the LCD timing and SDRAM pin map from LcdDemo and polls the
MMA8652FC on Flexcomm 2 at address 0x1D. A missing sensor produces an error
on the TFT and the console. An SDRAM or LCD initialization error goes to the
console. The separate LcdDemo project exercises the panel and touch controller
independently of the accelerometer.
