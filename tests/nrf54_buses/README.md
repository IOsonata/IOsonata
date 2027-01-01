# nRF54L and nRF71 I2C and SPI checks

The nRF54L15, nRF54LM20A, nRF54LM20B and nRF7120x library projects use the
same Nordic drivers and the existing C and C++ interfaces.

## Supported modes

- I2C master with EasyDMA, polled or interrupt driven (`bIntEn`), 7-bit
  addresses, including register reads with a repeated start.
- I2C slave with EasyDMA and interrupts, up to two addresses. Supply buffers
  through the existing read/write request callbacks.
- SPI master with EasyDMA, polled or interrupt driven (`bIntEn`), 8-bit words,
  software chip select and the existing clock-polarity, phase and bit-order
  settings.
- SPI slave with EasyDMA and interrupts. Supply buffers when the callback
  reports `DEVINTRF_EVT_STATECHG`. Completion reports the received byte count.

The [master interrupt tests](../nordic_master_irq/README.md) cover nRF54L15,
nRF54LM20A, nRF7120 and nRF7120E. Both master modes return the number of
bytes transferred.

EasyDMA is required by these peripherals, including when `bDmaEn` is false.
DMA buffers must remain in accessible RAM for the duration of the operation.
Slave buffers are limited to 65535 bytes. Masters divide longer buffers into
DMA blocks. Each I2C receive block finishes with STOP, so a read longer than
65535 bytes spans multiple I2C transactions.

## Clock rates

Masters select the closest supported rate. Slaves use the external clock.
I2C supports 100, 250 and 400 kbit/s on both families. The nRF54L also
supports 1000 kbit/s. SPI uses even divisors.

| SPI master | Source | Divisors used | Maximum SCK |
|---|---:|---:|---:|
| nRF54L SPIM00 | 128 MHz | 4 to 126 | 32 MHz |
| nRF71 SPIM00 and SPIM01 | 256 MHz | 8 to 126 | 32 MHz |
| SPIM20 through SPIM24 and SPIM30, where present | 16 MHz | 2 to 126 | 8 MHz |

The nRF71 driver limits SPIM00 and SPIM01 to the 32 MHz maximum used in
[Nordic's nRF7120 device tree](https://github.com/nrfconnect/sdk-zephyr/blob/main/dts/vendor/nordic/nrf7120_7120e.dtsi).
The MDK permits smaller divisors. Higher rates have not been validated.

Device numbering and MCU-specific instances are listed in
[MCU support](../../docs/supported-targets.md). Do not share an active serial
instance between UART, I2C and SPI.

## Automated checks

Install Python packages `unicorn` and `pyelftools`, and provide an Arm GNU C++
compiler and a Nordic MDK with the nRF54L and nRF71 application headers.

```sh
python tests/nrf54_buses/build.py --mdk /path/to/nrfx/bsp/stable/mdk
```

Use `--cxx /path/to/arm-none-eabi-g++` or `--cmsis /path/to/CMSIS/Core/Include`
when they are outside the normal locations.

The script compiles both drivers for L15, LM20A/B, nRF7120, nRF7120E,
nRF52832/840, both nRF5340 cores, nRF9160 and nRF9120. It also links and runs
the drivers and generic interfaces for nRF54L and nRF71 under an Arm emulator.
The register model stubs pin configuration and supplies no physical signals.

The tests check instance addresses, unavailable I2C slots, rate selection,
slave callbacks through the shared interrupt handlers, slave buffer limits,
DMA blocks across the 65535-byte boundary and repeated starts. They check
that slave setup leaves the master rate register alone. On nRF71 they also
check the interrupt numbers and the SPIM anomaly 55 register before START,
after completion and after timeout. A separate case checks that the driver
leaves the register untouched when the MDK reports an unaffected part.

After building the three nRF7120E bus examples in Debug and Release, run
the linked images from the repository root.

```sh
python3 tests/nordic/run_nrf71_buses.py
```

The test starts each image at reset and checks all eight serial vectors,
the UART configuration and the bus pin selections. I2CScan probes all 112
addresses with zero and four simulated devices. The test captures console
output before UART transmission. The loopback applications stop after
initializing the master and slave.

## nRF7120 DK wiring and checks

Build the [nRF7120x library](../../ARM/Nordic/nRF71/nRF7120x/lib/ioc/) and
the selected [example](../../ARM/Nordic/nRF71/nRF7120x/exemples/) in the
same configuration. Debug and Release both print on UARTE20, device 1,
at 1000000 baud, 8N1 (TX P1.00, RX P1.01). The examples use SERIAL22
(device 3) as master and SERIAL23 (device 5) as slave.

| Example | Signal | Master | Slave |
|---|---|---|---|
| I2CMasterSlave | SDA | P1.04 | P1.12 |
| I2CMasterSlave | SCL | P1.05 | P1.13 |
| SPIMasterSlave | SCK | P1.04 | P1.12 |
| SPIMasterSlave | MISO | P1.05 | P1.13 |
| SPIMasterSlave | MOSI | P1.06 | P1.14 |
| SPIMasterSlave | CS | P1.07 | P1.15 |

These pin assignments are the defaults in each example's `board.h`.
Confirm access to the pins on the board revision before wiring. Run one
example at a time.

- For I2CMasterSlave, connect the SDA pair and the SCL pair. Provide pull-ups
  to the board's I/O supply for both lines. Check all six combinations of
  100, 250 and 400 kbit/s with polling and interrupt masters.
- For SPIMasterSlave, connect all four pairs. Check both master modes at
  1 MHz with SPI modes 0 through 3. Both loopback tests use an interrupt
  slave with EasyDMA.
- For I2CScan, remove the loopback leads and connect a known device to
  P1.04 (SDA) and P1.05 (SCL). Verify its address at 100 kbit/s, then
  repeat with the device disconnected. The scanner reads one byte at each
  address from 0x08 through 0x77. This can advance a device's read pointer
  and will miss devices that only accept writes.

The nRF7120E library and the three applications built in Debug and Release
with Arm GNU 15.2.1. The linked images reached `main` on the register model.
Physical loopback, signal timing and the pin assignments await DK tests.

## Hardware checks still needed

Use the existing `exemples/i2c/i2c_master_slave.cpp` and
`exemples/spi/spi_master_slave.cpp`. Run the master with polling DMA, then
with interrupt DMA, and the slave with interrupt DMA. Keep wiring and device
selection in `board.h`, using pins permitted for each selected peripheral.
Avoid the UART instance used for test output.

Run I2C register write/read and repeated-start reads at each rate. Check SPI
TX and RX at slow and fast rates, then check the application's required clock
modes and bit order. Exercise an ordinary SPI instance, SPI00, nRF71 SPI01
and the additional LM20 instances where pins are available. Record the MCU,
board, wiring, firmware commit, returned rates and observed results.
