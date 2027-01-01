# nRF7120 DK SAADC

[AdcDemo](ioc/) builds the [shared ADC example](../../../../../../exemples/converters/adc_demo.cpp)
with the [nRF71 driver](../../../src/adc_nrf71_saadc.cpp) and this
[board configuration](src/board.h). It samples two single-ended inputs once
per second at 12 bits with 4x oversampling, a gain of 1/2 and the internal
1.024 V reference.

| Input | Pin | Scan channel |
|---|---|---|
| AIN3 | P0.03 | 0 |
| AIN4 | P0.04 | 1 |

## Board check

1. Import `nRF7120x/lib/ioc` and `nRF7120x/exemples/AdcDemo/ioc` into
   IOcomposer. Build the library and application in Release.
2. Connect each input to a known voltage within the board's analog input
   limits and use a common ground. Floating inputs give unpredictable results.
3. Open the first virtual COM port at 1000000 baud, 8N1. Flash AdcDemo.
   Check the readings for inputs 3 and 4 against a meter, then swap the
   inputs and check that the readings follow them. Debug uses semihosting.

## Using AdcnRF71

- `Init` calibrates the offset. Call `Calibrate` again with conversions
  stopped. `Disable` disconnects the inputs. `Enable` restores the channels.
  `PowerOff` releases the SAADC for another instance.
- Channel numbers are 0 through 7. `PinNo` selects an analog input.
  AIN0 through AIN4 use P0.00 through P0.04, AIN5 through AIN7 use P0.06
  through P0.08 and AIN8 through AIN13 use P4.00 through P4.05.
  Use `ADC_PIN_CONN_NONE`. The SAADC has no programmable input pull resistors.
- Select the internal reference or specify the actual external reference
  voltage. The SAADC has no VDD/4 reference. See the
  [driver header](../../../include/adc_nrf71_saadc.h) for gain codes.
  Differential readings are signed. The AVSS/VBAT pair reports the voltage
  at the internal divider with negative polarity.
- In single mode, `StartConversion` takes one sample per open channel.
  Polling `Read` waits for the scan. `UpdateData` checks completion without
  waiting for a sample. Results are returned in ascending channel order.
- In continuous mode, a nonzero `Rate` in mHz selects the 16 MHz sampling
  timer for one channel. `Rate()` reports the configured rate. A timed
  scan or burst longer than the timer permits is refused. With rate zero,
  SAMPLE tasks run successive rounds without the timer. No PEI route is needed.
- `BlockRounds` can supply word-aligned RAM for two alternating DMA buffers.
  The size argument is in bytes. `BlockRounds()` reports the number of whole
  rounds in each active block. Polling services a block on `Read` or
  `UpdateData`. Interrupt mode sends `DEV_EVT_DATA_RDY` per complete block
  and supports high and low voltage limits. Use a per-channel FIFO to
  retain every sample in a block. Without one, only the newest sample is kept.
  Allow for time between blocks while software rearms EasyDMA.

## Register tests

Build Debug and Release, then run `python3 tests/nordic/run_nrf71_adc.py`
from the repository root with Unicorn 2 and pyelftools. The test executes
the linked Cortex-M33 firmware with simulated DMA samples and events.
It checks calibration, channel selection, scaling, interrupts, FIFO order,
buffer changes, timeouts and recovery. Analog accuracy and sustained sample
rates require hardware measurements.
