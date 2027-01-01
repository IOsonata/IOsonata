# nRF7120 DK PDM microphone

[PdmMicLevel](ioc/) runs the [shared microphone level example](../../../../../../exemples/audio/pdm_mic_level.cpp).
It prints the largest absolute PCM sample in each group of 32 blocks.

## Board check

1. Connect an external PDM microphone compatible with the DK I/O voltage.
   Connect its clock input to P1.04 and its data output to P1.05. Connect
   ground and power according to the microphone data sheet. Select the
   channel that supplies valid data on the falling clock edge. Change
   `PDM_SAMPLE_EDGE` in [board.h](src/board.h) if needed.
2. Import `nRF7120x/lib/ioc` and `nRF7120x/exemples/PdmMicLevel/ioc` into
   IOcomposer. Build both in Release and flash PdmMicLevel.
3. Open the first virtual COM port at 1000000 baud, 8N1. UARTE20 uses
   P1.00 for TX and P1.01 for RX. Check for
   `PDM microphone, clock 1000000 Hz` and a 1 MHz clock on P1.04.
4. Compare the `PCM peak` readings in quiet surroundings and while speaking
   near the microphone. With 128 mono samples per block, a new peak should
   appear about every 262 ms. `PDM capture overrun` means the reader fell
   behind or the next DMA block was not queued in time.

## Using both microphones

The [nRF71 driver](../../../src/pdm_nrf71.cpp) implements
[coredev/pdm.h](../../../../../../include/coredev/pdm.h). `PdmInit` assigns
the first free peripheral in order, PDM20 then PDM21. Use one `PdmDev_t`,
a separate clock and data pair, and a separate FIFO for each. The driver
accepts P1 and P3 pins. Configure the clock as an output and data as an
input. Two microphones sharing one clock and data wire use stereo mode
on a single peripheral.

- `PdmInit` enables the device. `PdmStart` begins capture. `PdmStop` discards
  pending samples. `PdmSetMode` stops capture before changing channels.
- `PdmDisable` releases the HF clock request and preserves the configuration
  for `PdmEnable`. `PdmPowerOff` also releases the peripheral, pins and FIFO.
- `Freq` requests the microphone clock in Hz. Zero selects 1 MHz. The driver
  selects the closest divider of the 32 MHz peripheral clock and returns
  the resulting clock in `CfgData.Freq`. The PCM rate per channel is that
  clock divided by 64. The example uses 15625 samples per second.
- `SmplMode` selects the left sample edge. Mono right uses the opposite edge.
  Stereo stores interleaved left and right samples. Gain settings use Nordic
  register values from 0 to 80 in half dB steps. 40 is unity gain.
- Use word-aligned RAM and a block size divisible by four, up to 32764 bytes.
  Allow at least three blocks with `CFIFO_TOTAL_MEMSIZE`. Two blocks serve
  EasyDMA. The example uses eight blocks of 256 bytes each.
- `PdmGetSamples` returns a completed block or NULL. It holds the block until
  the next call or a stop. `NbSamples` counts signed 16-bit values across
  both channels. Use one reader per device.
- With interrupts enabled, `DEVINTRF_EVT_RX_DATA` signals a completed block.
  Keep callbacks short. In polling mode, call `PdmGetSamples` after starting
  and frequently enough to service each STARTED and END event.
- FIFO exhaustion or a missed first buffer raises `DEVINTRF_EVT_RX_FIFO_FULL`.
  A DMA bus error or an unexpected stop raises `DEVINTRF_EVT_STATECHG`.
  Capture stops on either error. Call `PdmStart` to restart.
  The nRF52 PDM PEI functions return false on nRF71.

## Register tests

Build Debug and Release, then run `python3 tests/nordic/run_nrf71_pdm.py`
from the repository root with Unicorn 2 and pyelftools. The test supplies
PCM samples to the linked firmware, checks the peak readings before UART
transmission and exercises both interrupt vectors, polling, FIFO wrap and
recovery. The checked-in projects use `NRF7120E_XXAA`. For nRF7120, use
`NRF7120_XXAA` in both projects. The electrical signals and real-time
capture still require the board check above.
