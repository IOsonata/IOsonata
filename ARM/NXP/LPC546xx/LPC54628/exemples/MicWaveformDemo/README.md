# LPCXpresso54628 microphone waveform

Build the LPC54628 library and this project's `ioc` directory in the same
IOcomposer configuration. Flash the image and watch the onboard TFT. The
graph runs without an external microphone or a serial terminal.

Compare a quiet room with speech or a clap near the microphone. The graph
sweeps from left to right and wraps at the right edge. Each column shows the
minimum and maximum of 16 consecutive signed PCM samples. The center line
is zero. Green shows samples within the displayed range of +/-4096 counts.
Red means a sample exceeded that display range. The microphone delivers
16-bit PCM, so red can appear before the microphone itself saturates.

The demo uses the PDM1 clock on P1_2 and data on P1_3 with the same settings
as PdmMicLevel. The microphone interrupt fills the sample FIFO. The main loop
reads each 128-sample block and draws eight columns into the SDRAM framebuffer.
If the FIFO overruns, the display reports it and capture stops.
