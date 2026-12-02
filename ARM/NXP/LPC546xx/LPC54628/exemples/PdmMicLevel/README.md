# LPCXpresso54628 digital microphone

Import this directory's `ioc` project and the LPC54628 library project in
`../../lib/ioc` into IOcomposer. Build both in the same configuration.
The console uses LPC-Link2 VCOM at 1000000 baud, 8N1.

The onboard SPH0641LM4H microphone uses PDM1. P1_2 supplies the clock and
P1_3 receives microphone data, both on function 5. The demo uses the
rising edge and requests an 800 kHz clock. The 2FS decimator with OSR 25
produces 16000 signed 16-bit PCM samples per second. Each output line gives
the largest absolute sample from a 4096-sample window. Speak near the
microphone opening and compare the peak with a quiet interval.

The LPC54628 driver supports mono PDM1, either sample edge and fixed gain.
It reads the hardware FIFO in groups of eight samples. In interrupt mode
the callback reports completed blocks and overruns. In polling mode call
PdmGetSamples frequently enough to service the 16-entry hardware FIFO.
Use one consumer. Its sample block stays valid until the next call to
PdmGetSamples or until capture stops. A full software FIFO or hardware
overrun stops capture. PdmStart starts a fresh capture after an overrun.
