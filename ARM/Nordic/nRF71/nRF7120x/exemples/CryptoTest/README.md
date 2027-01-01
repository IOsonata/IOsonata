# nRF7120 DK CryptoTest

[CryptoTest](ioc/) runs the [shared crypto test](../../../../../../exemples/crypto/crypto_engine_test.cpp).
The nRF71 application library selects the CRACEN Lite random generator,
CryptoMaster for AES and BA414EP for P-256 key generation, public key
calculation and ECDH. SHA, HMAC and ECDSA use the shared software routines.

## Board check

1. Import `nRF7120x/lib/ioc` and `nRF7120x/exemples/CryptoTest/ioc` into
   IOcomposer. Build the library first and the example second, both in
   Release. Both projects select `NRF7120E_XXAA` and `NRF_APPLICATION`.
   For the nRF7120, select `NRF7120_XXAA` in both projects.
2. Open the first DK virtual COM port at 1000000 baud, 8N1, without flow
   control. [board.h](src/board.h) selects UARTE20 on P1.00 (TX) and
   P1.01 (RX). Debug also sends the test output to this port.
3. Flash CryptoTest and reset the board. Check for `Crypto engine test`,
   successful initialization, a 1000000 Hz benchmark timer and a passing
   self-test. Allow the AES and P-256 comparisons and benchmarks to finish.
4. Check the final line for `0 failed, 0 skipped`. Save the console log
   with the part number and build configuration. The RNG checks exercise
   the API and cannot establish entropy quality.

## Register checks

After building Debug and Release, run
`python3 tests/nordic/run_nrf71_crypto.py` from the repository root with
Unicorn 2 and pyelftools installed. The test boots each image and calls its
linked Crypto object. It checks initialization, RNG cleanup and recovery,
AES DMA descriptors, aligned P-256 transfers and key cleanup. The model
supplies FIFO words and accelerator results. Run the board check to verify
the real peripherals and measure performance.
