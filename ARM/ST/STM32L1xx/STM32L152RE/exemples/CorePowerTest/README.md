# NUCLEO-L152RE CorePowerTest

Build the STM32L152RE library and this Eclipse managed project in Release.
Capture the ST-LINK virtual COM port at 1,000,000 baud, 8N1. The test's
`Entering Standby` prompt enters STM32 Stop mode and resumes in the same
boot. `Entering System OFF` enters STM32 Standby and starts a new boot on wake.

| Release configuration | Wake input | Hardware result |
| --- | --- | --- |
| Default | B1 USER on PC13, falling edge | Three Stop wakes, 19 checks, zero failures. This configuration skips System OFF. |
| C++ preprocessor symbol `NUCLEO_L152RE_WAKE_PA0` | Normally open button from PA0 (Arduino A0) to 3.3 V, rising edge with pull-down | 12 Stop wakes and four System OFF wakes. The four completed runs passed 19, 20, 20 and 20 checks with zero failures. |

Press and release the selected button at each Stop prompt. For the PA0
configuration, press it again at the System OFF prompt and capture the next
boot. Reset reason `0x100` identifies wake by pin. The
`System OFF reset-on-wake` check also requires the marker written to backup
register 1 before System OFF. The fourth wake boot passed this check before
the capture ended at its first Stop prompt.

Stop preserves static and stack RAM. Resumable timer wake and System OFF
SRAM retention are unsupported on this port.
[Board measurements](../../../../../../docs/architecture/core-clock-power-validation.md#nucleo-l152re-hardware-results)
