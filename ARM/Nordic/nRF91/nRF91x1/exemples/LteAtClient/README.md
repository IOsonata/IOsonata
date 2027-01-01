# LteAtClient

A UART terminal for nRF91 modem commands and unsolicited notifications. The
application source is `ARM/Nordic/exemples/lte/lte_at_client.cpp`; all UART,
timer and optional PMIC initialization is visible there. Board selection and
PMIC configuration are in this project's `src/board.h`.

## Build and connect

1. Import the existing IOcomposer managed projects:
   - `ARM/Nordic/nRF91/nRF91x1/lib/ioc`
   - `ARM/Nordic/nRF91/nRF91x1/exemples/LteAtClient/ioc`
2. Add `BOARD=WILDTHING51` to the example's C and C++ preprocessor symbols for
   the configuration being built. Without it, the example uses the
   nRF9151/nRF9161 DK console pins. `BOARD=THINGY91X` selects the Thingy
   console and PMIC; the older `THINGY91X` symbol is also accepted.
3. Rebuild both the library and example, matching Debug with Debug or Release
   with Release. The project keeps the existing `NRF9120_XXAA`, nRF91x1 linker
   script and cellular modem archive selection used by LteModemInfo.
4. On WildThing51, rebuild the nRF52840 library and UartUsbBridge with matching
   Debug/Release configurations. Select `BOARD=WILDTHING51` in UartUsbBridge
   and flash it on the nRF52840.
   Open its USB CDC terminal at **115200 baud, 8-N-1, no flow control**, and
   enable local echo. The DK default is 1000000 baud; Thingy:91 X is 115200.
5. Flash the nRF9151 and reset it. With the default WildThing51 configuration,
   `PMIC ready; input-current limit 500 mA` appears before `Ready`.

The nRF91 and nRF52840 UART driver selections now complete RX DMA one byte at
a time. The previous four-byte block could hold a command such as `AT` plus
CR, or the tail of a reply, until more bytes arrived. Both processors' libraries
must be rebuilt to include this correction. The receive storage remains
unchanged; RX completion interrupts occur more often on these targets.

## Optional PMIC setup

`board.h` selects the same USB-only configuration as LteModemInfo:

| Setting | WildThing51 default | Meaning |
| --- | --- | --- |
| `PMIC_ENABLE` | `1` | Set to `0` to omit PMIC initialization. |
| `PMIC_INPUT_CURRENT_MA` | `500` | Input-current limit; `0` preserves the current limit. |
| `PMIC_DEV` | `PmnPM1300` | Driver used by this example. Undefined on boards without PMIC setup. |
| `PMIC_CFG` | USB-only | Keeps regulator voltages and disables charging. |

The I2C interface, PMIC and configured input limit must initialize successfully
before `nRF91ModemInit()` runs. On failure, the example prints the failing step
and stops. Configure the actual battery profile before enabling charging; the
USB source must support the chosen input limit.

## Thingy:91 X antenna setup

With `BOARD=THINGY91X`, the local `MODEM_INIT_CMDS` array configures the LTE
antenna tuner and GNSS LNA before accepting commands. Its final `AT+CFUN=0`
saves the settings. Wait for `Modem board setup complete` and `Ready`; a
failed command stops startup. Run this once before other LTE examples and
repeat after modem configuration erasure. See the
[Thingy bring-up guide](../../../../../../docs/thingy91x-bringup.md).
The PMIC default is the same 500 mA, charging-disabled profile as WildThing51,
on Thingy I2C2 SDA P0.09/SCL P0.08. `PMIC_ENABLE=0` omits power setup but
does not omit the antenna settings.

## First commands

Send one command at a time and wait for its response. Commands are sent exactly
once; a failed command is not automatically retried. The example does not issue
an automatic attach command or change RAT, APN or power-saving settings.

```text
AT
AT+CGMR
AT+CMEE=1
AT+CEREG=5
AT+CSCON=1
AT+CFUN=1
AT+CEREG?
AT+CESQ
AT%XMONITOR
```

`AT` should return `OK`; `AT+CGMR` reports the modem firmware. The CEREG and
CSCON commands enable registration and RRC notifications. `AT+CFUN=1` starts
normal modem operation. Registration may take time; watch `+CEREG` notifications
and query again when needed. `AT+CESQ` returns the raw measurement codes, which
can be unknown while the modem sleeps. `AT+CFUN=4` selects flight mode when
finished testing.

## Input and output

- CR, LF and CRLF finish a command outside double quotes. Blank lines are ignored.
- Backspace and DEL edit pending input. Ctrl-C clears pending input, including
  an unmatched quote; it does not abort a command already executing in the modem.
- Newlines inside double quotes are preserved as LF, allowing multiline
  certificate text. The terminal itself does not echo command contents.
- Command and response buffers hold 4096 bytes each, including the final NUL.
  Oversized or invalid input is discarded through the command's line ending;
  a truncated command is never submitted. Use Ctrl-C to recover an unmatched quote.
- The modem callback copies notifications into eight fixed 512-byte records.
  Notifications are printed in the application context, after an active
  synchronous command finishes. Oversized notifications or a full queue produce
  a dropped-notification count. No UART transmission runs from that callback.
- A negative command result reports the modem-library error number without
  displaying an invalid response buffer. For example, `-NRF_E2BIG` means the
  response did not fit. Modem `ERROR`, `+CME ERROR` and `+CMS ERROR` responses
  are forwarded unchanged. A modem fault is reported and requires a board reset.

This example is an AT command terminal. It does not implement transparent data
mode, interactive SMS entry, modem trace streaming or automatic reconnect.
Do not paste a second command while the first is executing; there is no RTS/CTS
connection on the WildThing51 console link.

## Validation

```sh
python3 tests/nordic/run_lte_at_client.py
python3 tests/nordic/uart_nrf91_at_rx_test.py
python3 tests/nordic/uart_dma_rx_test.py
python3 tests/nordic/check_uart_rx_source.py
```

The terminal host tests compile the actual example and application event queue,
with peripheral/modem substitutes, for WildThing51 PMIC enabled, disabled and
unchanged input limit, plus DK and Thingy:91 X selections. They check startup
ordering and failures, input editing and limits, notifications, queue retry,
partial UART writes, AT errors and modem faults at O0/O2 with ASan/UBSan.
The UART test executes the production receive completion functions with a
MAXCNT-based DMA model for short commands and replies on both targets. These
are host checks, not firmware builds or measurements on a board.

On WildThing51, verify `AT` with CR alone, LF alone and CRLF, then `AT+CGMR`
with the same endings. Confirm notifications during registration and repeat
`AT+CESQ` after RRC becomes idle. Also build once with `PMIC_ENABLE=0` and check
that no PMIC startup message appears. Debug and Release managed builds passed
for WildThing51 and Thingy:91 X at IOsonata `78068b7`; see the
[software completion record](../../../../../../docs/wildthing51-bringup.md#software-completion-checks-2027-01-02).
The physical terminal checks remain pending.
