# ESP32C5 bare-metal bring-up

Import `lib/ioc` and either `exemples/UartPrbsTxTest/ioc` or
`exemples/UartLoopback/ioc` into IOcomposer. Build the library and example
with matching Debug or Release configurations. Both use `rv32imc_zicsr`
and `ilp32`; no ESP-IDF runtime is required.

The examples link the shared generic UART applications. Connect a 3.3 V UART
adapter RX to GPIO4, TX to GPIO5, and common ground. These are external
adapter pins, not an assumed onboard USB bridge. Edit only `src/board.h`
for board wiring. Tests use 1,000,000 baud, 8N1, interrupts, no DMA.

Flash the generated raw `.bin` at offset zero using IOcomposer Direct Boot.
The linker supplies the two ROM magic words and entry at `0x42000008`.
The current layout allows 2 MiB flash, keeps the first 32 KiB of SRAM for
instruction RAM (the radio archives place code there) and reserves upper SRAM
for ROM.
Do not wrap this binary in an ESP-IDF application image.

Startup keeps the ROM clock configuration, disables boot watchdogs, enables
the delay counter, and installs the interrupt matrix/vector handler before
applications run. The core frequency is decoded from hardware.

This library contains startup, GPIO, UART, Timer Group, I2C, SPI, the shared
power code and the generic IOsonata sources that the ESP32-C6 library has
(Bluetooth host, crypto, storage, network, display, sensors). The radio
modem clocks, resets and DMA window, the shared PHY RF calibration and the
Bluetooth LE controller glue of the C6 family (`bt_osi_esp32c6.cpp`,
`bt_hci_esp32c6.cpp`) are ported; their C6 family headers are in
`ESP32C6/lib/include`, which the library includes. `BleAdvertiser`,
`UartBleDemo` and `UartBleCentralDemo` link against the Espressif
controller and PHY archives: install them once with
`python3 Installer/install_esp32_ble.py --target esp32c5`.
`python3 tests/esp32/run_c6_ble_archive.py ESP32C5` runs the installed
controller archive under `qemu-riscv32` with simulated registers. See
[C5 controller](../../../../tests/esp32/BleRadioTest.md#c5-controller).
The Wi-Fi station of the C6 builds for the C5 on 2.4 GHz: the C6 MAC packet
engine with the C5 registers (Wi-Fi MAC version 3, as the C61), the station,
the WPA2 key exchange and lwIP, in `WifiStationDemo`, `WifiHttpServer` and
`WifiMacPacketTest`. They use the same installed PHY archive and ROM maps as
Bluetooth and have not run on a board yet. 5 GHz is not supported. See the
[C5 register notes](exemples/WifiMacPacketTest/register-notes.md).
Core and low frequency clock selection, the crypto engine, the random number
generator for `Crypto::Random()` and NVM (so no bond storage and no secure
central configurations) are not ported to this chip yet, so an application
that needs them does not link. The Wi-Fi station uses the software Crypto
engines and takes its random numbers from the hardware random number
generator. Timer
Group provides two hardware counters through the generic
C and C++ timer interfaces. Low-frequency timers and PEI are not implemented.
Build and host MMIO tests do not establish hardware validation; TX must be checked before RX.

The default crystal descriptor (`g_McuOsc` of the library) takes the crystal
the chip detected at reset, 40 or 48 MHz (`PCR_SYSCLK_CONF` bits 30:24, set
from `EFUSE_XTAL_48M_SEL`). Startup sets it before any clock is derived. An
application `g_McuOsc` (the generic Bluetooth applications build one from
`MCU_OSC` or `MCUOSC` in `board.h`) is kept as given; the radio refuses to
start when it differs from the crystal the chip detected. The UART, the radio calibration and the
Bluetooth timer divider use this frequency. The C5 examples take the
default.

Register and memory references: Espressif ESP-IDF v5.5.1, per-chip
`clk_tree_ll.h`, `pcr_reg.h` or `system_reg.h`, watchdog registers,
`gpio_reg.h`, and `memory.ld.in`.

Reproduce build and image checks from the repository root:

```sh
python3 tests/esp32/build_startup.py --output /tmp/esp32-startup-build
```

Use `--tool-prefix /path/to/bin/riscv-none-elf-` if the compiler is not on PATH.
The script builds every source linked by the new library projects, then both
UART applications with C++ and C API selection. It checks the raw boot header,
entry, vector alignment, IRAM copy address, and stack boundary. It does not
run IOcomposer or emulate CPU/ROM execution. Host MMIO checks require Linux.

Run `python3 tests/esp32/run_timer.py` for Timer Group and interrupt-routing
host checks on C3/C5/C6/C61. These checks model register behavior; timer
clock frequency and interrupts still require validation on each board.

Cross-link the timer C and C++ APIs in Debug and Release configurations:

```sh
python3 tests/esp32/build_timer.py --output /tmp/esp32-timer-build
```
