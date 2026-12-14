# Raspberry Pi RP2040 and RP235x

Import the library and example projects from the matching MCU directory in IOcomposer. The libraries use the register headers from pico-sdk 2.2.0 in the sibling `external/pico-sdk` directory. The Arm projects run on Arm core 0. Pico 2 boots a Secure Arm image from these projects. The [Hazard3 projects](../../RISCV/RPI/) build RISC-V firmware for the same board.

## RP23 targets

Choose the library and example under the same MCU directory. Import its
`lib/ioc` and `exemples/<name>/ioc` projects. Reimport old Pico 2 projects
from RP235xA after updating. Debug uses the Debug archive. Release,
Release_USB, Benchmark and Stress use Release.

| Target | Parts | Arm library | IOsonata pins |
|---|---|---|---|
| [RP235xA](RP23/RP235xA/) | RP2350A (Pico 2), RP2354A | `IOsonata_RP235xA` | Port 0 pins 0-29 |
| [RP235xB](RP23/RP235xB/) | RP2350B, RP2354B | `IOsonata_RP235xB` | Port 0 pins 0-31, port 1 pins 0-15 (GP32-GP47) |

The projects set the Pico SDK package definition for the selected target.
For example, GP47 is port 1 pin 15. The B examples assume a 12 MHz crystal,
an LED on GP25, UART0 on GP0/GP1 and a wake button on GP15. Check the
wiring in each example's `src/board.h` against the board schematic.
Pico header numbers below apply only to Pico boards.

Both packages share [Arm linker scripts](RP23/ldscript/). The default
`gcc_rp2350.ld` assumes 4 MiB of external flash as on Pico 2. Match the
length to the fitted flash. For RP2354A and RP2354B, select
`gcc_rp2354.ld` in the application linker settings for the 2 MiB in-package
flash. All four parts have 520 KiB SRAM. The pin count does not indicate
the flash size. Hardware results below cover RP2040 and RP2350A.

## RP235x Cortex-M33 KVB

Import the matching `TaktOS_RP235xA_ARM_KvbSuite/ioc` or
`TaktOS_RP235xB_ARM_KvbSuite/ioc` from `TaktOS/KVB/Targets/RP235x/`.
Rebuild the package library and the soft-float `TaktOS_M33` library in
`TaktOS/ARM/cm33/ioc`. Use Release libraries for Release_USB.

The RP235x vector table lets a kernel supply PendSV and SysTick. With
TaktOS running, reserve SysTick (device 8) for the kernel. Bare-metal
applications still use all nine timer devices. KVB uses TIMER0 alarm 0
for the interrupt probe.

## Flash storage

**NvmDemo erases the last two 4 KiB sectors on each boot.** The Pico
layout assumes 2 MiB flash and Pico 2 assumes 4 MiB. The RP2350B projects
use the same 4 MiB layout. Check the actual capacity before running on
another board. Set FLASH, NVM1 and the flash end together if the layout
changes.

For RP2354A and RP2354B use the matching RP235xA or RP235xB library in
Release and select `Release_RP2354` in the same NvmDemo project. This
selects the 2 MiB layout on Arm and Hazard3. Before running, confirm
that flash offsets `0x1FE000` through `0x1FFFFF` are free. The test region
starts at `0x101FE000` and the write crosses `0x101FF000`.

For Pico and Pico 2 build the library in Release. Choose the console in
`exemples/NvmDemo/ioc` before building the UF2.

* `Release_USB` uses the board's USB connector. Copy the UF2 to the BOOTSEL
  drive, then open the CDC port with DTR enabled. On macOS use the new
  `/dev/cu.usbmodem*` port. The first open starts the test. Reopening
  the terminal does not repeat the test or its output.
* `Release` uses UART0 on GP0/GP1 at 1000000 baud, 8N1.

The [shared demo](../../exemples/storage/nvm_demo.cpp)
writes 128 bytes across the boundary at `0x101FF000` on Pico or
`0x103FF000` on Pico 2. Check for PASS, then power cycle without
reprogramming. The first read must find all 128 bytes before the next
erase. After a power cycle, reopen the CDC port to start the USB test again.
SysLog reports once per boot. For UART, open the terminal before reset
and keep it open through the power cycle.

Use core 0 with core 1 parked in ROM. Keep DMA off flash during
programming and erasing. Interrupts are masked during each ROM operation.

### Pico 2 record storage test

Build the RP235xA library and [NvmRecordDemo](RP23/RP235xA/exemples/NvmRecordDemo/ioc/)
in `Release`. Copy `NvmRecordDemo.uf2` to the BOOTSEL drive.
Use the same USB CDC procedure on Arm or Hazard3. This configuration uses
the 4 MiB flash layout and replaces the raw test pattern in NVM1. See the
[NvmRecord test procedure](../../docs/nvm-user-guide.md#nvmrecord-hardware-test).

### Pico 2 NvmRecord hardware results

On December 14, 2026, both Pico 2 builds passed the record test over USB CDC
before the rename to `NvmRecordDemo`,
using the 8 KiB NVM1 region at `0x103FE000`.

| Firmware | 48 updates with sector collection | Original and latest records after power cycle | Deleted ID absent after power cycle |
|---|---|---|---|
| Arm Cortex-M33 | PASS | Both 168-byte values verified | PASS |
| RISC-V Hazard3 | PASS | Both 168-byte values verified | PASS |

Hazard3 first read the records left by the Arm run. NvmDemo then erased
both sectors and wrote its raw test pattern. Hazard3 ran all 48 updates
from that starting point and verified its own records after power cycling.

This test exercises collection and retention. The four-sector host test
measures erase distribution separately.

### Pico 2 NVM hardware results

On December 14, 2026, NvmDemo passed on Pico 2 (RP2350A) with the
Release library and the Release_USB application. Each architecture was
tested separately, first after flashing and again after power cycling.

| Core 0 firmware | USB CDC output | Two-sector erase | Cross-sector write and readback | Retention after power cycle |
|---|---|---|---|---|
| Arm Cortex-M33 | PASS | PASS | 128/128 bytes | 128/128 bytes |
| RISC-V Hazard3 | PASS | PASS | 128/128 bytes | 128/128 bytes |

NVM1 occupied 8192 bytes starting at `0x103FE000`. Each run wrote
`0x00` through `0x7F` at `0x103FEFC0`, with 64 bytes on either side of
`0x103FF000`. After power was restored, the initial read found all
128 bytes before the demo erased either sector.

## Pico and Pico 2 examples

The post-build step uses `Tools/bin/picotool` under the configured IOcomposer home. Each example writes `<project>.uf2` beside its ELF in Debug and Release. Copy the UF2 to the board's BOOTSEL drive.

| | Pico (RP2040) | Pico 2 (RP2350A) |
|---|---|---|
| CPU, performance / low power | 125 / 62.5 MHz | 150 / 75 MHz |
| Timer device numbers | 0–3 system timer alarms, 4 SysTick | 0–3 TIMER0 alarms, 4–7 TIMER1 alarms, 8 SysTick |
| NVM1 | 8 KiB at `0x101FE000` | 8 KiB at `0x103FE000` |
| Native USB device | Full-speed control, bulk and interrupt endpoints; CDC, HID, MSC, custom bulk and composite | Same controller port on Cortex-M33 and Hazard3 |
| UART | UART0 or UART1, polling or interrupt, optional DMA | UART0 or UART1, polling or interrupt, optional DMA |

Alarms on the same timer block share its 1 MHz counter. Each device has a compare channel and tracks elapsed time independently across Disable and Enable. UART0 and UART1 share compares 2 and 3 on the first timer block to check when the final stop bit has left the transmitter. Each compare serves the earlier of the UART check and the application trigger. The alarm can wake core 0 from light sleep. SysTick uses the CPU clock. Set the SysTick reload value again after `SystemPowerModeSet` changes the CPU frequency.

The UART examples use a 3.3 V USB-to-UART adapter at 1,000,000 baud, 8-N-1. Connect GP0 (header pin 1) to adapter RX, GP1 (pin 2) to adapter TX, and GND (pin 3) to adapter GND. For the button wake test connect a momentary switch from GP15 (pin 20) to GND.

* **CoreClockTest** checks shared clocks and measures usDelay, msDelay and nsDelay at both CPU speeds. Use the physical board results for the port's delay factors.
* **TimerTest** checks each timer, including periodic interrupt timing, Disable/Enable, PowerOff/Init and sDelay with the low-power timers occupied. It also prints the setup compensation for each device, timing sDelay on each timer with the timers before it held.
* **CorePowerTest** checks timer and GPIO wake from light sleep, clock and UART rate after wake, and watchdog scratch registers 0–3.
* **UartPrbsTxTest** transmits a continuous PRBS stream on GP0. Check it with `python3 Python/uartprbs_rx.py --baud 1000000 --port <port>`.
* **UartLoopback** echoes bytes received on the adapter. Check it with `python3 Python/uartprbs_lb.py --baud 1000000 --port <port>`.

Both UART examples enable interrupts and DMA. UART0 reserves DMA channels 0 (TX) and 1 (RX), with DMA IRQ 0 for TX completion. UART1 uses channels 2 and 3 and DMA IRQ 1. TX is paced by the UART. RX uses the FIFO level and receive timeout interrupts to transfer bytes already received, including the last partial packet. Polling DMA transfers complete before returning to the caller.

On Pico, CoreClockTest passed at 125 and 62.5 MHz. TimerTest passed on all five devices with their measured setup times. On Pico 2 Cortex-M33, CoreClockTest passed at 150 and 75 MHz and TimerTest passed on all nine devices with their measured setup times.

CorePowerTest passed 32 checks on each board, including three timer wakes and three GP15 wakes. Both boards passed continuous UART TX at 1 Mbaud and ran Blinky on GP25. Sleep current has yet to be measured. Dormant mode remains open.

At 1 Mbaud with interrupts and DMA enabled, UART0 loopback reported zero errors on Pico 2 Cortex-M33. On Pico, the first run reported two gaps totaling 10 bytes in the first interval. The counts held steady for the next 231 intervals. A second run reported zero errors across all eight intervals.

## USB CDC on Pico and Pico 2

Use the board's USB connector and a data cable. Build the matching IOsonata
library in Release. Build TimerTest in `Release_USB` and copy its UF2 to the
BOOTSEL drive. When the board restarts, open its CDC port (on macOS, the new
`/dev/cu.usbmodem*` device). Opening the port with DTR starts the test.
SysLog sends the results over CDC. The expected last line is
`TimerTest complete: 0 failures`.

On Pico 2 with the RP235xA Arm library, TimerTest sent the complete report
over USB CDC at 150 MHz and finished with zero failures. The eight 1 MHz
alarms and the 150 MHz SysTick each fired 10 times in the 105 ms periodic
test. All counts agreed with the reference to within 1 us over 200 ms.
The first sDelay(1) took 1,000,222 us. The nine individual timer measurements
ranged from 1,000,016 to 1,000,032 us. With all eight low-power timers held,
sDelay(1) took 1,000,002 us.

For bidirectional testing, build and flash UsbCdcLoopback in Release. Run
`python3 Python/usb_cdc_loopback.py --port <port> --duration 30` with
pyserial installed. Look for `Result         : PASS` with matching TX and RX
counts. Unplug and reconnect the board, reopen the port and repeat.

On Pico 2, the PRBS loopback test over USB CDC reported zero errors in
26 consecutive intervals on macOS. The mean reported RX rate was 248,175 B/s
(range 240,901 to 251,785 B/s). The host used `Python/uartprbs_lb.py` with
`--baud 1000000` and its default 128-byte transmit window.

On Pico 2, `python3 Python/usb_cdc_packet_boundary.py --port <port> --repeat 100`
passed all 800 cases on both Cortex-M33 and Hazard3. Each cycle tested writes
of 1, 7, 63, 64, 65, 127, 128 and 129 bytes. Each run sent 58,400 bytes and
verified the same bytes on return.

| Core | macOS port | First run | After USB reconnect |
|---|---|---|---|
| Cortex-M33 (RP235xA) | `/dev/cu.usbmodem14201` | 800/800 passed | 800/800 passed |
| Hazard3 | `/dev/cu.usbmodem14101` | 800/800 passed | 800/800 passed |

The device port targets the bus-powered boards with a 12 MHz crystal and
uses the dedicated D+ and D- pins. It provides endpoint zero and 15 IN/OUT
endpoint pairs with 64-byte packets. The RP2 libraries include the CDC ACM,
HID, MSC, custom bulk and interrupt device classes, which combine into
composite devices. The port reports suspend and resume to the device stack
and supports remote wakeup. USB host, isochronous transfers and
low-power USB suspend are outside this port. The RP2040-specific E5 and E15
workarounds for certain hubs are not implemented.
