# ESP32-C3 and ESP32-C6 Bluetooth radio bring-up

`BleRadioTest` uses the normal IOsonata reset entry, UART and Eclipse managed
projects. It prints the Espressif controller and PHY versions and calls
`BtAppInit()` for a broadcaster named IOsonata. On C6 the controller starts
RF calibration and baseband initialization through the H4 transport.
The test observes the call through a linker wrapper.
Reset the board between runs.

The C6 port targets one advertising set with controller 898f73c. It starts
the PHY and link layer from the C6 H4 transport. The controller's request
to start its link layer performs the one-time PHY and HCI setup inline.
The port never enters the vendor task loop. The generic H4 command path
runs synchronously, and the C6 MAC and RTC interrupt handlers can post
asynchronous events through `BtEvtQue()`. The C6 uses CPU inputs 16 and 17.

This bring-up covers the broadcaster. Connections, scanning, controller
sleep and modes requiring software timeouts remain unverified. The C6
adapter rejects requests to arm a software timeout. C3 cold boot is deferred.

## C6 clock ownership

The PHY holds one `SystemHighFreqClockEnable()` request while the radio is
active. A failed cold start restores the previous modem clock fields and
releases the request. With the broadcaster running, System Core keeps the
HF clock available during idle. Controller shutdown is not implemented.

The controller requests 100000 Hz with
`SystemPeriphClockSet(ESP32_PCLK_MODEM_TIMER, 100000U)`. Peripheral clock 0
remains APB. Clock 1 is the modem timer. The C6 clock backend selects
40 MHz divided by 400 on revision 0.0 and 500 kHz divided by 5 on later
revisions. This leaves the MCU RTC and LF oscillator selection unchanged.
The test prints `Controller init modem timer 100000 Hz` from register
readback through `SystemPeriphClockGet()`.

## C6 controller memory

The MAC fetches the schedule and packet buffers directly from SRAM. On a
direct boot with the reset access policy, System Core assigns the modem
(master 4) to REE0 and grants read and write access to the static controller
pool through HP_APM region 1. The grant excludes executable code, allocator
metadata and the application stack. Region 0 and the access filters remain
enabled. See ESP32-C6 Technical Reference Manual, chapter 16.

The port leaves an already unrestricted path alone. If REE0 or region 1
is occupied by an incompatible configuration, initialization fails with
`-16`. On a failed controller start the port releases its own grant.
Power cycle after programming to check the direct-boot settings.

## Install the radio files

From the IOsonata repository, run:

```sh
python3 Installer/install_esp32_ble.py
```

Add `--target esp32c3` or `--target esp32c6` for a single chip. This uses
Python's standard library. The installer places the pinned radio archives,
ROM symbol maps and upstream notices under `../external/esp32-ble`. It
checks every file against the SHA-256 manifest and reuses matching installed
files. Builds after installation work offline. The package can also be
copied from another machine. The compiler is the normal xPack RISC-V GCC.

## Run on a board

1. Build the matching `lib/ioc` project under
   `RISCV/Espressif/ESP32C/ESP32C3` or `ESP32C6`.
2. Import `exemples/BleRadioTest/ioc` from the same target and select the
   same Debug or Release configuration.
3. Program the direct-boot `BleRadioTest.bin` at flash offset zero using
   the same procedure as CoreClockTest. Open UART0 at **1000000 baud, 8N1**
   and reset. The C3 TX pin is GPIO21 and the C6 TX pin is GPIO16.

On C6, UART0 uses interrupt mode with a 512-byte transmit FIFO. The
driver enables the TX FIFO empty interrupt when data remains queued.
No manual flush is needed. The C6 test project traces controller init,
enable and HCI command submission. A line such as `HCI 0c03 tx 0` means
the Reset submission returned zero. The generic H4 code still checks
the controller response. If output stops, capture the last line, including
any partial command. UART interrupts must remain enabled to drain queued data.

The two `2039` commands in `BtAdvStart()` disable set 0 before enabling it.
For example, a successful start prints

```text
HCI 2039 enable 0 tx 0 status 0
HCI 2039 enable 1 access address ready ticks 128
adv start first event result 0 adv returned 0 tx 0 status 0
BtAppInit returned success
```

The tick count is the change in the BLE counter during access address
generation. It varies between runs. The test reports only the first
scheduling attempt to limit the effect of UART output on radio timing.

| Last text | What the test observed |
| --- | --- |
| `ready ticks` | Access address generation returned. Check for a counter stuck at zero. |
| `adv start` | The controller entered advertising setup. |
| `first event` | The controller reached radio timing setup for the first event. |
| `result` | The scheduler returned the printed value. |
| `adv returned` | Link-layer advertising setup returned. |
| `status` | Command Complete status, or -1 if no matching response arrived during submission. |

If the CPU enters the unhandled trap handler, the test attempts a single
UART report with mcause, mepc, mtval and the assertion line and arguments.
For controller 898f73c, assertion 1683 means an entry was still pending
when the scheduler checked for remaining entries. The test also reports
the scheduled start and assertion ticks relative to the first insertion.
These are MAC scheduler ticks. The test does no UART writes between
capturing the start tick and submitting the entry. Include both lines
and the Debug or Release configuration. The UART cannot drain buffered output while interrupts are
masked. Keep the matching ELF for address lookup.

The line `RF calibration and Bluetooth baseband initialization returned`
reports PHY progress. On C6, look for `BtAppInit returned success`.
Check for the device name `IOsonata` with a separate BLE scanner. Confirm
that reports continue after the application enters `AppRun()`. Repeat
after a power cycle. A successful HCI command alone cannot confirm RF output.

If initialization fails, record the complete UART output. For C6 error
`BT_HCI_CTLR_ERROR_CTLR_INIT` (2), the second number identifies the failure.

| Value | C6 startup stage |
| --- | --- |
| -2, -3 | Controller block pool or event storage exhausted |
| -4, -5 | Event queue full or interrupt installation failed |
| -6 | Requested software timeout |
| -7 | Three identical RNG words before controller initialization |
| -8 | HF clock request failed |
| -9 | Controller clock rate unavailable or incorrect |
| -10 | Vendor interface registration |
| -11 | Controller initialization check |
| -12, -13 | Controller event brokers or packet pools |
| -14 | Bluetooth address or HCI enable |
| -15 | Link layer or interrupt startup |
| -16 | Modem SRAM access unavailable or register readback failed |
| Other | Return value from the PHY or controller |

On C3, a disabled controller still reports `BT_HCI_CTLR_ERROR_CTLR_ENABLE`.

## Controller interface

The ESP32 libraries select the same `bt_app_hci.cpp` and
`bt_hci_h4_ctlr.cpp` as the UART and IPC controller ports.
`BtHciCtlrH4Open()` connects the H4 packet interface to C3 VHCI or C6
command and ACL buffers. The generic H4 controller issues HCI Reset and
waits for Command Complete before the application event loop starts.
Received events and ACL packets use `BtEvtQue()`. If the queue was full,
`BtAppCheckStatus()` calls `BtHciCtlrCheckStatus()` to retry delivery.

## Host tests

Run these commands from the repository root.

```sh
cd tests/bluetooth/host
make build/bt_hci_esp32c3_test build/bt_hci_esp32c6_test \
     build/bt_app_esp32c3_test build/bt_app_esp32c6_test
build/bt_hci_esp32c3_test
build/bt_hci_esp32c6_test
build/bt_app_esp32c3_test
build/bt_app_esp32c6_test
```

The controller tests cover initialization failure, HCI Reset, ACL transfer,
packet ownership, burst limits and queue retries. The application tests
exercise `BtAppInit()` through the advertising enable command. Both sets
simulate the Espressif controller replies. Neither starts the radio.

## C6 archive test

Install the C6 radio files above. With xPack RISC-V GCC and
`qemu-riscv32` on PATH, run from the repository root

```sh
python3 tests/test_esp32c6_startup_clock.py
python3 tests/esp32/run_c6_ble_archive.py
```

The first test checks both C6 modem timer sources, APB isolation and clock
restoration. It also checks the modem SRAM bounds, rejection of a busy
access mode and release of the memory grant. The second runs the installed controller archive with simulated registers, interrupts
and baseband functions. It tests a stopped RNG and a changing low byte through
the production random callback. It checks startup, Reset Command
Complete, an unsupported vendor command, extended advertising parameters
and data, ten enable/disable cycles, pool reuse and event cancellation.
Each cycle checks the addresses of all three advertising descriptors
against the configured SRAM range and models their completion before
raising the schedule-end interrupt. It also injects a separate MAC status
bit and verifies acknowledgement by the handler installed for source 4.
It cannot test radio timing, actual interrupt delivery or transmitted packets.
