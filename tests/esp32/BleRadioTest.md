# ESP32-C3, ESP32-C5, ESP32-C6 and ESP32-C61 Bluetooth radio bring-up

The ESP32 Bluetooth projects use the normal IOsonata reset entry, UART and
Eclipse managed projects, and link the shared applications in
`exemples/bluetooth`. C6 has `BleAdvertiser`, `UartBleDemo`,
`UartBleCentralDemo` and `BleSecurityDemo`. C3 has `BleAdvertiser`,
`UartBleDemo` and `UartBleCentralDemo`: its controller is configured for
the broadcaster, peripheral, central and observer roles. None of the C3
Bluetooth roles has run on a board yet: cold boot, advertising, connection
and scanning still need verification. C61 has `BleAdvertiser`,
`UartBleDemo` and `UartBleCentralDemo` through the C6 controller glue
(see [C61 controller](#c61-controller)); nothing has run on a C61 board.
C5 has the same three examples through the same glue (see
[C5 controller](#c5-controller)); nothing has run on a C5 board.

The ESP32-C6 port uses controller 898f73c for one advertising set and
up to two links shared between peripheral and central roles. The application selects the role and link count.
The controller initializes the PHY and HCI callbacks at startup.
The C6 MAC and RTC interrupt handlers use CPU inputs 16 and 17. The controller's existing
alarm queue handles connection timeouts. On expiry, the interrupt posts
the event through `BtEvtQue()` for foreground processing. Stopping or
rearming a timeout invalidates any queued expiry.

On C6, BleAdvertiser passed discovery after a power cycle and its data
counter advanced. UartBleDemo passed simultaneous connections from two
centrals, notifications to both, independent writes and reconnection of
either central while the other stayed connected. The C6 central demo connected to the nRF54L15 UART
peripheral and rediscovered its service after seven link timeouts.
BleSecurityDemo restored saved bonds and secured two simultaneous links.
Controller sleep still needs board validation.

## Generic C6 examples

Build the ESP32C6 library and select the matching Debug or Release
configuration in the example. The managed projects under
`RISCV/Espressif/ESP32C/ESP32C6/exemples` link the shared applications in
`exemples/bluetooth`. Use UART0 at 1000000 baud, 8N1, TX GPIO16 and RX GPIO17.

1. Run `BleAdvertiser`. The C6 board selects interrupt mode with
   `UART_DMA_MODE` set to false. Expect `BleAdvertiser` on UART0. The console
   is optional. Refresh the scanner and check for `Advertising`
   before and after a power cycle. The four LED outputs use GPIO6, 7, 10 and 11.
2. Run `UartBleDemo` and connect to `UARTDemo`. Enable notifications on the
   UART service. Write a short string without response and check the same
   bytes on UART0. Send a different string to UART0 and check the notification.
   Check the clock request log for zero failures. GPIO6 indicates connection
   and the GPIO9 button toggles the UART.
3. Keep the first central connected. Start a fresh scan on a second central,
   connect to `UARTDemo` and enable notifications. Advertising should stop
   with both links active. Check that each central can write to UART0 and
   both receive the same string sent from UART0.
4. Disconnect one central. Check that the other still receives notifications
   and that the disconnected central can scan and reconnect. Repeat with
   the roles reversed.

## C6 central test

The C6 central selects one advertised name before requesting a connection.
Build the library first, then select the corresponding managed configuration.

| C6 library | UartBleCentralDemo | Peripheral name | Security |
| --- | --- | --- | --- |
| Debug | Debug | UARTDemo | Open |
| Release | Release | UARTDemo | Open |
| Debug | Debug_Secure | BLESec | Numeric comparison |
| Release | Release_Secure | BLESec | Numeric comparison |

### Secure central with BleSecurityDemo

1. Run [BleSecurityDemo on nRF54L15](../../ARM/Nordic/nRF54/nRF54L15/exemples/BleSecurityDemo/README.md)
   with S145 or SDC. Check that it advertises as `BLESec`.
2. Open both consoles at 1000000 baud, 8N1. On the C6 expect
   `Numeric Comparison`, `Found target 'BLESec'` and `Securing link...`.
3. For a new pairing, type `y` on both terminals only if the six digits
   agree. Reject a mismatch with `n`. Check for `Link secured. Starting discovery`
   on the C6, followed by UART service discovery.
4. Exchange data in both directions. Power cycle each board separately.
   After each restart, check for encrypted reconnection without another
   comparison and rediscovery of the UART service. The secure
   central uses the same C6 NVM0 bond region as BleSecurityDemo.

### Secure central hardware results

The ESP32-C6 ran UartBleCentralDemo as the central. The IBK-NRF54L15
ran BleSecurityDemo as the peripheral. Each column uses a separate pairing.

| Check | S145 | SDC with MPSL |
| --- | --- | --- |
| Numeric Comparison and authenticated connection | PASS | PASS |
| C6 writes to the nRF54L15 UART service | PASS | PASS |
| C6 receives notifications from the nRF54L15 | PASS | PASS |
| Encrypted reconnect after cycling only the C6 | PASS | PASS |
| Encrypted reconnect after cycling only the nRF54L15 | PASS | PASS |

After switching from S145 to SDC, the C6 stopped at `Securing link...`.
SDC had restored zero bonds. Deleting the old S145 entry on the C6
allowed fresh pairing and data transfer in both directions. Both boards
then reconnected without another comparison after separate power cycles.

In one SDC run the C6 found the target at 57778 ms, connected at 57852 ms
and rediscovered the UART service at 58310 ms. The 532 ms from detection
to discovery includes connection setup and encryption. It excludes boot
and scanning before detection. The C6 discovered RX/TX handles
`0x0012`/`0x0016` with SDC and `0x0010`/`0x0014` with S145. Always use the
handles returned by discovery.

### Forget one saved peer on the secure central

When switching the same nRF54L15 between S145 and SDC, the peer address
can stay the same while its saved keys change. Note the target address
printed by the C6 after it finds `BLESec`. Power off the peripheral to
keep it from reconnecting during selection.

1. Press Ctrl-] on the C6 terminal. Match the saved address and type to
   the intended peer. A private advertising address may differ from the
   saved identity. Cancel with Esc if you cannot identify the peer.
2. Type the displayed slot label (for example `s2`) and press Enter.
   Check the address again, then press `d` to delete or Esc to cancel.
3. Wait for `Bond store: deleted slot 2` (with your slot number). Press
   Ctrl-] again to check the list. Esc closes the prompt.
4. Power on the peripheral and confirm matching numbers on both devices.

The command takes a saved slot label, never a connection handle. Removing
a bond leaves an already encrypted link active until disconnect. Open
builds pass Ctrl-] through as UART data.

### Open central with UartBleDemo

1. Run the generic UartBleDemo on a second board. Verify that it advertises
   as `UARTDemo` and has a free connection slot.
2. Build the ESP32C6 library and `UartBleCentralDemo/ioc` in the same
   configuration. The project links `exemples/bluetooth/uart_ble_central.cpp`.
   Its board header selects `UARTDemo` and interrupt-driven UART0.
3. Open UART0 at 1000000 baud, 8N1. Reset the C6. Expect `UART BLE Central Demo`,
   `Found target 'UARTDemo'`, `BtAppEvtConnected` and `UART service discovered`.
4. Send a short string from the C6 terminal. Check the peripheral terminal
   for the same bytes. Send a different string back to check notifications.
5. Reset only the peripheral while connected. Allow the previous link to
   time out. Check that the C6 scans again, reconnects, discovers the UART
   service and transfers data both ways. Repeat five times without resetting
   the C6. A repeated HCI status of `0x09` means the controller has no free
   connection slot.

Controller 898f73c can lose the last connection slot when it stops the
channel assessment timer. The C6 port disables automatic channel assessment
for this revision. Channel selection algorithm #2 remains enabled. The
central demo still uses a single link.

The UART central demo requests a 1000 ms supervision timeout and scans
for 100 ms every 100 ms while looking for the peripheral. Continuous
scanning increases power consumption while disconnected. The shorter
timeout also makes the link less tolerant of prolonged interference.

For a slow reconnect, compare the startup request with `timeout_ms` in
the most recent `HCI link` record before resetting the peripheral. That
record comes from a successful connection or parameter update. Use terminal
timestamps to measure from reset to `BtAppEvtDisconnected`. The C6 has no
signal for the instant the other board resets. Subtract the C6 millisecond
timestamps for disconnect, target found, connected and UART service
discovered to measure scanning, link establishment and discovery separately.

If either direction is silent, send `stats` followed by Enter on the C6
terminal after discovery and again after transferring a short string each
way. The C6 reports the RX notification descriptor (CCCD) and its Write
Request status. `sent` means no response has been recorded, `ack` means
the peer acknowledged the subscription, `error` means an ATT error, and
`refused` means local submission failed. Check whether `notifications`
increases when typing on the peripheral. In the other direction,
`submitted` counts bytes accepted locally for Write Without Response,
`retries` counts refused attempts and `queued` counts bytes still waiting.
Only the peripheral can confirm receipt. Counters accumulate until reset.

### Check the peripheral independently

On the IBK-NRF54L15, start with just one connected and subscribed client.
LED3 indicates the connection. Send one `Z` without a line ending from
the IBK terminal at 1000000 baud, 8N1, no flow control. Watch for a
change in each LED. Two quick toggles can look like no change.

- LED1 toggles when the demo reads a new packet from the UART. If it
  stays unchanged on a fresh start, check the input on P0.00 and try
  sending `12345678` in one burst to fill an eight-byte DMA buffer.
- LED2 toggles on a BLE notification transmit completion. If only LED1
  changes, check the subscription and read the characteristic below.
  If both change, check the client's notification count. A transmit
  completion alone does not confirm delivery to the client application.

For a comparison with two clients, leave the C6 connected after `request=ack`.
With a free second slot on the IBK-NRF54L15 running UartBleDemo, connect
a phone to `UARTDemo`. In nRF Connect, select the BlueIO UART RX
characteristic (UUID starting with `00000102`, Read and Notify).
Read its value once, then enable notifications on the phone.

Send one character, for example `Z` (hex `5A`), from the Nordic UART
terminal without a line ending. Check both clients, then explicitly read
the characteristic again. Repeat with a different character. The peripheral
stores the value before submitting notifications. A changing read value
confirms the UART data reached the GATT database even if neither client
received a notification. A read returns only the most recent value.

## C6 security and bonding with one phone

Build the C6 library and `BleSecurityDemo/ioc` in the same configuration.
This project links the generic `exemples/bluetooth/ble_security_demo.cpp`.
Its board header selects LE Secure Connections with numeric comparison.
The UART console supplies the display and the yes/no input.

The standard C6 linker script reserves NVM0 at flash offsets `0x1FC000..0x1FFFFF`.
The load image ends before NVM1 at offset `0x1FA000`.
The direct-boot image maps NVM0 at `0x421FC000`. Use a board with at least
2 MiB of flash and keep these four sectors free of other data. The generic
record store can erase them. The C6 interface uses unencrypted flash and
refuses initialization when flash encryption is active. Bond keys are
stored in plaintext. Use test devices and test credentials.

1. Open UART0 at 1000000 baud, 8N1. Reset the C6 and check for
   `BLE security demo`, followed by `Bond store: mounted` and `Bond store: load done`.
   Forget any old pairing for this board on the phone.
2. Connect to `BLESec`. Compare the six digits shown on the phone and the
   terminal. Enter `y` on the terminal and confirm on the phone only if
   both values match. Enter `n` to reject a mismatch.
3. Expect `BLE link secured`. Enable UART notifications, write a short
   string without response and check UART0. Type another string on UART0
   and check the notification.
4. Disconnect, reconnect and repeat the transfer. Power cycle the C6
   without reflashing or removing the phone's bond. Reopen the serial
   terminal if needed. Reconnect and check for `BLE link secured` without
   another numeric comparison. Verify both transfer directions again.
5. To test rejection, start with an unpaired phone and answer `n`.
   Check that the protected UART service remains inaccessible.

### C6 security hardware results

The C6 accepted matching numeric comparisons and sent Pairing Failed when
the operator rejected a comparison. nRF Connect reported
`BLE_GAP_SEC_STATUS_NUM_COMP_FAILURE`. After peer-side bond removal,
re-pairing and a C6 reset, the link encrypted without another comparison.
The phone and PC then reconnected on separate handles with encryption
enabled. The PC reported security mode 1, level 4.

With `NvmRecord`, BleSecurityDemo mounted the 16 KiB NVM0 region at
`0x421FC000`, restored the local identity and loaded three of eight bond
slots. Two previously bonded peers connected on handles 0 and 1. Both
received an LTK reply, reported `SMP EncChange status=0 enabled=1` and
reached `BLE link secured` without a new numeric comparison. The third
stored bond was not exercised.

**Selective bond deletion passed on C6 hardware.** Deleting a connected
peer removed its saved key. After the peers reconnected in reverse order,
the retained peer secured its link and the C6 rejected the deleted peer's
old key. With one connection record reserved per configured link, all four
disconnects after key rejection restarted advertising on the first attempt.
The controller returned status 0 each time.

In a separate test, deleting offline slot 1 left slot 2 intact. After a
power cycle the console listed only slot 2. The C6 rejected the deleted
peer's old key and the retained peer reconnected with encryption. Cancelling
the selection preserved the remaining bond. Slot reuse during a pending
write is covered by the host test.

### Two-peer test procedure

1. Rebuild the C6 library and BleSecurityDemo. Program the application
   without erasing NVM0. Keep existing phone and PC bonds if available.
2. Connect both peers. For a new peer, accept only matching numeric
   comparisons. Check for a secured link on each handle.
3. Power cycle the C6. Reconnect in reverse order. Each peer should secure
   its link without another comparison. Verify UART traffic on both links.
4. Remove the bond on the PC only. Pair the PC again, power cycle the C6
   and check that both peers reconnect without another comparison.

This checks peer-side removal and replacement. It does not delete a single
bond from the C6. Flash operations run from SRAM with interrupts masked
during the ROM call. Check radio continuity during a sector erase separately.

### Forget one peer on the C6

Each procedure removes one real bond. Start each with two known bonds.
Keep the UART terminal open at 1000000 baud, 8N1.

#### Delete a saved bond while disconnected

1. Disconnect the PC and leave its bond on both devices. Keep the phone
   connected or disconnect both peers.
2. Send Ctrl-] on the C6 UART. Find the PC by its saved Bluetooth address.
   The console lists occupied slots only. An address recorded during
   pairing can differ from a current private address.
3. For slot 1, type `s1` and press Enter. Check the address again.
   Press Esc to cancel, then repeat and press `d` to delete. A bare
   number selects a connected handle instead.
4. Wait for `Bond store: deleted slot 1` before resetting. After reset,
   verify the slot is absent with Ctrl-] and press Esc to exit.
5. Verify that the phone still reconnects securely. The PC's old key
   should fail. Remove the stale pairing on the PC before pairing again.

#### Delete by connected handle

1. Connect the phone first and the PC second. Note the handle in each
   `BLE link secured` line. Keep both connected.
2. On the local UART, send Ctrl-] (byte `0x1D`). At the prompt, type the
   PC's decimal handle and press Enter. Esc cancels. The console reserves
   this control byte at the start of a UART input block. Do not send the
   command through a GATT write.
3. Expect `Bond removal requested` for that handle. Wait for
   `Bond store: deleted slot` before reset. The slot number can differ
   from the connection handle. Both current links remain encrypted.
4. Reset the C6. Check that the local identity is restored and the number
   of restored slots has decreased by one. Reconnect the phone. Its link
   should secure without a new comparison.
5. The PC's old key should no longer restore encryption. After the PC
   disconnects, start a fresh scan on the PC. Verify that the C6 is visible
   and the phone can still exchange data. Repeat with the stale key.
6. Forget the device on the PC. Pair again and
   verify the new comparison. Reset and verify both peers reconnect.

### C6 bond storage host test

Run from the repository root with micro-ecc installed.

```sh
make -C tests/bluetooth/host build/bt_bond_esp32c6_test
tests/bluetooth/host/build/bt_bond_esp32c6_test
```

The test uses the C6 HCI transport and `NvmRecord` with simulated controller
and flash ROM calls. It keeps one bond unchanged while updating the other
128 times. It deletes an offline bond, remounts the store and reverses
the handles. The retained peer receives its key and the deleted peer
receives a negative reply. The test also deletes a connected peer with
a pending CCCD save, fails the first
flash write and checks the retry after remount. It verifies the retained
peer, local identity and slot reuse. It also clears both bonds through
`BtSmpBondClearAll()` and remounts again. Saving one replacement bond must
leave the other peer absent. The test injects keys and does not perform
over-the-air pairing.

## C6 clock ownership

The PHY holds one `SystemHighFreqClockEnable()` request while the radio is
active. A failed cold start restores the previous modem clock fields and
releases the request. With the broadcaster running, System Core keeps the
HF clock available during idle. Shutdown cancels deferred work and callouts,
disables the vendor controller, then releases the modem memory grant and PHY
clock request. If the vendor controller refuses to stop, the port retains
its clock and RAM ownership and records the error.

The controller requests 100000 Hz with
`SystemPeriphClockSet(ESP32_PCLK_MODEM_TIMER, 100000U)`. Peripheral clock 0
remains APB. Clock 1 is the modem timer. The C6 clock code selects
40 MHz divided by 400 on revision 0.0 and 500 kHz divided by 5 on later
revisions. This leaves the MCU RTC and LF oscillator selection unchanged.


## C6 controller memory

The C6 controller uses the existing `g_BtHciCtlrMemPool` descriptor.
Its fixed block layout requires 27120 bytes aligned on eight bytes in
modem-accessible SRAM. `BtHciCtlrMemPoolSizeNeeded()` reports the size.
A larger application pool grants the modem only the bytes used by the controller.

The MAC fetches the schedule and packet buffers directly from SRAM. On a
direct boot with the reset access policy, System Core assigns the modem
(master 4) to REE0 and grants read and write access to the static controller
pool through HP_APM region 1. The grant excludes executable code, allocator
metadata and the application stack. Region 0 and the access filters remain
enabled. See ESP32-C6 Technical Reference Manual, chapter 16.

Controller 898f73c uses CPU stack buffers for LE Encrypt and address
resolution. The C6 managed BLE projects bind `r_ble_hw_encrypt_block`
through GNU ld `--wrap` in both configurations. The port copies the key
and input into a dedicated 48-byte area in the controller pool, calls the
archive AES routine, copies back the result on success and wipes the area.
The CPU stack remains outside the modem grant. Refresh existing IOcomposer
projects and clean both builds after updating the linker settings.

The port leaves an already unrestricted path alone. If REE0 or region 1
is occupied by an incompatible configuration, initialization fails with
`-16`. On a failed controller start the port releases its own grant.
Power cycle after programming to check the direct-boot settings.

## Install the radio files

From the IOsonata repository, run:

```sh
python3 Installer/install_esp32_ble.py
```

Add `--target esp32c3`, `--target esp32c5`, `--target esp32c6` or
`--target esp32c61` for a single chip. This uses
Python's standard library. The installer places the pinned radio archives,
ROM symbol maps and upstream notices under `../external/esp32-ble`. It
checks every file against the SHA-256 manifest and reuses matching installed
files. Builds after installation work offline. The package can also be
copied from another machine. The compiler is the normal xPack RISC-V GCC.

## Run on a board

1. Build the matching `lib/ioc` project under
   `RISCV/Espressif/ESP32C/ESP32C3`, `ESP32C5`, `ESP32C6` or `ESP32C61`.
2. Import the `ioc` directory of the example from the same target, for
   example `exemples/BleAdvertiser/ioc`, and select the same Debug or
   Release configuration.
3. Program the direct-boot `.bin` at flash offset zero using the same
   procedure as CoreClockTest. Open UART0 at **1000000 baud, 8N1** and
   reset. The C3 TX pin is GPIO21, the C6 TX pin is GPIO16 and the C61 and
   C5 TX pin is GPIO4 (RX GPIO5, external UART adapter, as the other C61
   and C5 examples).

On C6, UART0 uses interrupt mode with a 512-byte transmit FIFO. The
driver enables the TX FIFO empty interrupt when data remains queued.
No manual flush is needed.

### C3 peripheral and central tests

Build the C3 library, then `UartBleDemo` or `UartBleCentralDemo` in the same
configuration. UART0 is on GPIO21 (TX) and GPIO20 (RX) at 1000000 baud; the
connection LED is an external LED on GPIO6. Run the `UartBleDemo` steps of
[Generic C6 examples](#generic-c6-examples) and the C6 central test, with
the C3 pins. Start with the broadcaster test: it has not been confirmed on
a board either.

### C3 broadcaster test

1. Run `BleAdvertiser`. Remove power and reconnect the board. Expect
   `BleAdvertiser` on UART0. The LED output is GPIO6.
2. Start a fresh scan. Check for repeated nonconnectable advertising reports
   from `Advertising` with the configured 50 ms interval.
3. Remove power, clear the scan results and repeat. Check that new reports
   arrive without a debugger or a second reset.

### C6 peripheral test

Run `UartBleDemo` as described under [Generic C6 examples](#generic-c6-examples).
Complete three connect, write, notify and disconnect cycles, then power
cycle the C6 and repeat with a fresh scan.

If the test stalls, record the last UART line and the phone's connection
or GATT error. Keep the matching ELF for debugger inspection.

If initialization fails, record the complete UART output. For C6 error
`BT_HCI_CTLR_ERROR_CTLR_INIT` (2), the second number identifies the failure.

| Value | C6 startup stage |
| --- | --- |
| -2, -3 | Controller block pool or event storage exhausted |
| -5 | Interrupt installation failed |
| -6 | Controller timeout slots exhausted |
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

On C3, `BT_HCI_CTLR_ERROR_CTLR_INIT` covers initialization, PHY calibration,
VHCI registration and HCI Reset. `BT_HCI_CTLR_ERROR_CTLR_ENABLE` identifies
the enable step. Record both error numbers. The controller releases the
interrupt routes, modem clocks and PHY it acquired if startup fails.

On C6, a failed HCI Reset or a later host initialization failure releases
the interrupt routes, modem memory grant and PHY request acquired for startup.
This includes a failure to mount the bond store. Reset the chip before retrying
a partial start. The C6 port returns -17 on a restart attempt after
the port has shut it down.

### C61 tests

Run `BleAdvertiser`, then the `UartBleDemo` steps of
[Generic C6 examples](#generic-c6-examples) and the C6 central test with
the C61 pins. The connection LED is an external LED on GPIO6. The C61
central has no secure configurations: the bond store needs NVM, which is
not ported to the C61. Startup errors use the C6 table above.

### C5 tests

Run the C61 tests with the C5 projects. The button is the BOOT button on
GPIO28. Check the crystal setting in `board.h` first: -8 at startup means
the board crystal descriptor differs from the crystal the chip detected.

## C61 controller

The C61 controller archive is the same version as the C6 one (898f73c,
`esp32c6-bt-lib` `esp32c61/libble_app.a`). ESP-IDF v5.5.1 builds it from the
C6 sources, so `bt_osi_esp32c6.cpp` and `bt_hci_esp32c6.cpp` serve both
chips. The differences:

- The configuration has no `version_num` and the external table has no
  `_esp_reset_modem`. The archive reads the configuration magic at 104 and
  the table magic at 44 (C6: 112 and 48); `bt_osi_esp32c6.h` checks both.
- The random callback reads the synchronized RNG register at `0x600B2828`.
- System Core enables the C61 modem clocks: Bluetooth MAC, baseband and
  APB, ETM, modem security and timer, coexistence, analog I2C and the front
  end. The PHY calibration clocks stay on with the front end, as in
  ESP-IDF. The modem timer runs from the 40 MHz crystal divided to 100 kHz;
  there is no WIFIPWR path.
- The modem DMA window uses HP_APM region 1 and REE0 as on the C6. The C61
  register offsets are the same; whether the modem path is M1 on the C61 is
  to be confirmed on a board.
- The examples link `esp32c61.rom.ld`, `esp32c61.rom.phy.ld` and
  `esp32c61.rom.version.ld`. Most of the C61 PHY is in `libphy.a`, not in
  ROM, so images are larger than on the C6.
- The controller and PHY archives place about 24 KB of code in instruction
  RAM. The C61 linker script keeps 32 KiB for it.
- The archive moves two register blocks: the BLE RTC timer is at
  `0x600AD000` (C6 `0x600AE000`) and the AES engine at `0x600A9800`
  (C6 `0x600A9400`). It latches the BLE timer through bit 27 of
  `0x600A1928` before each read and searches the resolving list in
  hardware, where the C6 searches it in software. The
  [archive test](#c6-c61-and-c5-archive-test) runs the C61 archive with these
  registers.

## C5 controller

The C5 controller archive (`esp32c5-bt-lib` 74cfecd5) is controller 898f73c
too. Its configuration, function tables and radio registers are those of the
C61 archive, so the C5 uses the same glue and the C61 notes above apply,
with these differences:

- The C5 PHY archive has no combo mode entry: `phy_esp32.cpp` does not call
  `phy_init_param_set` on the C5, as ESP-IDF. The C5 calibration table has
  256 bytes.
- The crystal is 40 or 48 MHz. The chip records the one it detected in
  `PCR_SYSCLK_CONF` bits 30:24. The C5 radio refuses to start (-8) when the
  board crystal descriptor differs from it. The modem timer divider follows
  the crystal (480 for 48 MHz). ESP32-C5 modules carry a 48 MHz crystal, so
  the C5 Bluetooth examples set `MCU_OSC` or `MCUOSC` to 48 MHz in
  `board.h`.
- The modem DMA window covers SRAM up to `0x40860000` and the C5 APM
  masters (`0x03CE017F`). As on the C61, the modem path M1 is to be
  confirmed on a board.
- The baseband archive supplies the constant tone extension entries that
  the C61 controller archive holds as empty functions.
- The examples link `esp32c5.rom.ld`, `esp32c5.rom.phy.ld` and
  `esp32c5.rom.version.ld`. The images use 26.3 KB of the 32 KiB
  instruction RAM.

## Controller interface

Both targets use the generic host in `bt_app_hci.cpp` and the shared controller
implementation in `bt_hci_ctlr_esp32.cpp`. Both use the caller's generic
controller FIFO. Command responses go directly to the host receive handler,
including Reset before the application event loop starts. Other events and
ACL packets use the FIFO and `BtEvtQue()`. `BtHciCtlrCheckStatus()` retries
pending controller work and FIFO delivery after queue refusal.

The chip packet transports are `bt_hci_esp32c3.cpp` for VHCI and
`bt_hci_esp32c6.cpp` for the C6 vendor buffers. Both refuse an already
initialized controller before installing callbacks or changing its resources.
The shared controller checks the requested roles; each chip port checks its
own supported configuration.

On C3, startup requests the high-frequency clock, prepares the modem,
initializes `libbtdm_app.a`, calibrates the PHY and enables Bluetooth LE before
registering VHCI. The archive initializes the baseband during enable. The
controller allocates from `g_BtHciCtlrMemPool`, using up to 32 KiB, and routes
MAC and baseband interrupts to CPU inputs 16 and 17 when requested by the
archive. `BtHciCtlrMemPoolSizeNeeded()` reports the peak used or the size a
failed allocation needed. The role sets the controller features: scanning
for the observer and central roles; connection, link encryption, channel
assessment and LE Ping when the configuration has links. The controller
counts one activity for the advertising set, one for scanning or initiating
and one per link, ten at most. Periodic-advertising configurations are
rejected. The memory a configuration with links needs has not been
measured on a board; a short pool is reported with the size needed.

The C3 port completes startup requests on the calling stack and queues radio
work through `BtEvtQue()`. During synchronous commands, including Reset, it
services pending controller work until the reply arrives or the bounded wait
expires. Dispatch runs the link scheduler after each controller message and
limits one dispatch to the five-message queue capacity. No controller thread
is created.

On C6, `BtHciCtlrStart()` configures the controller archive from
`BtHciCtlrCfg_t`. `bt_osi_esp32c6.cpp` supplies the OS interface (OSI) callbacks
required by Espressif's `libble_app.a`. It registers the interrupt handlers,
assigns blocks from the controller pool and posts deferred events through
`BtEvtQue()`. The task creation callback runs the one-time PHY and HCI setup.
It creates no task or stack. The application uses the normal IOsonata event
loop.

The C6 port sets `conn_rsv_cnt` to the configured link count. Controller
898f73c returns a reserved connection record directly to its free list.
It queues the release of an unreserved record after reporting disconnect.
With two links and only one reserved record, the next connectable advertising
enable can return 0x07 while the second record is waiting for release.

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
packet ownership, burst limits and queue retries. The C3 tests run the
controller and PHY code with simulated registers and vendor callbacks.
They exercise a cold start, startup failures, scheduler ordering between
messages, deferred radio work and shutdown. Both controller tests verify use of a
caller-provided receive FIFO and retry after queue refusal. The C6 application
test injects three connections, reads the GAP device name via ATT over ACL on
each link and checks that disconnect restarts
advertising. These tests simulate the controller replies.

## C6, C61 and C5 archive test

Install the C6, C61 and C5 radio files above. With xPack RISC-V GCC and
`qemu-riscv32` on PATH, run from the repository root

```sh
python3 tests/test_esp32c6_startup_clock.py
python3 tests/esp32/run_c6_ble_archive.py
```

`run_c6_ble_archive.py` runs the three chips; pass `ESP32C6`, `ESP32C61` or
`ESP32C5` to run only those.

The first test checks both C6 modem timer sources, APB isolation and clock
restoration. It also checks the modem SRAM bounds, rejection of a busy
access mode and release of the memory grant. The second runs the installed controller archive with simulated registers, interrupts
and baseband functions. It tests a stopped RNG and a changing low byte through
the production random callback. It checks startup, Reset Command
Complete, an unsupported vendor command, extended advertising parameters
and data, pool reuse, event cancellation and retry after queue refusal.
For zero, one and two links it runs five broadcast cycles and checks that
connectable advertising is refused when no slot is available. With one or
two links it releases one record and immediately enables connectable
advertising five times. The two-link test keeps the other record occupied.
It also drives the RTC interrupt
through the installed controller handler and checks rearming, cancellation,
slot reuse and deferred dispatch. Shutdown is checked with pending work and an
active callout: the archive must be disabled and deinitialized before the
port releases its resources; repeated shutdown must be harmless.
Each successful enable checks the addresses of all three advertising descriptors
against the configured SRAM range and models their completion before
raising the schedule-end interrupt. It also injects a separate MAC status
bit and verifies acknowledgement by the handler installed for source 4.
It cannot test radio timing, actual interrupt delivery or transmitted packets.

The C61 runs build the same test with `-DESP32C61` against
`esp32c61/libble_app.a`. They use the C61 RTC timer, AES and RNG registers
and the C61 CPU clock value, and check that the front end and PHY
calibration clocks stay on while the controller runs. A second emulator
thread clears the timer latch bit as the hardware does. The resolving list
engine reports a finished search with no match, as the test list is empty.
Each of these parts was checked to fail the run when replaced by its C6
value or removed. The model does not check the resolving list search with
entries.

The C5 runs use the same model against `esp32c5/libble_app.a`, with the C5
detected crystal in the PCR register. They also check that a board crystal
descriptor that differs from the detected crystal stops the start before any
radio clock is enabled. The constant tone extension baseband entries are
empty functions in the test.

## December 17, 2026 correction checks

| Check | Result |
| --- | --- |
| C3/C5/C6 managed project names and internal source links | PASS |
| C3/C6 changed production files, RISC-V GCC 15.2, Debug and Release options | 24 compilation checks PASS |
| C3/C6 HCI and application host tests, C6 central and bonding | PASS; bonding also passes `buffers`, `mask` and `busy` |
| C6 actual controller archive under RV32 QEMU | All six configurations PASS, including ownership refusal and shutdown |
| C3/C6 clock and secure RNG models | PASS |
| Generic H4 controller host tests | PASS |

Host Bluetooth tests used AddressSanitizer and UndefinedBehaviorSanitizer;
leak detection was disabled for the execution environment. The target checks
compiled the affected files using include paths from the managed projects.
An Eclipse managed build and board tests were not run for this correction.
C3 cold-boot advertising and C6 advertising, connection, bonding and shutdown
still require board validation after these changes.
