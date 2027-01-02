# nRF7120 DK Bluetooth LE

The nRF7120 and nRF7120E run the IOsonata HCI host and Nordic SoftDevice
Controller (SDC) on the application core. The application links the controller,
MPSL and the common front-end module library into its firmware. No separate
SoftDevice image is required. Only UartBleTaktOS uses an RTOS. BleOta
runs with DfuBoot for signed firmware updates.

## Build

1. In IOcomposer, import the [library](../../lib/ioc/) and the example's
   `ioc` directory. Select Debug or Release in both projects.
2. The projects select `NRF7120E_XXAA`. For nRF7120, change that symbol to
   `NRF7120_XXAA` in both the C and C++ settings of the library and the
   application. Keep `NRF_APPLICATION` and `NRFXLIB_SDC` in the BLE projects.
3. For UartBleTaktOS, check out [TaktOS](https://github.com/IOsonata/TaktOS)
   alongside IOsonata. Import `TaktOS/ARM/cm33/ioc`. Build `Debug_FPU` for
   Debug or `Release_FPU` for Release to produce `libTaktOS_M33.a`.
4. Clean-build the IOsonata library, then the example. The BLE projects use
   the `nrf71/hard-float` archives under `external/sdk-nrfxlib`. For BleOta,
   follow the [DfuBoot and signing instructions](../BleOta/).
5. For examples with a console, open the first DK virtual COM port at
   1000000 baud, 8N1, no flow control. UARTE20 uses P1.00 for TX and P1.01
   for RX. Flash and reset the board. DfuBoot recovery uses 115200 baud.

## Board checks

| Example | Check |
|---|---|
| [BleAdvertiser](ioc/) | LED1 indicates startup and LED2 indicates successful BLE initialization. Scan for `Advertising` and check that the four-byte manufacturer counter advances every second. |
| [BleCentralScanDemo](../BleCentralScanDemo/ioc/) | Confirm the UART lists the advertiser address, RSSI and name. |
| [UartBleDemo](../UartBleDemo/ioc/) | Connect to `UARTDemo`. Subscribe to the UART notifications. Check data from the DK UART to BLE and writes from BLE to the DK UART. |
| [UartBleCentralDemo](../UartBleCentralDemo/ioc/) | Run the peripheral on another board. Verify automatic discovery of `UARTDemo`, traffic in both directions and recovery after a disconnect. |
| [BlePeriodicAdvertiser](../BlePeriodicAdvertiser/ioc/) | Check for `Periodic train running`. The advertiser name is `IOsonata PADV`. |
| [BlePeriodicSync](../BlePeriodicSync/ioc/) | Check for synchronization and increasing counters. Power cycle the advertiser and check for automatic synchronization again. |
| [BleSecurityDemo](../BleSecurityDemo/ioc/) | Connect to `BLESec`. Compare the six digits on both devices. Type `y` to accept a match or `n` to reject. Check for `BLE link secured`, exchange UART data, power cycle and verify encrypted reconnection. Ctrl-] lists the saved bonds. |
| [BleTestDut](../BleTestDut/ioc/) | Wait for `DUT READY` on the UART. Scan for `IOsonataDUT` and run the periodic advertising commands below. |
| [UartBleTaktOS](../UartBleTaktOS/ioc/) | Connect to `UARTTaktOS`. Enable UART notifications and send data in both directions. Disconnect, reconnect and repeat. |
| [BleOta](../BleOta/) | Connect to `IOsonataOTA`. Upload a signed update over SMP, restart and check the running version. |

The security example uses the existing IOsonata bond store and NvmRecord
in NVM0, `0x002BD000` through `0x002BFFFF`. The [MRAM examples](../../../../../../docs/nvm-user-guide.md#nrf7120-dk-mram)
use the same space. Running them or erasing the entire device can destroy the
saved bonds.

## BleTestDut

Use a test board. The DUT accepts numeric comparisons automatically.
Send each command on a separate line. The first two advertising commands
select nonconnectable extended advertising for the periodic train.

```text
status
adv mode nonconn
adv ext 48
padv init
padv data 0102
padv start
padv stop
pawr init
pawr data 0 4142
pawr start
pawr stop
```

Check that both `DUT PADV` and `DUT PAWR` report `running=1` after start
and `running=0` after stop. To check reception, pause before each stop and
use a second device. PAwR uses four 25 ms subevents with four response
slots per subevent.

## Radio resources

MPSL uses RADIO_0, TIMER10, GRTC group 3 (compare channels 7 through 11)
and SWI00. Keep timer device numbers 3 and 5 free. Connection timeouts use
device 1. The periodic advertiser uses device 2. MPSL takes over clock
requests after startup. CLOCK_POWER and LFRC both dispatch to its clock
handler. The DK uses the 32.768 kHz crystal by default.

Reserve P0.05 for the antenna switch and P0.09 for its supply. During radio
events MPSL takes control of P0.05 and the driver disables MRAM automatic
power down. The final release restores the MRAM setting and GPIO control.

## Validation

Build all ten BLE examples and DfuBoot in Debug and Release. Run the tests
from the repository root with Python 3, Unicorn 2, pyelftools and cryptography.
The update test also uses imgtool, cbor2 and `arm-none-eabi-objcopy`.
For nRF7120 builds, use `--part nrf7120` in both commands.

```sh
python3 tests/nordic/run_nrf71_ble.py --part nrf7120e
python3 tests/nordic/run_nrf71_ota.py --part nrf7120e
```

Managed builds and register tests passed on both variants with nrfx 4.7.1
(`5822caf`), sdk-nrfxlib `17f4b2d` and TaktOS `de7fea4`. The Cortex-M33
model runs the linked SDC and MPSL up to AppRun or the first TaktOS context
switch. It checks the DUT commands after UART reception and passes SMP
requests to the server after BLE reassembly. It supplies oscillator events,
crypto peripheral responses and immediate NVM timeslot grants. The board
checks above, RF timing and bond persistence across a power cycle are pending.
