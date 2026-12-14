# ESP32-C3 and ESP32-C6 Bluetooth radio bring-up

`BleRadioTest` uses the normal IOsonata reset entry, UART and Eclipse managed
projects. It prints the Espressif controller and PHY versions, runs full RF calibration from
the chip-specific default table, and initializes the Bluetooth baseband.
It then calls the generic `BtAppInit()` for a broadcaster named IOsonata.
Reset the board between runs.

**Cold boot is incomplete.** PHY calibration does not initialize the
Espressif link layer. The pinned C3 controller uses `btdm_controller_task`
and the C6 uses `r_ble_ll_task`. Their normal entry points wait for work
inside the task. Calling either from an application event would block
the shared event loop. No task or scheduler is installed by this port.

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

The line `RF calibration and Bluetooth baseband initialization returned`
only reports PHY progress. On a bare board the next step is expected to
fail until the link layer can be started. The test prints the error and
value from `BtHciCtlrErrorGet()` and `BtHciCtlrErrorValueGet()`.

- C3 checks `btdm_controller_is_enabled()` before registering VHCI.
  A disabled controller reports `BT_HCI_CTLR_ERROR_CTLR_ENABLE`.
- C6 checks `r_ble_ll_ctrl_is_inited_check()` before installing callbacks.
  An uninitialized controller reports `BT_HCI_CTLR_ERROR_CTLR_INIT`.
  Registering callbacks without the transport storage would dereference
  an uninitialized pointer.

After successful initialization, `AppRun()` handles application events.
Confirm advertising with a separate scanner. A successful return from
`BtAppInit()` alone does not establish on-air operation.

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
