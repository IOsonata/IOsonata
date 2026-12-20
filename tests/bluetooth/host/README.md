# Bluetooth host tests

This directory contains controller-free tests for the generic IOsonata Bluetooth host.
The tests compile the production sources directly with the desktop C++ compiler; they
do not replace protocol code with a second test implementation.

## Run

From the repository root:

```sh
make -C tests/bluetooth/host
```

The default build enables AddressSanitizer and UndefinedBehaviorSanitizer. To use a
compiler without sanitizer support:

```sh
make -C tests/bluetooth/host SANITIZERS=
```

## Current coverage

`bt_adv_uuid_test.cpp` verifies:

- legacy versus extended advertising selection;
- AD record insertion, replacement and removal;
- complete and shortened local-name encoding;
- bounded decoding of malformed AD records;
- manufacturer-specific data decoding;
- 128-bit custom UUID extraction and reconstruction;
- standard 16-bit service UUID list encoding;
- complete legacy advertising encoding;
- legacy scan-response placement;
- automatic extended-advertising fallback without name truncation.

`bt_hci_flow_test.cpp` verifies:

- HCI command framing and invalid command parameters;
- command-complete and command-status credit updates;
- ACL credit consumption and completed-packet replenishment;
- outgoing ACL fragmentation and insufficient-credit rejection;
- single-link and interleaved multi-link ACL reassembly;
- orphan and oversized continuation handling;
- bounded malformed legacy and extended advertising events.

`bt_l2cap_signal_test.cpp` verifies:

- unknown and truncated signaling command rejection;
- connection parameter update validation, acceptance and response callbacks;
- LE credit-based connection request and response construction;
- flow-control credit acceptance and invalid-CID rejection;
- disconnection request and response handling;
- unsupported enhanced credit-based connection rejection;
- credit-based reconfiguration requests and response callbacks;
- multiple commands in one signaling PDU;
- bounded response construction when input would generate more responses than fit.

## Additional implemented coverage

The suite has expanded beyond the three groups above. The current
[Makefile](Makefile) is the authoritative list of executed tests.

- ATT database sizing, server requests, client transactions and adversarial
  input: `bt_att_*_test.cpp`.
- GATT services, per-link CCCDs, security checks and TX completion:
  `bt_gatt_*_test.cpp`.
- Connection-aware write and TX callbacks through the real ATT, GATT and peer
  code: `bt_gatt_conn_callback_test.cpp`. Two links exercise standard/custom
  UUIDs, new callback preference, legacy fallback, queued writes, notification
  fragmentation, indication confirmation and disconnect isolation.
- Nordic write callback dispatch and long-write assembly in Debug and Release:
  `bt_gatt_conn_port_test.py`. WBA write callback preference and offset handling:
  `../../stm32wba/run_gatt_uuid.py`. These compile production functions with
  test vendor events; they do not validate SDK integration or radio behavior.
- Peer pools, application multi-link behavior and selected Nordic startup
  paths: `bt_peer_pool_test.cpp`, `bt_app_*_test.cpp`.
- SMP key distribution and signing counters: `bt_smp_keydist_test.cpp` and
  `bt_smp_sign_counter_test.cpp`; SoftDevice LESC adapter checks:
  `bt_lesc_sd_test.cpp`.
- Periodic advertising, synchronization and encrypted advertising data,
  including GAP Encrypted Data Key Material registration and authorization:
  `bt_padv_hci_test.cpp`, `bt_psync_test.cpp`, `bt_ead_test.cpp`,
  `bt_gap_gatt_init_test.cpp`.
- Crypto engines the controller serves over HCI, LE Encrypt and LE Rand and
  the I-SYST vendor commands: `bt_crypto_ctlr_test.cpp`.
- Controller initialization, HCI USB and GATT-backed transport:
  `bt_hci_ctlr_*_test.cpp`, `bt_hci_usb_test.cpp`, `bt_intrf_test.cpp`.
- HCI UART (H4) framing, packet order, flush and command waits, including a
  command sent from a packet handler: `bt_hci_uart_test.cpp`.
- The controller port of the host for a controller behind an H4 link, over
  the UART transport: reset at start, command round trips, ACL send, receive
  through the work queue and its retry from the status check:
  `bt_hci_h4_ctlr_test.cpp`.
- The host status check paces its once a second link checks from the
  millisecond clock when there is one: `bt_status_queue_test.py`.

These are software checks with test controllers or port stubs, not a claim of
complete protocol coverage or hardware qualification. The separate
[compliance suite](../compliance/README.md) includes dual-host ATT and SMP
scenarios. For application setup, see the
[Bluetooth User Guide](../../../docs/bluetooth-user-guide.md).

Host tests must remain independent of an RTOS. Scheduling tests should override only
the existing wait/notify hooks when an execution model needs to be exercised.

### Private Bluetooth implementation state

`bt_app_private_test.py` checks the changed state boundary for nRF52 SoftDevice,
nRF54 BM, Nordic SDC, nRF91 HCI and STM32WBA in Debug and Release modes. It compiles
production private-state operations with the common peer hooks, checks that the
state has no exported symbol, and exercises failed scan starts, retries and
controller-stop transitions. The test extracts these definitions to run without
vendor SDKs; it is not a complete target build or a hardware test.

Run it separately with `python3 bt_app_private_test.py`, or through `make test`.
The HCI tests check advertising commands and that termination state is updated
before the existing timeout callback. Target Debug/Release builds and hardware
advertising, connection and security tests are still required for release.
