# ESP32-C6 NvmRecordDemo

This project runs the [generic NvmRecord example](../../../../../../exemples/storage/nvm_record_demo.cpp)
on the two NVM1 sectors at flash offsets `0x1FA000` through `0x1FBFFF`.
It replaces any raw NvmDemo pattern. NVM0 bond storage starts at `0x1FC000`.

1. Build the ESP32C6 library and NvmRecordDemo in `Release`.
2. Program the unencrypted direct-boot binary at offset zero without erasing
   the entire chip.
3. Open UART0 at 1000000 baud, 8N1, no flow control. GPIO16 is TX and GPIO17
   is RX. Check for `NvmRecord test region 0x421FA000, 8192 bytes`.
4. Follow the [power-cycle check](../../../../../../docs/nvm-user-guide.md#nvmrecord-hardware-test).
   SysLog prints once per boot. Keep UART open across the power cycle.
   If the adapter disconnects, reopen the terminal and press reset.

## Hardware result

The ESP32-C6 passed the 48-update test in the 8 KiB NVM1 region at
`0x421FA000`. After a power cycle both 168-byte records matched and ID 3
remained absent. A subsequent run of `NvmRecordDemo` verified the saved
values and deletion without writing new records.

```text
NvmRecord test region 0x421FA000, 8192 bytes
Checking saved NVM records without updating them.
PASS: verified both 168-byte records and the deleted ID.
```
