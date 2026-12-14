# ESP32-C6 NvmDemo

The managed project links the shared [NvmDemo](../../../../../../exemples/storage/nvm_demo.cpp).
It uses unencrypted direct-boot flash and the C6 library. No BLE stack is required.

**Each run erases and rewrites NVM1.** Use this layout only on boards with
flash offsets `0x1FA000` through `0x1FBFFF` reserved for this test.
The [C6 linker script](../../../ldscript/gcc_esp32c6.ld) maps these two sectors at
`0x421FA000`. The adjacent bond store starts at offset `0x1FC000` and
is outside the test device.

1. Build the ESP32C6 library and NvmDemo in the same IOcomposer configuration.
2. Program the direct-boot binary at offset zero without erasing the entire chip.
3. Open UART0 at 1,000,000 baud, 8N1, no flow control. GPIO16 is TX and GPIO17 is RX.
4. Check for `Test region 0x421FA000, 8192 bytes` and a PASS for all 128 bytes.
5. Power off and back on without reflashing. Check for
   `Before writing: found all 128 bytes of the test pattern in memory.`
   followed by another PASS. The pattern spans the sector boundary.

After a successful run the C6 repeats the initial read result and the
write verification every five seconds. If the USB serial adapter reconnects
late, reopen the terminal without resetting the board. The repeated messages
use the saved result from this boot. Resetting starts another erase and write.
