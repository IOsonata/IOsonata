# NVM User Guide

`Nvm` provides byte-addressed non-volatile storage through a supplied
`DeviceIntrf`. The same driver uses SPI/I2C memory or the MCU's internal
memory through `NvmMcuIntrf`. Geometry and commands are configuration data.
See [NVM architecture](architecture/nvm.md) for implementation boundaries.

**0.13 naming change:** The MCU internal-memory interface is now
`NvmMcuIntrf` (header `storage/nvm_mcu_intrf.h`). Replace the former
`NvmIntrf` class and header references in applications. MCU-memory
arbitration functions and related data types use the `NvmMcuIntrf` prefix.
The generic `Nvm`, `DeviceIntrf`, and `NvmDiskIO` APIs are unchanged.

## Choose the interface and example

| Use | Starting point | What to configure |
|---|---|---|
| Internal memory | [nvm_demo.cpp](../exemples/storage/nvm_demo.cpp), medium 0 | MCU library, reserved region, controller interface |
| Serial NOR | Same demo, medium 1 | SPI pins, chip select, geometry and commands |
| I2C EEPROM | Same demo, medium 2 | I2C address, geometry and write delay |
| Records by ID | [NvmRecordDemo](../exemples/storage/nvm_record_demo.cpp) | [Dedicated NVM region and record sizes](#nvm-records) |
| Block storage | [nvm_diskio_test.cpp](../exemples/storage/nvm_diskio_test.cpp) | NvmDiskIO sector geometry and cache |
| USB disk on internal memory | [usb_msc_flashdisk.cpp](../exemples/usb/usb_msc_flashdisk.cpp) | Linker region, NvmDiskIO and UsbdMsc |
| littlefs integration | [nvm_littlefs_test.cpp](../exemples/storage/nvm_littlefs_test.cpp) | External littlefs, block callbacks and buffers |
| Generic driver tests | [nvm_test.cpp](../exemples/storage/nvm_test.cpp) | Desktop compiler and supplied mock interfaces |

The standalone demo selects its medium with `NVM_DEMO_MEDIUM` and runs in polling mode. The separate [BLE NVM test](../exemples/bluetooth/ble_nvm_test.cpp)
uses the nRF52832 `BleNvmStressTest/ioc` project. Build `Release_SDC` or `Release`
for UART output; `Debug_SDC` or `Debug` use semihosting. `Debug`/`Release` use
Nordic S132 SoftDevice and require the matching SoftDevice image programmed
before running. The SoftDevice application uses its own
`BleNvmStressTest/src/gcc_nrf52832_xxaa_s132_nvmstress.ld` linker script,
not a shared MCU linker script, reserving NVM1 at
`0x0007C000` while retaining the bootloader settings page at `0x0007F000`.
This is a destructive test layout, not a DFU-safe memory map: an installed
bootloader may occupy `0x0007C000` even though its settings page is elsewhere.
Verify the actual bootloader region before flashing/running this application;
use a test device without overlapping bootloader firmware.
The SDC configuration uses NVM1 at `0x0007F000`. Both configurations erase
one NVM1 sector eight times and verify 64 records per round; the test is
destructive within its reserved NVM1 region.

Scan for `BleNvmStress`. The manufacturer-specific advertising field (`0xFF`,
company ID `0x0177`) contains a little-endian 32-bit counter in bytes 2-5.
Advertising runs at 50 ms intervals with a 1000 ms duration. As in the
`BleAdvertiser` example, `BtAppAdvTimeoutHandler()` increments the counter,
updates the manufacturer data, and restarts advertising when each duration
expires. There is **no separate timer**.

The example sets `CentralDevMax = 1`, matching the existing `BleAdvertiser`
configuration. The nRF52 SoftDevice port currently configures its GAP connection
resources from this field; leaving both connection limits at zero can cause
`BtAppStackInit` to reject its BLE configuration before advertising starts.
This is a port configuration requirement, not an assertion that the broadcaster
will establish a connection.

The NVM test waits until the first advertising-duration callback before
starting destructive operations, then erases and verifies 64 records per
round for eight rounds (512 records total). It reports the verified-record
count on UART and checks for at least one additional advertising-duration
callback *during* the NVM workload. If advertising does not progress,
the test fails rather than reporting an unsupported coexistence result.
Observe the counter advancing in nRF Connect Desktop during the NVM test
and continuing after PASS. The callback demonstrates that the controller
continued its advertising-duration lifecycle; verifying each transmitted
advertising event still requires an independent receiver/sniffer.
Supplied `NvmDemo/ioc` projects include STM32L476, LPC54628, [nRF7120](../ARM/Nordic/nRF71/nRF7120x/exemples/NvmDemo/), nRF9160,
nRF91x1, RA4M1, [Pico and Pico 2](../ARM/RPI/README.md#flash-storage) and [ESP32-C6](../RISCV/Espressif/ESP32C/ESP32C6/exemples/NvmDemo/). Inspect each project's linked source and medium selection:
the RA4M1 project uses [data_nvm_demo.cpp](../exemples/storage/data_nvm_demo.cpp)
for data flash, while other projects may use the shared demo or target-specific
setup. A matching project name does not imply the same physical memory.

The hardware demo writes scratch storage. Its internal-memory mode defaults
to NVM1 and fails if the selected linker region is absent. The nRF7120 DK
uses [separate test areas in NVM0](#nrf7120-dk-mram).
Never run the destructive checks against NVM0 bond storage or program flash.

Build the MCU library and application with matching target/stack settings.
Use [Getting Started](getting-started.md) for the IOcomposer workflow.

## Geometry and addressing

For MCU memory, initialize the reserved region with `NvmMcuCfgInit(cfg, RegionNo)`,
then initialize the controller interface and call `Nvm::Init(cfg, &interface)`.

For a sector disk on reserved internal flash, initialize `NvmMcuIntrf`
and `Nvm` using the existing configuration API, then call `NvmDiskIO::Init()`.
No dedicated MCU-disk helper header is required. The caller owns the interface,
NVM driver, disk adapter and any erase-unit scratch buffer for their entire use. For 512-byte logical sectors on a
4096-byte erase-page device, pass a separate aligned 4096-byte scratch
buffer. Enable the optional write-cache parameter to coalesce writes to
the same erase page until Commit() or a write to another erase page.
One caller-owned erase page is used; there is no multi-page cache.
Unrelated page reads bypass write-cache eviction. Commit() returns false
on flash write failure; MSC invokes it before acknowledging completed writes.
The storage initialization does not format, mount, erase or initialize USB MSC.
The interface, NVM object and any asynchronous buffers must outlive operations.
External memory may also use `Nvm::Init(cfg, &interface, regionOffset, regionSize)`
to select a smaller area of an otherwise dedicated memory chip.

| Field | Meaning |
|---|---|
| `DevNo` | Interface selector: for example SPI chip-select index or I2C address |
| `BaseAddr` | Reserved MCU region's mapped address; normally zero for a serial chip |
| `TotalSize` | Capacity allocated to this Nvm device, not the MCU's program flash |
| `EraseSize` | Erase unit; zero for a medium that overwrites directly |
| `SectorSize` | Logical sector size, if supplied |
| `PageSize` | Programming boundary / maximum configured chunk size |
| `WriteGran` | Required write alignment and length granularity; zero defaults to one |
| `AddrSize` | Address bytes; current implementation supports one through four |
| `RdCmd`, `WrCmd` | Command and dummy-cycle settings |
| `WriteDelayUs` | Settling delay for a medium without a busy-status protocol |
| `bIntEn` | NVM operation mode, independent of the interface's transfer mode |

The addressed location is:

`BaseAddr + regionOffset + operationOffset`

`Read()`, `Write()` and `Erase()` offsets are relative to the configured
region. A zero region size means the remainder of the configured device,
not an empty region. Reject an absent linker region before initialization.

Use `NvmMcuCfgInit(cfg, RegionNo)` to fill the complete configuration for a
linker-reserved MCU NVM region. It returns `false` if that region is absent,
outside the MCU memory controller's address range, or incorrectly aligned.
For a separately reserved allocation, such as a DFU upload slot,
`NvmMcuCfgInit(cfg, BaseAddr, Size)` provides the same geometry and range
checks without misidentifying the allocation as NVM0/NVM1.
The function clears the config before filling it. On nRF71 even an explicit
allocation must fit inside a linker-reserved NVM region. Both nRF54L RRAM
and nRF71 MRAM overwrite without an erase step.

### nRF7120 DK MRAM

The [application linker script](../ARM/Nordic/nRF71/ldscript/gcc_nrf7120_xxaa.ld)
reserves 12 KiB for NVM0 at `0x002BD000`. Use `NvmMcuCfgInit(cfg, 0)`.
Reads accept byte offsets. Writes require a 16-byte aligned offset and
length. `Nvm::Erase()` leaves the data unchanged. To clear a range, write
`0xFF` bytes to it.

[BleOta](../ARM/Nordic/nRF71/nRF7120x/exemples/BleOta/) reserves NVM1 for
the incoming image in slot 1. A firmware update preserves NVM0.

**Both demos overwrite test data.** Use a board with these areas free.
Build the library and the selected application with the same IOcomposer
configuration. Open the first virtual COM port at 1000000 baud, 8N1.

| Project | Reserved test area | Check after cycling power without reflashing |
|---|---|---|
| [NvmDemo](../ARM/Nordic/nRF71/nRF7120x/exemples/NvmDemo/ioc/) | `0x002BFE00` through `0x002BFFFF` | The initial read finds all 128 pattern bytes before the next write. |
| [NvmRecordDemo](../ARM/Nordic/nRF71/nRF7120x/exemples/NvmRecordDemo/ioc/) | `0x002BD000` through `0x002BEFFF` | Both 168-byte records and the deleted ID verify without repeating the 48 updates. |

After building both projects in Debug and Release, run
`python3 tests/nordic/run_nrf71_nvm.py` with Unicorn 2 and pyelftools.
The model carries MRAM contents across resets. Physical retention requires
the power-cycle check above.

For external memory, use the actual part's geometry and supported protocol.
The generic serial-NOR erase path currently selects 4 KiB, 32 KiB or 64 KiB
commands. A valid-looking geometry alone does not add another command set.
The address frame is currently 32 bits even though public offsets are 64 bits.

If no write-protect pin is used, set its port and pin to -1; an all-zero
configuration would identify GPIO 0 instead.

## Reserve internal storage with the linker

Carve storage out of the application's FLASH allocation, including any
bootloader, stack image, DFU and bond-store reservations. A `NOLOAD` section
alone does not shrink an overlapping FLASH region.

The project linker script supplies `__start_nvm0` and `__stop_nvm0`
(and optionally the corresponding `nvm1` symbols). The section pattern is:

```ld
nvm0 (NOLOAD) :
{
	__start_nvm0 = .;
	KEEP(*(nvm0))
	. = ORIGIN(NVM0) + LENGTH(NVM0);
	__stop_nvm0 = .;
} > NVM0
```

This belongs inside `SECTIONS`; define a non-overlapping `NVM0` entry in
`MEMORY` using the selected target's addresses. See
[nvm_region.h](../include/storage/nvm_region.h). Check the final map file.

`NvmMcuCfgInit(cfg, 0)` reads those linker symbols and checks the reserved
region against the MCU's physical geometry. Missing or invalid bounds cause
initialization to fail. Only the reserved address and capacity are placed in
`NvmCfg_t`; no other program flash is exposed to the Nvm device.

The following polling setup uses a linker region as the entire NVM device
window. It avoids treating a mapped STM32 address as an offset a second time:

```cpp
#include "storage/nvm.h"
#include "storage/nvm_mcu_intrf.h"
#include "storage/nvm_region.h"

static NvmMcuIntrf s_MemoryInterface;
static Nvm s_Memory;

static bool StorageInit()
{
	NvmCfg_t cfg = {};

	if (NvmMcuCfgInit(cfg, 0) == false)
	{
		return false;
	}
	if (s_MemoryInterface.Init() == false)
	{
		return false;
	}
	return s_Memory.Init(cfg, &s_MemoryInterface);
}
```

Align the reserved region to the target's erase and write requirements.
`NvmMcuIntrf` wraps the port's single controller interface; declaring another
wrapper does not create an independent controller or callback registration.

## DiskIO initialization

An MCU internal-memory disk uses `Nvm::Init()` and `NvmDiskIO::Init()`.
`NvmMcuCfgInit()` fills the geometry, address and size from the
linker-reserved NVM region:

```cpp
#include "storage/diskio_nvm.h"
#include "storage/nvm_mcu_intrf.h"
#include "storage/nvm_region.h"

static NvmMcuIntrf s_NvmMcuIntrf;
static Nvm s_Nvm;
static NvmDiskIO s_Disk;

// At function entry:
NvmCfg_t cfg = {};

if (!NvmMcuCfgInit(cfg, 1) || !s_NvmMcuIntrf.Init() ||
	!s_Nvm.Init(cfg, &s_NvmMcuIntrf) || !s_Disk.Init(s_Nvm))
{
	return false;
}
```

The reserved region is presented to `Nvm` as configured memory.
The linker must reserve a disjoint area with correct erase and write
alignment. External memory uses the same `Nvm` and `NvmDiskIO`
with an injected SPI, I2C, QSPI or OSPI interface. Mounting and formatting
are described in [Firmware FatFs volumes](#firmware-fatfs-volumes).
USB MSC uses the initialized `DiskIO` directly.

The disk's sector size is a whole number of physical erase units.
For a 4 KiB raw-flash medium, FatFs and USB MSC both use 4 KiB sectors.
Writing a raw-flash sector erases and programs that erase unit, with
no automatic wear levelling.

## Read, write, erase and synchronization

| Operation | Successful return | Meaning |
|---|---|---|
| `Read(offset, buffer, length)` | Requested byte count | Data copied to the destination |
| `Write(offset, data, length)` | Requested byte count | Completed in polling mode; accepted in deferred mode |
| `Erase(offset, length)` | Zero | Completed in polling mode; accepted in deferred mode |
| `Sync()` | Zero | Pending operation drained, with no unreported error |
| `IsBusy()` | Boolean | Advances deferred work and reports whether work remains |

Failures use negative errno values. Check exact byte counts, not only whether
a result is positive. A write splits at configured page boundaries but does
not automatically erase raw NOR flash. Erase the intended units first where
the medium requires it.

Write offsets and lengths must meet `WriteGran()`. For erase-capable media,
erase offsets and nonzero lengths must be multiples of `EraseSize()`.
On a no-erase medium, an in-range `Erase()` is a no-op; it does not fill
storage with 0xFF.

`MassErase()` is a whole-device command. It is refused for a restricted
window and unsupported for internal/address-only or no-erase media.
`SetWriteProtect()` also applies to the whole device and rejects a window.
Serial NOR protection uses configured status bits; its WP pin must not be
assumed to protect array contents directly.

## Deferred operations and buffer lifetime

There are two independent settings:

1. The interface's interrupt/DMA mode determines transport completion.
2. `NvmCfg_t::bIntEn` determines whether the NVM operation is completed in
   the call or advanced later.

The application owns interface callback setup. For an event-driven interface,
forward its events to the appropriate `Nvm::IntrfEvent()`, as
`MemIntrfEvtCB` does in the demo. NVM initialization does not replace the
interface callback or change its transfer mode.

A transport completion only ends that transfer. It does not prove the memory
finished programming or erasing. `IntrfEvent()` recognizes completion and
timeout events; TX-ready or FIFO-empty events are not medium completion.

After an accepted deferred write, keep the complete source buffer valid and
unchanged until the matching completion event or `Sync()` returns.
Continue calling `IsBusy()` from foreground work, or call `Sync()` where
blocking is appropriate. The next operation also drains prior work and can
report its error.

`IsBusy() == false` does not establish success: a failure observed while
advancing work is retained for `Sync()` or the next operation. The event
handler reports `NVM_EVT_WRITE_DONE`, `NVM_EVT_ERASE_DONE` or
`NVM_EVT_ERROR`, with region-relative offset, length and result.

Deferred mode is not a zero-latency guarantee. A step can issue a transport
transaction, poll status or incur the configured settling delay.
`pWaitCB` can abort a polling wait; polling budgets are iteration counts,
not milliseconds. Keep controller/radio completion processing able to run
while waiting. Drain work before replacing buffers or shutting down storage.

## Internal-memory ports and radio coexistence

Internal-memory implementations differ by MCU and memory type:

| Port | Memory |
|---|---|
| [Nordic](../ARM/Nordic/src/nvm_nrfx.cpp) | Flash, RRAM or MRAM, with stack arbitration where supported |
| [STM32 WBA/L4/H753](../ARM/ST/src/nvm_stm32.cpp) | Internal flash |
| [STM32L152](../ARM/ST/STM32L1xx/src/nvm_stm32l1xx.cpp) | True data EEPROM; byte overwrite, no erase step |
| [RP2040 and RP235x](../ARM/RPI/src/nvm_rp2.cpp) | Core 0 boot flash, 4-byte writes, 256-byte pages, 4 KiB erase |
| [ESP32-C6](../RISCV/Espressif/src/nvm_esp32c6.cpp) | Unencrypted boot flash, 4-byte writes, 256-byte pages, 4 KiB erase |
| [RA4M1](../ARM/Renesas/RA4/RA4M1/src/nvm_ra4m1.cpp) | Data flash; byte programming, explicit 1 KiB erase |
| [LPC546xx](../ARM/NXP/LPC546xx/src/nvm_lpc546xx.cpp) | Internal flash through IAP |

Use the geometry from the selected port; internal data EEPROM and data flash
are separate from application code flash. The code-flash linker example above
must not be copied unchanged to those media.

- Nordic selects internal-controller access, SoftDevice submission or an
  MPSL-timeslot route according to its build and active stack integration.
- The shared STM32 flash source supports WBA, L4 and H753. Its operations finish
  in the call; requesting interface interrupt mode does not make them
  asynchronously arbitrated.
- A declared arbiter hook does not prove every port uses it. Do not infer
  support for another MCU family from the generic header.

Keep the stack's arbiter installed while the radio owns scheduling. Do not
bypass it with raw flash-register writes. For Nordic testing,
`NvmMcuIntrfGetStat()` exposes direct, SoftDevice and timeslot counts plus
completion statistics. Record the route actually used with radio activity.

## NvmDiskIO and filesystems

`NvmDiskIO` adapts initialized NVM to `DiskIO` sectors:

```cpp
#include "storage/diskio_nvm.h"

static NvmDiskIO s_Disk;

static bool DiskInit(Nvm &memory)
{
	return s_Disk.Init(memory); // Or supply an explicit valid sector size.
}
```

The selected sector must divide the region and fit the DiskIO 16-bit
sector-size API. By default an erase-capable medium presents one or more
complete erase units per sector. Smaller logical sectors are supported
when a caller provides one complete erase unit of scratch memory:

```cpp
alignas(4) static uint8_t s_EraseWork[4096];
// Configure the NVM device first. The scratch size must match EraseSize().
bool ok = s_Disk.Init(s_Nvm, 512, s_EraseWork, sizeof(s_EraseWork));
```

Each 512-byte write reads the entire physical erase unit, patches the
requested portion, erases the full unit and writes it back. The scratch
must not alias the caller's sector input buffer. The disk's minimum erase
size remains 4096 bytes even when it presents 512-byte logical sectors.
The full region must contain complete physical erase units. Supply an
explicit sector size when the medium reports no logical sector.

`Nvm::Size()` is bytes; `DiskIO::GetSize()` is KiB.
`SectWrite()` erases when required, writes a complete sector and calls
`Sync()` before returning, so the caller can reuse its sector buffer.

Buffered DiskIO access has a separate cache. Supply static cache storage as
shown in the block test and flush it before expecting cached writes to reach
the medium. Filesystem sync/close must also drain its own buffers.
The void DiskIO erase methods cannot return an error to a filesystem; an
adapter that requires error propagation must account for that limitation.

littlefs and FatFs remain application dependencies. The littlefs example is
an integration test with simplified erase/sync callbacks, not a general
power-loss validation or production error-handling template.
`FlashDiskIO` remains available for existing applications; adding this
guide does not migrate them automatically to `NvmDiskIO`.

## NVM records

Use [NvmRecord](../include/storage/nvm_record.h) for small records identified by a 32-bit
ID. Give each store exclusive use of an initialized `Nvm` region. The caller
owns the memory object and serializes access. The store needs no heap and
performs all reads, writes, synchronization and erases through `Nvm`.

### Saving an application setting

This example stores a sample rate as a 32-bit unsigned integer. Call
`SettingsInit` once at startup with the application's initialized `Nvm`.
On the first boot the rate defaults to 100 Hz. Call `SaveRate` when the
user changes the setting. Call `ResetRate` to return to the default on
the next load.

```cpp
#include <errno.h>
#include "storage/nvm_record.h"

static NvmRecord s_Settings;
static const uint32_t s_RateId = 1;

int SettingsInit(Nvm *pMem)
{
	return s_Settings.Init(pMem);
}

int LoadRate(uint32_t &RateHz)
{
	uint32_t value;
	ssize_t n = s_Settings.Read(s_RateId, &value, sizeof(value));

	if (n == -ENOENT)
	{
		RateHz = 100;
		return 0;
	}
	if (n != (ssize_t)sizeof(value))
	{
		return n < 0 ? (int)n : -EINVAL;
	}

	RateHz = value;
	return 0;
}

int SaveRate(uint32_t RateHz)
{
	ssize_t n = s_Settings.Write(s_RateId, &RateHz, sizeof(RateHz));

	return n < 0 ? (int)n : 0;
}

int ResetRate()
{
	return s_Settings.Delete(s_RateId);
}
```

### Return values and recovery

| Call | Success | What to check |
|---|---|---|
| `Init(&mem)` | `0` | Use an exclusive region. Mounting can erase damaged sectors. If initialization fails, stop using the instance until initialization succeeds. |
| `Read(id, buf, len)` | Full stored length | Only the first `len` bytes fit. Check the returned length before using a fixed-size value. `-ENOENT` means missing or deleted. |
| `Write(id, data, len)` | `len` | `-ENOMEM` means the store cannot fit the update while retaining a spare sector. |
| `Delete(id)` | `0` | Deleting an absent ID succeeds without writing. |
| `Clear()` | `0` | Removes all IDs in this region. Use `Delete` for one setting. |

Record operations are synchronous. A write can include copying records
and erasing a sector. Schedule it outside interrupt handlers. If a read
failure prevents a scan from completing, resolve the memory error and
call `Init` again before making changes.

### Sizing the region

The defaults allow 2 to 16 whole sectors, 4, 8 or 16 byte programming units,
and values up to 192 bytes. ID `0xFFFFFFFE` is reserved. Budget one spare
sector and space in each sector for the aligned 24-byte sector header,
a 16-byte collection marker and a 16-byte header per record. Round each
record up to a programming unit. Records cannot cross a sector boundary.
Keep room for an update before its previous value becomes obsolete.

### Wear leveling and recovery

Writing the same value to an existing ID leaves the medium unchanged.
`NvmRecord` appends changed values and rotates the spare sector. It uses
sector generations to select the oldest sector that can accommodate the
update after collection. If necessary, it first moves long-lived values to
the spare so their sector can return to use.

During collection, `NvmRecord` copies the latest records and commits a
completion marker before erasing the source. On startup, `Init` checks the
marker to recover an interrupted collection. The application does not need
to track erase counts or move records itself.

### Using records in a project

The MCU library supplies [nvm_record.cpp](../src/storage/nvm_record.cpp).
Include `storage/nvm_record.h` and keep the initialized `Nvm` object alive
for as long as its `NvmRecord` instance is in use. Raw byte access through
`Nvm` needs no record instance.

On the ESP32-C6, `BleSecurityDemo` stores bonds in NVM0. `NvmRecordDemo`
uses NVM1. The two demos can run in succession without sharing records.
**NvmDemo erases NVM1**, so running it removes the record demo's test data.

Run `make -C tests/storage test-nvm-record` for the host tests. The four-sector
model checks erase distribution, recovery during relocation, isolation
between stores and retention across remounts.

### NvmRecord hardware test

Import the target library and its `exemples/NvmRecordDemo/ioc` project in IOcomposer.
Build both in `Release`. The [generic NvmRecordDemo](../exemples/storage/nvm_record_demo.cpp)
uses `NvmRecord::Write`, `Read` and `Delete` to manage records by ID.
On Pico 2 and ESP32-C6, reserve the following 8 KiB NVM1 region. The first
run replaces the raw NvmDemo pattern. The [nRF7120 DK](#nrf7120-dk-mram)
keeps the two demos in separate areas of NVM0.

| Board | Record test base | Console |
|---|---|---|
| Pico 2, Arm or Hazard3 | `0x103FE000` | USB CDC with DTR enabled |
| ESP32-C6, direct boot | `0x421FA000` | UART0 at 1000000 baud, 8N1 |
| nRF7120 DK | `0x002BD000` | UARTE20 at 1000000 baud, 8N1 |

NvmRecordDemo prints one report per boot through SysLog. For a debugger console,
enable `NVM_RECORD_DEMO_SEMIHOST` in the project's `board.h` and enable semihosting
in the debugger before starting the target. Leave it disabled for standalone
tests. RISC-V cannot detect a missing debugger.

1. Flash without a full chip erase. On Pico 2, open USB CDC to start the test.
   On ESP32-C6 and nRF7120 DK, open UART before reset to capture startup.
2. On the first run, look for `Starting 48 updates`. The demo keeps ID 1
   unchanged, writes and deletes ID 3, then updates ID 2. The updates
   exceed the capacity of one sector twice. After remounting, the demo
   verifies both 168-byte values and checks that ID 3 is absent.
3. Check for `PASS: verified both 168-byte records and the deleted ID.`
4. Power off and back on without flashing. Reopen the terminal. Expect
   `Checking saved NVM records without updating them.` and the same PASS.
   If the demo starts 48 updates again, retention is unconfirmed.

To repeat the write test on Pico 2 or ESP32-C6, run NvmDemo once in
`Release_USB` or `Release` respectively, then flash NvmRecordDemo again.
On the nRF7120 DK, NvmDemo leaves both record sectors intact.

The [Pico 2 hardware results](../ARM/RPI/README.md#pico-2-nvmrecord-hardware-results)
cover the full update and retention sequence on Arm and Hazard3.
[ESP32-C6](../RISCV/Espressif/ESP32C/ESP32C6/exemples/NvmRecordDemo/README.md#hardware-result) also passed the 48 updates
and the power-cycle check on NVM1. A subsequent read-only run verified both
168-byte values and confirmed that the deleted ID remained absent.
See the [C6 bond restoration test](../tests/esp32/BleRadioTest.md#c6-security-hardware-results)
for the separate NVM0 results.

## Bond storage, DFU and shared consumers

Bluetooth's optional NvmRecord bond storage and DFU storage can use NVM. Keep their
regions disjoint from application files and any USB MSC volume. Reserve space
in the linker/partition layout; do not let each consumer choose the same
apparently unused top-of-memory range independently.

Use the owning subsystem's persistence and completion API. A successful
pairing, queued write or filesystem cache update alone is not proof of
durability. See the [Bluetooth guide](bluetooth-user-guide.md) and
[DFU architecture](architecture/dfu.md).

## Host tests and hardware checks

From the repository root, this driver test uses mock memory interfaces and
the existing host GPIO shim:

```bash
g++ -std=gnu++23 -O1 -I include -I include/storage -I Linux/include \
  -I tests/dfu/hostport \
  exemples/storage/nvm_test.cpp src/storage/nvm.cpp \
  src/device.cpp src/device_intrf.cpp -o /tmp/iosonata_nvm_test
/tmp/iosonata_nvm_test
```

The block and littlefs test sources show their respective model/integration
coverage; they are separate from the generic driver test and require their
own dependencies. Host tests do not exercise physical endurance, radio
arbitration, MCU cache behavior or power loss.

For hardware validation, record the region, geometry, medium, firmware
revision, stack configuration and completion mode. Check page crossings,
alignment rejection, neighboring data, readback, reset persistence and
radio-active operation. Power cycling must include a completed write before
interpreting the persistence result.

| Symptom | Check |
|---|---|
| Init fails | Geometry, region alignment/range, ID, interface initialization |
| Region size is zero | Linker section and exact start/stop symbols |
| Write stalls | Event forwarding, foreground progress and stack arbitration |
| IsBusy clears but data is wrong | Sync/error result, erase requirement and source lifetime |
| Block adapter rejects geometry | Sector divisibility, erase unit and sector-size limit |
| Data vanishes after reset | Cache flush, operation completion and reserved storage layout |

## Firmware FatFs volumes

FatFs mounts the existing `DiskIO` without USB MSC. Use `NvmDiskIO` with
`Nvm` for internal program/data flash, serial NOR flash, EEPROM, FRAM or
other addressed memory. `SDCard` and other `DiskIO` devices work through
the same `FatFsMount` interface declared in `ff_diskio.h`.

The FatFs configuration supports 512, 1024, 2048 and 4096-byte
sectors (`FF_MAX_SS=4096`). Generic FatFs uses the logical sector
size supplied by DiskIO. A 256 KiB volume with 4 KiB sectors has
only 64 sectors, below the 128-sector minimum in FatFs `f_mkfs()`.
Applications using FatFs can therefore choose the 512-byte
NvmDiskIO option with a caller-owned erase-unit buffer.

The existing generic `FatFsMount()` API supports optional first-use formatting
via `bFormatIfBlank`, using FatFs `f_mkfs()` to choose FAT12, FAT16 or FAT32
according to media geometry and optional `MKFS_PARM`. The conservative
default requires a fully erased volume. `bFormatIfBootBlank` permits an
explicitly selected boot-sector-only blank check. `bValidateOnMount` scans
the FAT allocation entries after FatFs verifies boot geometry, but is not a
complete filesystem checker. `bFormatIfInvalid` explicitly reformats an
invalid volume; this is destructive and should be used only for disposable
test media. Without it, unrecognized nonblank data is preserved.
For USB MSC call `FatFsUnmount()` before exporting the same `DiskIO`.
`UsbMscFlashDisk` uses this existing interface without implementing any
filesystem metadata in the application.
```cpp
#include "ff.h"
#include "ff_diskio.h"
#include "storage/diskio_nvm.h"

static NvmDiskIO s_Disk;
static FATFS s_Fs;
alignas(4) static uint8_t s_FormatWork[4096];

// Initialize the Nvm transport, Nvm and NvmDiskIO first:
// s_Disk.Init(s_Nvm);
FatFsMountCfg_t mount = {};
mount.pDisk = &s_Disk;
mount.pFatFs = &s_Fs;
mount.pPath = "0:";
mount.bFormatIfBlank = true;
mount.pWork = s_FormatWork;
mount.WorkSize = sizeof(s_FormatWork);
mount.pLabelIfUnnamed = "0:IOSONATA"; // Optional; leave existing labels intact
FRESULT res = FatFsMount(mount);
```

If `pLabelIfUnnamed` is supplied and the volume has no directory label,
`FatFsMount()` writes it using FatFs `f_setlabel()`. This also corrects
existing unlabeled volumes that appear as "NO NAME" on a PC. A named
volume, including one renamed by the user, keeps its existing label.
The label includes the FatFs drive prefix, e.g. `"0:IOSONATA"`.
Label support is enabled through `FF_USE_LABEL=1`. Setting a label
does not format or erase the filesystem.

Format work memory must be at least one logical sector; a disk that is
already formatted can be mounted with no work buffer. An NVM erase buffer,
when required, must be separate from the FatFs format work buffer. The volume is only
formatted if `bFormatIfBlank` is explicitly set, `f_mount` reports
`FR_NO_FILESYSTEM` and a complete read of the disk confirms all bytes are
`0xFF`. Neither disk errors nor unrecognized nonblank contents trigger
formatting. `FatFsUnmount()` releases FatFs before the application transfers
a writable volume to a USB host. Firmware and the USB host must not mount
the same writable filesystem concurrently.

`DiskIO::Flush()` is void, so `CTRL_SYNC` cannot report a failed cache
flush. Avoid unverified write-back caches for critical file data. A raw NOR
FAT volume also needs wear management and power-failure testing for
production logging. Increasing `FF_MAX_SS` to 4096 increases the space
used by FatFs' sector buffers; budget static RAM accordingly.
