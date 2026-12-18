# NVM Architecture

Use the [NVM User Guide](../nvm-user-guide.md) for setup, examples and testing.
This document describes the existing implementation and its ownership rules.

## One device behavior, injected transport

`Nvm` derives virtually from `Device` and accepts a `DeviceIntrf *`.
Its configuration describes capacity, erase/program geometry, commands,
protection and operation mode. Memory technology alone does not require
another behavioral subclass.

```mermaid
flowchart TD
    Consumer["Application or storage consumer"] --> Nvm["Nvm: addressed memory operations"]
    Settings["Application settings"] --> Records["NvmRecord for settings"]
    Bonds["BLE bond adapter"] --> PeerRecords["NvmRecord for bonds"]
    Records --> Nvm
    PeerRecords --> BondMem["Nvm for bond region"]
    BondMem --> Internal
    Fs["Filesystem"] --> Disk["NvmDiskIO: sector adapter"]
    Disk --> Nvm
    Nvm --> Bus["SPI, I2C, QSPI or OSPI"]
    Nvm --> Internal["NvmMcuIntrf: internal controller"]
```

`NvmDiskIO` is an adapter to a different behavior, sector access. It owns a
reference to an NVM device; it is not a new memory technology. This follows
[device composition](device-composition.md).

## Responsibility boundaries

| Component | Owns |
|---|---|
| Application / linker | Region allocation, objects, buffers, interface setup and callback wiring |
| `Nvm` | Region-relative addressing, range/alignment checks, page splitting, medium readiness and operation result |
| `NvmRecord` | Record IDs and versions, CRC checks, sector rotation and recovery within one assigned region |
| `DeviceIntrf` | Transfer serialization, command/data movement and transport completion |
| `NvmMcuIntrf` port | Internal controller access, staged transfer data and supported arbitration routes |
| Stack arbiter | When an internal-memory operation may run alongside radio activity |
| `NvmDiskIO` | Sector geometry, erase-before-sector-write and synchronization before buffer reuse |
| Filesystem / record store | Files or records, caching policy, recovery, and which writes survive a reset |

`NvmCfg_t::bIntEn` belongs to the NVM operation. The injected interface's
interrupt/DMA settings belong to its creator. `Nvm::Init()` reads that
interface configuration but does not replace its event callback or mode.

## Address and region model

A device address is formed from mapped base, optional region offset and
operation offset. A serial chip normally has base zero; internal memory may
have a nonzero mapped base, such as STM32 flash. For MCU memory,
`NvmMcuCfgInit()` sets `BaseAddr` and `TotalSize` to the selected
linker-reserved allocation, not the full program flash. Additional region
offsets are normally unnecessary for MCU storage.

Linker regions are represented by `__start_nvm0` / `__stop_nvm0` and the
corresponding region-1 symbols. `nvm_region.cpp` derives the size from those
bounds. Missing symbols yield no usable region; it does not guess free space.

The linker must exclude the region from executable allocation.
`NvmMcuCfgInit(cfg, RegionNo)` resolves the linker symbols, rejects an absent
or invalid region, and checks the region against the MCU's programming geometry.
For another separately reserved allocation, such as a DFU slot,
`NvmMcuCfgInit(cfg, BaseAddr, Size)` uses its declared bounds. Neither
path advertises unrelated MCU flash as an Nvm device.
`NvmMcuCeiling()` remains a target/stack upper boundary, not a storage
allocator or proof that a range is free. Partition ownership remains above
the device.

Although public offsets are 64 bits, the current generic command frame uses
32-bit addresses and rejects a configured range beyond that address space.

## Transport completion versus medium completion

A write can contain several page-sized transfers. Each transfer can finish
before the memory's program operation does. The implementation therefore
tracks an NVM operation separately from one outstanding interface transfer.

The operation progresses through issuing, in-flight and settling states.
The interface callback records transfer completion/failure through
`Nvm::IntrfEvent()`; foreground service advances the medium operation and
issues remaining chunks. Successful completion and failure are retained until
reported through the result path.

`IsBusy()` calls the service step; it is not a passive flag read.
`Sync()` drains work and reports a retained error. A following read, write or
erase also drains previous work before beginning its own operation.
Completion callbacks are delivered after releasing the operation lock.

TX-ready and FIFO-empty are not transfer completion. Only the appropriate
completed/timeout events change the outstanding transfer state. The
implementation arms that state before submitting, since a completion may
arrive inside the submission call.

Transport serialization still uses the normal `DeviceIntrf` start/stop
ownership. The NVM operation lock coordinates its higher-level state; it
does not replace the shared interface lock or authorize bypassing it.

## Buffer and execution lifetime

Deferred writes retain the caller's data pointer across chunks. The caller
must preserve the entire buffer until operation completion. A controller's
small staging buffer does not imply the whole write was copied.

A deferred step may still perform a synchronous bus transfer or settling
delay. Operation mode, DMA mode and scheduler behavior are independent.
Polling budgets count iterations, so applications needing time-based limits
must account for their wait callback and target timing.

An arbiter operation and its context must survive until the completion
callback. Radio-timeslot callbacks can run in a high-priority interrupt;
their work must remain short and bounded. Defer higher-level storage work to
the existing foreground processing.

### Nordic MPSL failure trace

Foreground request rejection, synchronous timeout and synchronous completion
failure print `MPSL nvm:` through SysLog. Successful operations remain silent.
The interrupt handlers only record counters and the last timeslot signal for
these diagnostics. No trace define is required.

| Fields | Meaning |
| --- | --- |
| `request`, `timeout`, `complete` | Failure stage in the arbiter. |
| `raw`, `res` | Original request error, if any, and the arbiter result. `raw=0` on a timeout means no request error was captured; the timeout is generated by the arbiter. |
| `budget`, `len` | Initial step budget and most recently requested timeslot length, both in microseconds. They are not the foreground wait timeout. |
| `start`, `blocked`, `other`, `signal` | Cumulative callback counts since boot and the failing signal, if one was captured. `signal=4294967295` means none. |
| `op`, `cb_start`, `cb_block`, `cb_other`, `last` | Operation number and callback counts since that operation's submission. `cb_block` includes BLOCKED and CANCELLED. `last` is the last timeslot signal in hexadecimal; `ffffffff` means no callback was observed. |
| `submit ipsr`, `pm`, `bp` | Caller IPSR, PRIMASK and BASEPRI sampled before submitting the timeslot request. |
| `fail ipsr`, `pm`, `bp`, `done` | Execution context and completion flag sampled before failure output. BASEPRI is hexadecimal. |
| `irq low`, `rtc`, `timer`, `radio` | Interrupt entry counts since submission. On nRF54L, `rtc` is GRTC_3 and `timer` is TIMER10. These count handler entries, not completed NVM steps. |
| `low`, `rtc` with `prio`, `en`, `pend`, `active` | NVIC state sampled at failure for MPSL low priority processing and its RTC/GRTC interrupt. |
| `trace=2`, `wait_ms`, `request_us` | Trace revision, foreground polling budget in milliseconds, and the last EARLIEST request's scheduler timeout in microseconds. These are separate limits; the latter can be much longer. |
| `clock count`, `prio`, `en`, `pend`, `active` | Clock handler entries since submission and clock IRQ NVIC state at failure. On nRF52 the shared POWER_CLOCK vector may also serve power events. |
| `grtc submit`, `grtc fail` | nRF54L15 raw SYSCOUNTER[0] low/high, MODE, CLKCFG, INTEN3 and INTPEND3 before submission and at failure. The raw high word retains BUSY/OVERFLOW flags; no retry loop is added to obtain a stable counter. |
| `xo submit`, `xo fail` | nRF54L15 XO.RUN, XO.STAT, clock INTEN/INTPEND and sampled event flags. `ev` bits 0..3 mean XOSTARTED, XOTUNED, XOTUNEERROR and XOTUNEFAILED. These flags are not cleared by the trace. |
| `cc=7` through `cc=11` | MPSL's nRF54L15 compare channels, with submission and failure values shown as high:low, plus raw CCEN and EVENTS_COMPARE. All register values on these lines are hexadecimal. |

The callback and interrupt deltas separate earlier successful writes from the
failing request. IRQ activity alone does not prove that its NVM timeslot was
granted; use `cb_start`. A timeslot signal such as SESSION_IDLE belongs to the
session and may concern the preceding operation. The last signal and IRQ
counts describe what was observed during the request, not an internal MPSL
scheduler diagnosis.

When `raw=0`, `cb_start=0` and `last=ffffffff`, the request produced no
timeslot callback during the foreground wait. The NVM hardware step was not
entered for this operation. A longer MPSL request timeout also means that no
BLOCKED callback need have arrived when the foreground wait expires. Compare
the clock/GRTC snapshots to investigate scheduling; they do not by themselves
identify an internal MPSL fault. Cleared event flags may have been serviced
between snapshots.

Values are read before the first log line, without adding interrupt masking.
An interrupt can occur between these reads. The trace does not change interrupt
masks, wait limit, retries, return values or write/erase sequence.
The nRF54L15 snapshots only read registers, including before a successful
request; they write no peripheral registers and call no additional MPSL APIs.
Register reads add diagnostic overhead. Failure output has 21 records on
nRF54L15; allow room for subsequent NVM and application diagnostics in SysLog.
Failure output is suppressed in interrupt context, as before.

Rebuild the MCU's SDC library and relink the application. Preserve the NVM
regions when programming, and capture all `MPSL nvm:` and `NVM record:` lines
at the first failure. Host checks can verify trace formatting and sampled
values; timeslot delivery still needs the board and the linked Nordic library.

## Internal controller ports

The generic driver and the controller interface are distinct objects.
`NvmMcuIntrf` wraps the single port-owned controller interface returned by
`NvmMcuDevIntrf()`. Multiple wrappers do not provide independent instances
of controller state or callback ownership.

[Nordic nvm_nrfx.cpp](../../ARM/Nordic/src/nvm_nrfx.cpp) contains NVMC and
RRAM paths and integrates direct, SoftDevice and MPSL-timeslot operation as
supported by the selected build. Geometry comes from the target; RRAM's
no-erase behavior must not be replaced with a flash assumption.

[ESP32-C6](../../RISCV/Espressif/src/nvm_esp32c6.cpp) accepts whole sectors
within linker-declared NVM0 or NVM1, including for explicit subranges.
The [C6 linker script](../../RISCV/Espressif/ESP32C/ldscript/gcc_esp32c6.ld)
reserves 8 KiB of NVM1 and 16 KiB of NVM0 as NOLOAD sections.
All direct-boot projects using this script must fit below offset `0x1FA000`. The port checks the ROM flash
geometry and rejects encrypted flash. Each synchronous ROM command runs
from IRAM with interrupts masked and the instruction cache suspended.
The generic Nvm layer splits 256-byte pages into transfers of up to 64 bytes
and handles deferred completion. An erase can delay interrupts for a full
sector operation. Radio coexistence during erase needs hardware validation.

[RP2040 and RP235x](../../ARM/RPI/src/nvm_rp2.cpp) share one core 0
interface. It checks linker regions, reads through XIP and stages each
256-byte program page in SRAM. A write cannot change a zero bit to one.
The driver verifies the page after restoring XIP. It skips identical writes
and blank sectors. The ROM executes the flash commands with interrupts
masked. Core 1 must remain parked and DMA must not access flash during
the operation. See the [board test](../../ARM/RPI/README.md#flash-storage).
Run `python3 tests/rp2/run_nvm.py` on Linux with GNU ld and pico-sdk for
the simulated ROM tests.

Only the Nordic MPSL route uses an NVM timeslot operation descriptor.
`NvmTimeslotOp_t` is private to
[the Nordic controller sources](../../ARM/Nordic/src/nvm_timeslot_op.h);
it supplies a bounded step, time budget, persistent context and optional
completion callback. The shared `NvmDevIntrf_t` no longer contains the
MPSL descriptor. The controller registers an arbiter callback with an opaque
request pointer; synchronous non-Nordic ports use the registration only to
refuse operations while a different component owns the memory.

[STM32 nvm_stm32.cpp](../../ARM/ST/src/nvm_stm32.cpp) supports the selected
WBA/L4 families and H753. Its transfers complete in the call. It retains an arbiter
registration hook, but the current operation path does not consume that hook.
It is therefore not an architectural reference for deferred radio arbitration.

Additional synchronous controller ports are:

- [LPC546xx](../../ARM/NXP/LPC546xx/src/nvm_lpc546xx.cpp): ROM IAP with
  256-byte page read/modify/erase/program. Interrupts are masked during ROM
  operations; power loss can affect the whole page.
- [RA4M1](../../ARM/Renesas/RA4/RA4M1/src/nvm_ra4m1.cpp): internal data flash.
- [STM32L152xE](../../ARM/ST/STM32L1xx/src/nvm_stm32l1xx.cpp): data EEPROM,
  with zero erase size and byte overwrite support.

These three ports reject interrupt-mode initialization and refuse operations
when an arbiter is registered; they do not implement deferred arbitration.

A generic declaration is not evidence that every target implements it.
Review the actual port and stack integration before enabling a new operating
mode. No new hardware qualification is implied by these source descriptions.

## Record access

[`NvmRecord`](../../include/storage/nvm_record.h) is the record API for
`Nvm`. It holds a reference to a caller-owned `Nvm` and uses that device
for every read, write, erase and synchronization operation. The caller
assigns an exclusive region and serializes calls to the record instance.
Each instance has its own sector state. Raw `Nvm` devices allocate none of it.

The application or BLE adapter assigns IDs and defines the payload layout.
`NvmRecord` selects the latest valid value for each ID, suppresses unchanged
writes and moves live records before reclaiming sectors. The memory driver
handles page boundaries and the MCU interface arbitrates flash access with
the radio. See [NVM records](../nvm-user-guide.md#nvm-records) for sizing
and examples.

### How a record survives sector reclamation

1. A write compares the new payload with the current value for that ID.
   If they match, the call returns the length without programming flash.
   Otherwise the store appends a new version. A delete appends a deletion
   marker when a live value exists.
2. When it needs space, the store selects a sector by generation and the
   space needed for its live records. It copies current values to a spare
   sector and retains deletion markers needed to hide older copies.
3. The destination identifies the source sector and its generation. The
   store commits a completion marker before erasing the source. After a
   reset, `Init` uses these fields to distinguish an incomplete copy from
   an outstanding source erase.
4. The erased sector becomes available for reuse. Rotating that role
   distributes erase cycles across the region, including sectors that
   held rarely changed values.

`Clear()` commits an empty store by writing a sector header with a new
epoch. Once that header is valid, recovery ignores records from previous
epochs even if power failed while their sectors were being erased.
This is a logical clear. Applications must not rely on it for secure
erasure.

## Block adapter semantics

`NvmDiskIO` requires sectors that divide the region and contain whole erase
units where applicable. It cannot safely implement a smaller logical sector
by erasing adjacent sectors behind the caller's back.

A sector write erases when necessary, writes, then synchronizes before
returning. This is essential because a filesystem may immediately reuse its
source buffer. Buffered DiskIO operations have a separate cache layer above
that path.

The adapter does not supply wear leveling, an atomic multi-sector transaction
or power-loss recovery. Those guarantees belong to the selected filesystem
or record store. Its void erase interface also limits error propagation;
integration code must not infer a durability guarantee from that API shape.

Existing `Flash` / `FlashDiskIO` applications remain separate compatibility
paths. This architecture describes the current `Nvm` path, not an automatic
migration of those applications.

## Verification

The generic host test exercises mock NOR, EEPROM, FRAM, phased QSPI and
event-driven interfaces. Block and littlefs model tests exercise consumers
above NVM. They cannot establish controller arbitration, physical programming
behavior, endurance or power-loss recovery.

Hardware validation must identify the selected region and port, check
neighboring storage, and record completion and arbitration results with any
radio stack running. Firmware, filesystem, DFU and bond regions must have
explicit, non-overlapping ownership.
