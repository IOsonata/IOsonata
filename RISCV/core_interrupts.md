# Machine timer and interrupt entries

IOsonata owns MCU reset, vector tables, clock gates and interrupt routing.
The ESP32-C6 and R9A02G021 libraries expose weak MSIP_IRQHandler and
MTIP_IRQHandler entries. An application or scheduler can provide complete
machine-mode handlers under those names. Those entries receive all registers
intact and return with mret. Other vectors retain the MCU's dispatch path.

No scheduler header or private thread-frame layout is used in IOsonata.
The same MCU archive can be linked into a bare-metal or RTOS application.
Rebuild the archive after updating its linked sources in IOcomposer/Eclipse.

## Core timer

Include RISCV/include/core_timer.h and call RiscvCoreTimerInit before enabling
machine software/timer interrupts. It enables the MCU timer clock, masks the
two interrupt inputs, clears the software interrupt and sets the compare to
UINT64_MAX. The returned data describes register addresses, timer frequency,
interrupt IDs and software-trigger polarity. The application programs the
compare, controller priorities and interrupt enables when ready.

This requires exclusive use of the machine timer. Do not also initialize a
TimerDev_t on that timer. R9A02G021 rejects initialization while its timer
driver owns MTIMER; its timer driver also checks for an overridden MTIP vector.
The new interface is implemented for ESP32-C6 and R9A02G021 only.

## Separate IRQ stack

The ordinary C6 and R9 interrupt entries use RISCV/include/riscv_irq.h.
These RV32 integer-ABI helpers preserve the ordinary caller-save registers
and trap CSRs around a C handler. They do not save a scheduler's thread frame.

Startup clears mscratch. With mscratch zero, bare-metal entries use the
interrupted stack as before. A runtime can instead place the top of a static,
16-byte-aligned IRQ buffer in mscratch before enabling interrupts. The outer
entry switches to that buffer and clears mscratch; nested entries remain on
it. Return restores the original stack and mscratch.

This convention reserves mscratch. A runtime must not use it for another
purpose while these entries are active. Custom interrupt entries must preserve
the convention. Size IRQ storage for all permitted nesting and handler calls.
The helpers support the integer ABI used by these two MCUs, not floating-point
interrupt handlers. NMI handling retains its separate existing entry.

The common linker script places .irq.text sections beside RAM vectors. This
allows direct branches from the C6 vector slots to complete machine handlers
when the rest of the runtime is linked into flash.

Validation includes GNU compilation of both MCU entries and timer modules,
plus a nested-interrupt test of the shared helpers on QEMU RV32. MCU-specific
clocking, CLIC behavior and timing require board validation.
