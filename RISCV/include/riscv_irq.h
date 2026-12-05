/*
 * RV32 integer interrupt entry helpers.
 * MIT License. Copyright (c) 2026 I-SYST inc.
 *
 * mscratch is zero without a separate IRQ stack. A runtime may set it to
 * the aligned top of static IRQ storage in thread context. The outer entry
 * switches stacks and clears mscratch; nested entries keep the active stack.
 * This is an ordinary ABI caller-save frame, independent of any RTOS frame.
 * SAVE/RESTORE surround a normal C handler in a naked interrupt entry.
 * RESTORE masks MIE and restores mepc, mcause, mstatus, mscratch and sp.
 * MIE may be enabled between them when the controller supports nesting.
 */
#ifndef __RISCV_IRQ_H__
#define __RISCV_IRQ_H__
#if defined(__riscv_flen)
#error "These IRQ helpers require the RV32 integer ABI"
#endif

#define RISCV_IRQ_SAVE \
	"csrrw sp, mscratch, sp\n" \
	"bnez sp, 1f\n" \
	"csrrw sp, mscratch, sp\n" \
	"addi sp, sp, -96\n" \
	"sw t0, 4(sp)\n" \
	"addi t0, sp, 96\n" \
	"sw t0, 80(sp)\n" \
	"sw zero, 84(sp)\n" \
	"j 2f\n" \
	"1:\n" \
	"addi sp, sp, -96\n" \
	"sw t0, 4(sp)\n" \
	"csrrw t0, mscratch, zero\n" \
	"sw t0, 80(sp)\n" \
	"addi t0, sp, 96\n" \
	"sw t0, 84(sp)\n" \
	"2:\n" \
	"sw ra, 0(sp)\n" \
	"sw t1, 8(sp)\n" \
	"sw t2, 12(sp)\n" \
	"sw a0, 16(sp)\n" \
	"sw a1, 20(sp)\n" \
	"sw a2, 24(sp)\n" \
	"sw a3, 28(sp)\n" \
	"sw a4, 32(sp)\n" \
	"sw a5, 36(sp)\n" \
	"sw a6, 40(sp)\n" \
	"sw a7, 44(sp)\n" \
	"sw t3, 48(sp)\n" \
	"sw t4, 52(sp)\n" \
	"sw t5, 56(sp)\n" \
	"sw t6, 60(sp)\n" \
	"csrr t0, mepc\n" \
	"sw t0, 64(sp)\n" \
	"csrr t0, mcause\n" \
	"sw t0, 68(sp)\n" \
	"csrr t0, mstatus\n" \
	"sw t0, 72(sp)\n"

#define RISCV_IRQ_RESTORE \
	"csrci mstatus, 8\n" \
	"lw t0, 64(sp)\n" \
	"csrw mepc, t0\n" \
	"lw t0, 68(sp)\n" \
	"csrw mcause, t0\n" \
	"lw t0, 72(sp)\n" \
	"csrw mstatus, t0\n" \
	"lw t0, 84(sp)\n" \
	"csrw mscratch, t0\n" \
	"lw ra, 0(sp)\n" \
	"lw t0, 4(sp)\n" \
	"lw t1, 8(sp)\n" \
	"lw t2, 12(sp)\n" \
	"lw a0, 16(sp)\n" \
	"lw a1, 20(sp)\n" \
	"lw a2, 24(sp)\n" \
	"lw a3, 28(sp)\n" \
	"lw a4, 32(sp)\n" \
	"lw a5, 36(sp)\n" \
	"lw a6, 40(sp)\n" \
	"lw a7, 44(sp)\n" \
	"lw t3, 48(sp)\n" \
	"lw t4, 52(sp)\n" \
	"lw t5, 56(sp)\n" \
	"lw t6, 60(sp)\n" \
	"lw sp, 80(sp)\n" \
	"mret\n"

#endif
