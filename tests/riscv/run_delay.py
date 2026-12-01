#!/usr/bin/env python3
"""Run the RISC-V nsDelay, usDelay and msDelay of RISCV/include/idelay.h.

The harness is built with the RISC-V GCC for the ISAs of the ports, at -O0,
-Os and -O2, and runs on unicorn. Cycles come from an in-order table: loads
and taken branches and jumps 2 and 3 cycles, every other instruction 1. The
cycle counter CSR of the harness is 0x7E2; each read returns the cycle count
of that table, from a start value 64 cycles before the counter wraps.

Checked for each build:
  - the delays call no division routine;
  - IOsonataRiscvDelaySet gives the factors of the formulas;
  - a delay takes RISCV_DELAY_OVERHEAD_CYCLES, 4 in the harness, off its
    count: it never ends more than that before its cycle count, measured
    from the counter read that starts it, and the whole call, entry to
    return, exceeds the longer of the count and the instructions before the
    first poll by a few cycles only;
  - long delays, beyond 2^32 cycles, with the counter advancing 2^29 cycles
    per read, end at their count;
  - DelayCalibrationMeasure of RISCV/include/system_core_clock_calibration.h
    gives the cycles of a call beyond its count, the compiled offset added
    back: within 3 cycles of the calls timed here at -Os and -O2.

Usage: run_delay.py [--tool-prefix riscv-none-elf-]
"""
import argparse
import shutil
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

from capstone import Cs, CS_ARCH_RISCV, CS_MODE_RISCV32, CS_MODE_RISCVC
from unicorn import Uc, UC_ARCH_RISCV, UC_MODE_RISCV32, UC_HOOK_CODE, UC_HOOK_INTR
from unicorn.riscv_const import (UC_RISCV_REG_A0, UC_RISCV_REG_PC,
	UC_RISCV_REG_RA, UC_RISCV_REG_SP)
import unicorn.riscv_const as rv

ROOT = Path(__file__).resolve().parents[2]
MAGIC = 0x4FFFFFF0
COUNTER_START = 0xFFFFFFC0
OVERHEAD = 4
ISAS = ("rv32imc_zicsr", "rv32imac_zba_zbb_zbs_zicsr_zifencei",
	"rv32imac_zicsr_zifencei")
OPTS = ("-O0", "-Os", "-O2")
# Cycles from the counter read that starts a delay to its first poll: the
# factor load and the multiply, and for usDelay and msDelay the split of the
# count and the jump to the poll. A shorter count takes these cycles.
FIRST_POLL = {"t_ns": 4, "t_us": 13, "t_ms": 13}
# Cycles a call may take beyond that: the wrapper call and return, the
# factor load and one poll of the counter
SLACK = {"-O0": 32, "-Os": 24, "-O2": 24}

HARNESS = r'''
#include "system_core_clock_calibration.h"
uint32_t SystemCoreClock;
uint64_t SystemCoreClockPeriodus;
uint32_t SystemnsCycleFactor;
uint32_t SystemusCycleFactor;
uint32_t SystemmsCycleCnt;
DelayCalibrationPoint_t g_Point;
uint32_t SystemCoreClockGet(void) { return SystemCoreClock; }
void __attribute__((noinline)) t_set(uint32_t Hz) { SystemCoreClock = Hz; IOsonataRiscvDelaySet(Hz); }
void __attribute__((noinline)) t_cal(uint32_t Cnt) { (void)Cnt; (void)DelayCalibrationMeasure(&g_Point); }
void __attribute__((noinline)) t_ns(uint32_t Cnt) { nsDelay(Cnt); }
void __attribute__((noinline)) t_us(uint32_t Cnt) { usDelay(Cnt); }
void __attribute__((noinline)) t_ms(uint32_t Cnt) { msDelay(Cnt); }
'''

LOADS = {"lw", "lh", "lhu", "lb", "lbu", "c.lw", "c.lwsp"}
BRANCH = {"beq", "bne", "blt", "bge", "bltu", "bgeu", "c.beqz", "c.bnez",
	"beqz", "bnez", "blez", "bgez", "bltz", "bgtz", "bgt", "ble", "bgtu", "bleu"}
JUMP = {"jal", "jalr", "c.j", "c.jal", "c.jr", "c.jalr", "j", "jr", "ret",
	"call", "tail"}


def factors(hz):
	return (-(-(hz << 32) // 10**9), -(-(hz << 16) // 10**6), -(-hz // 1000))


class Harness:
	def __init__(self, elf, tool):
		data = elf.read_bytes()
		phoff, = struct.unpack_from("<I", data, 28)
		phes, phn = struct.unpack_from("<HH", data, 42)
		self.sym = {}
		out = subprocess.check_output([tool + "nm", str(elf)], text=True)
		for line in out.splitlines():
			f = line.split()
			if len(f) == 3:
				self.sym[f[2]] = int(f[0], 16)
		self.uc = Uc(UC_ARCH_RISCV, UC_MODE_RISCV32)
		self.uc.mem_map(0x3FF00000, 0x200000)
		self.uc.mem_map(0x4FF00000, 0x100000)
		for i in range(phn):
			t, off, va, pa, fs, ms, fl, al = struct.unpack_from("<8I", data, phoff + i * phes)
			if t == 1 and fs:
				self.uc.mem_write(va, data[off:off + fs])
		self.cs = Cs(CS_ARCH_RISCV, CS_MODE_RISCV32 | CS_MODE_RISCVC)
		self.decoded = {}
		self.uc.hook_add(UC_HOOK_CODE, self.hook)
		self.uc.hook_add(UC_HOOK_INTR, self.trap)

	def hook(self, uc, addr, size, _):
		prev = self.prev
		if prev is not None:
			m = prev.mnemonic
			if m in LOADS:
				self.now += 2
			elif m in BRANCH:
				self.now += 3 if addr != prev.address + prev.size else 1
			elif m in JUMP:
				self.now += 3
			else:
				self.now += 1
		insn = self.decoded.get(addr)
		if insn is None:
			insn = next(self.cs.disasm(bytes(uc.mem_read(addr, 4)), addr))
			self.decoded[addr] = insn
		self.prev = insn

	def trap(self, uc, intno, _):
		# The illegal instruction trap of CSRR rd, 0x7E2, a 4-byte instruction:
		# unicorn gives the next address. The cycle count, in one cycle, then
		# the next instruction
		pc = uc.reg_read(UC_RISCV_REG_PC) - 4
		insn = self.decoded[pc]
		ops = [o.strip() for o in insn.op_str.split(",")]
		assert insn.mnemonic == "csrr" and int(ops[1], 0) == 0x7E2, (intno, insn)
		rd = ops[0]
		self.now += self.warp
		self.reads.append(self.now)
		uc.reg_write(getattr(rv, "UC_RISCV_REG_" + rd.upper()),
			(COUNTER_START + self.now) & 0xFFFFFFFF)
		self.now += 1
		self.prev = None
		uc.reg_write(UC_RISCV_REG_PC, pc + insn.size)

	def call(self, name, arg, warp=0):
		uc = self.uc
		self.now = 0
		self.prev = None
		self.reads = []
		self.warp = warp
		uc.reg_write(UC_RISCV_REG_SP, 0x4FFFF000)
		uc.reg_write(UC_RISCV_REG_RA, MAGIC)
		uc.reg_write(UC_RISCV_REG_A0, arg)
		uc.emu_start(self.sym[name], MAGIC)
		return self.now

	def word(self, name):
		return struct.unpack("<I", self.uc.mem_read(self.sym[name], 4))[0]


def build(tool, tmp, isa, opt):
	src = tmp / "harness.c"
	src.write_text(HARNESS)
	(tmp / "csr").mkdir(exist_ok=True)
	(tmp / "csr/riscv_cycle_csr.h").write_text('#define RISCV_CYCLE_CSR\t\t"0x7E2"\n'
		'#define RISCV_DELAY_OVERHEAD_CYCLES\t\t%d\n' % OVERHEAD)
	elf = tmp / ("harness_%s%s.elf" % (isa, opt))
	subprocess.run([tool + "gcc", "-march=" + isa, "-mabi=ilp32", opt,
		"-Wall", "-Wextra", "-Werror", "-ffunction-sections",
		"-nostdlib", "-nostartfiles", "-Wl,--no-relax", "-Wl,-e,t_ns",
		"-Wl,-Ttext=0x40000000", "-Wl,-Tdata=0x40080000",
		"-I" + str(tmp / "csr"), "-I" + str(ROOT / "RISCV/include"),
		"-I" + str(ROOT / "include"), str(src), "-lgcc", "-o", str(elf)],
		check=True)
	return elf


def no_division(tool, elf):
	dis = subprocess.check_output([tool + "objdump", "-d", str(elf)], text=True)
	for name in ("t_ns", "t_us", "t_ms"):
		body = dis.split("<%s>:" % name, 1)[1].split("\n\n", 1)[0]
		assert "div" not in body and "rem" not in body, (name, body)


def check(h, opt, failures):
	worst = (0, "")
	early = 0
	units = {"t_ns": 10**9, "t_us": 10**6, "t_ms": 10**3}
	short = {"t_ns": (0, 1, 7, 50, 100, 1000, 12345, 100000),
		"t_us": (0, 1, 2, 10, 123, 1000),
		"t_ms": (0, 1, 2)}
	for hz in (500000, 17500000, 48000000, 160000000, 499999999):
		h.call("t_set", hz)
		ns, us, ms = (h.word("SystemnsCycleFactor"),
			h.word("SystemusCycleFactor"), h.word("SystemmsCycleCnt"))
		if (ns, us, ms) != factors(hz):
			failures.append("factors %d Hz: %s" % (hz, (ns, us, ms)))
			continue
		# The calibration against single calls timed here, the same counts
		if hz >= 17500000 and opt != "-O0":
			h.call("t_cal", 0)
			point = struct.unpack("<IIIIB", bytes(h.uc.mem_read(h.sym["g_Point"], 17)))
			timed = []
			for i in range(32):
				cnt = -(-(1000 + i) * 10**9 // hz)
				timed.append(h.call("t_ns", cnt) - ((cnt * ns) >> 32))
				timed.append(h.call("t_us", i + 1) - (((i + 1) * us) >> 16))
			call = sum(timed) / len(timed) + OVERHEAD
			if point[0] != hz or point[1] or point[2] or abs(point[3] - call) > 3:
				failures.append("calibration %d Hz: %s, calls %.1f cycles" % (hz, point, call))
		for name, counts in short.items():
			for cnt in counts:
				exact = cnt * hz / units[name]
				# Counted cycle by cycle: the long counts are checked below
				if exact > 20000:
					continue
				total = h.call(name, cnt)
				waited = h.reads[-1] - h.reads[0]
				over = total - max(exact, FIRST_POLL[name])
				if over > worst[0]:
					worst = (int(over), "%s(%d) at %d Hz" % (name, cnt, hz))
				early = min(early, waited - exact)
				if waited < int(exact) - OVERHEAD or over > SLACK[opt]:
					failures.append("%s(%d) at %d Hz: %d cycles, count %.1f, waited %d"
						% (name, cnt, hz, total, exact, waited))
		# Long counts, the counter advancing 2^29 cycles per read, up to 5000
		# reads. Each clock runs counts beyond 2^32 cycles.
		warp = 1 << 29
		beyond = 0
		for name, cnt in (("t_us", 0xFFFFFFFF), ("t_us", 100000000),
				("t_ms", 0xFFFFFFFF), ("t_ms", 1000000), ("t_ms", 100000),
				("t_ns", 0xFFFFFFFF)):
			exact = cnt * hz / units[name]
			if exact / warp > 5000:
				continue
			beyond += exact >= 1 << 32
			h.call(name, cnt, warp)
			waited = h.reads[-1] - h.reads[0]
			if waited < int(exact) - OVERHEAD or waited > exact + warp + 64:
				failures.append("long %s(%d) at %d Hz: waited %d, count %.1f"
					% (name, cnt, hz, waited, exact))
		if beyond == 0:
			failures.append("no count beyond 2^32 cycles at %d Hz" % hz)
	return worst + (early,)


def main():
	parser = argparse.ArgumentParser()
	parser.add_argument("--tool-prefix", default="riscv-none-elf-")
	tool = parser.parse_args().tool_prefix
	if shutil.which(tool + "gcc") is None:
		print("SKIP: no %sgcc" % tool)
		return 0
	failures = []
	with tempfile.TemporaryDirectory(prefix="riscv-delay-") as name:
		tmp = Path(name)
		for isa in ISAS:
			for opt in OPTS:
				elf = build(tool, tmp, isa, opt)
				no_division(tool, elf)
				before = len(failures)
				worst = check(Harness(elf, tool), opt, failures)
				print("%s %s %s, wait %.1f to call +%d cycles of the count (%s)"
					% (isa, opt, "PASS" if len(failures) == before else "FAIL",
					worst[2], worst[0], worst[1]), flush=True)
	for f in failures[:40]:
		print("  " + f)
	print("RISC-V delays: %d failures" % len(failures))
	return 1 if failures else 0


if __name__ == "__main__":
	sys.exit(main())
