#!/usr/bin/env python3
"""Run SystemLowFreqClockCalibrate of the R9A02G021 port on unicorn.

The firmware is system_r9a02.c itself. The model gives it mcycle, the machine
timer counting the LOCO, PRCR, LOCOUTCR and MACTCR. The LOCO rate is a straight
line of the trim, whose step and sign the test changes: the manual gives
neither. Checks the trim found, the error left, and that the machine timer
and the other users are left as they were.

Needs xPack riscv-none-elf-gcc, unicorn 2.1 and capstone.
"""
import argparse
import shutil
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

from unicorn import (Uc, UC_ARCH_RISCV, UC_MODE_RISCV32, UC_HOOK_CODE,
	UC_HOOK_MEM_READ)
from unicorn.riscv_const import (UC_RISCV_REG_A0, UC_RISCV_REG_PC,
	UC_RISCV_REG_RA, UC_RISCV_REG_SP, UC_RISCV_REG_X0, UC_RISCV_REG_MSTATUS)

ROOT = Path(__file__).resolve().parents[2]
MAGIC = 0x001FFFF0
CODE = 0x00100000
DATA = 0x20000000
SYSC = 0x4001E000
AUX = 0x4001A000
IMT = 0xE6000000
PRCR = SYSC + 0x3FE
LOCOUTCR = SYSC + 0x492
LOCOCR = SYSC + 0x490
SCKSCR = SYSC + 0x026
MACTCR = AUX + 0x000
MTIME_LO = IMT + 0x000

FIXTURE = r'''
#include <stdint.h>
#include <stdbool.h>
volatile uint8_t g_Held;
bool R9a02MtimerHeld(void)
{
	return g_Held != 0U;
}
'''

FIRST_NS = 0
SOURCES = ["RISCV/Renesas/R9A02/R9A02G021/lib/src/system_r9a02.c"]


def factors(hz):
	return ((hz << 32) + 10**9 - 1) // 10**9, ((hz << 16) + 10**6 - 1) // 10**6, \
		(hz + 999) // 1000


def build(tool, tmp, opt):
	fix = tmp / "fixture.c"
	fix.write_text(FIXTURE)
	objs = []
	for i, src in enumerate([ROOT / s for s in SOURCES] + [fix]):
		obj = tmp / ("%d_%s%s.o" % (i, src.stem, opt))
		subprocess.run([tool + "gcc", "-march=rv32imac_zicsr_zifencei", "-mabi=ilp32",
			"-DR9A02G021", opt, "-Wall", "-Wextra", "-ffunction-sections",
			"-fdata-sections", "-std=gnu17",
			"-I" + str(ROOT / "include"), "-I" + str(ROOT / "RISCV/include"),
			"-I" + str(ROOT / "RISCV/Renesas/R9A02/include"), "-c", str(src),
			"-o", str(obj)], check=True)
		objs.append(obj)
	elf = tmp / ("loco%s.elf" % opt)
	subprocess.run([tool + "gcc", "-march=rv32imac_zicsr_zifencei", "-mabi=ilp32",
		"-nostdlib", "-nostartfiles", "-Wl,--gc-sections", "-Wl,--no-relax",
		"-Wl,--unresolved-symbols=ignore-all",
		"-Wl,-e,SystemLowFreqClockCalibrate", "-Wl,-Ttext=0x%X" % CODE,
		*map(str, objs), "-lgcc", "-o", str(elf)],
		check=True)
	return elf


class Model:
	"""CPU at CpuHz counting one cycle an instruction, a LOCO of a trim."""

	def __init__(self, elf, tool, cpu_hz, loco_hz, step, sign):
		self.cpu_hz = cpu_hz
		self.loco_hz = loco_hz
		self.step = step
		self.sign = sign
		self.sym = {}
		out = subprocess.check_output([tool + "nm", str(elf)], text=True)
		for line in out.splitlines():
			f = line.split()
			if len(f) == 3:
				self.sym[f[2]] = int(f[0], 16)
		data = elf.read_bytes()
		phoff, = struct.unpack_from("<I", data, 0x1C)
		phes, phn = struct.unpack_from("<HH", data, 0x2A)
		uc = Uc(UC_ARCH_RISCV, UC_MODE_RISCV32)
		uc.mem_map(CODE - 0x10000, 0x110000)
		uc.mem_map(DATA, 0x100000)
		uc.mem_map(SYSC & ~0xFFF, 0x1000)
		uc.mem_map(AUX & ~0xFFF, 0x1000)
		uc.mem_map(IMT, 0x1000)
		for i in range(phn):
			t, off, va, pa, fs, ms, fl, al = struct.unpack_from("<8I", data, phoff + i * phes)
			if t == 1 and fs:
				uc.mem_write(va, data[off:off + fs])
		self.uc = uc
		self.now = 0
		self.ticks = 0.0
		self.last = 0
		self.csr = {}
		uc.hook_add(UC_HOOK_CODE, self.code)
		uc.hook_add(UC_HOOK_MEM_READ, self.read, begin=IMT, end=IMT + 0xFFF)
		uc.hook_add(UC_HOOK_MEM_READ, self.read_prcr, begin=PRCR, end=PRCR + 1)

	def rate(self):
		trim = struct.unpack("b", self.uc.mem_read(LOCOUTCR, 1))[0]
		return self.loco_hz * (1.0 + self.sign * self.step * trim)

	def advance(self):
		# The LOCO runs only while the machine timer is supplied
		if struct.unpack("<I", self.uc.mem_read(MACTCR, 4))[0] & 1:
			self.ticks += (self.now - self.last) * self.rate() / self.cpu_hz
		self.last = self.now

	def code(self, uc, addr, size, _):
		self.now += 1
		rd = self.csr.get(addr)
		if rd is None:
			insn = struct.unpack("<I", uc.mem_read(addr, 4))[0]
			# csrrs rd, mcycle, x0, a 4-byte instruction
			rd = (insn >> 7) & 31 if (insn & 0xFFFFF07F) == 0xB0002073 else -1
			self.csr[addr] = rd
		if rd >= 0:
			if rd:
				uc.reg_write(UC_RISCV_REG_X0 + rd, self.now & 0xFFFFFFFF)
			uc.reg_write(UC_RISCV_REG_PC, addr + 4)

	def read(self, uc, access, address, size, value, _):
		if address == MTIME_LO:
			self.advance()
			uc.mem_write(MTIME_LO, struct.pack("<I", int(self.ticks) & 0xFFFFFFFF))

	def read_prcr(self, uc, access, address, size, value, _):
		# The key reads back as 0
		word, = struct.unpack("<H", uc.mem_read(PRCR, 2))
		uc.mem_write(PRCR, struct.pack("<H", word & 0xFF))

	def w8(self, addr, val):
		self.uc.mem_write(addr, bytes([val & 0xFF]))

	def r8(self, addr):
		return self.uc.mem_read(addr, 1)[0]

	def setup(self, trim=0, lf_users=1, mactcr=0, held=0, sck=0):
		uc = self.uc
		ns, us, ms = factors(self.cpu_hz)
		for name, val in (("SystemCoreClock", self.cpu_hz), ("SystemnsCycleFactor", ns),
				("SystemusCycleFactor", us), ("SystemmsCycleCnt", ms),
				("s_LfUsers", lf_users)):
			# The linker keeps the factors the code uses: R9a02DelayUs, usDelay
			if name in self.sym:
				uc.mem_write(self.sym[name], struct.pack("<I", val))
		uc.mem_write(self.sym["g_Held"], bytes([held]))
		uc.mem_write(MACTCR, struct.pack("<I", mactcr))
		self.w8(LOCOUTCR, trim)
		self.w8(LOCOCR, 0)
		self.w8(SCKSCR, sck)
		uc.reg_write(UC_RISCV_REG_MSTATUS, 0)

	def call(self):
		uc = self.uc
		uc.reg_write(UC_RISCV_REG_SP, DATA + 0xFF000)
		uc.reg_write(UC_RISCV_REG_RA, MAGIC)
		uc.emu_start(self.sym["SystemLowFreqClockCalibrate"], MAGIC)
		return uc.reg_read(UC_RISCV_REG_A0) & 0xFF

	def word(self, name, idx=0):
		return struct.unpack("<i", self.uc.mem_read(self.sym[name] + 4 * idx, 4))[0]


def run_case(elf, tool, name, cpu, loco, step, sign, failures, **setup):
	m = Model(elf, tool, cpu, loco, step, sign)
	m.setup(**setup)
	mact = m.uc.mem_read(MACTCR, 4)
	trim0 = m.r8(LOCOUTCR)
	ok = m.call() != 0
	trim = struct.unpack("b", bytes([m.r8(LOCOUTCR)]))[0]
	err = m.word("g_R9a02LocoErrorPpm", 1)
	err0 = m.word("g_R9a02LocoErrorPpm", 0)
	m.status = m.word("g_R9a02LocoStatus")
	m.measures = m.word("g_R9a02LocoMeasures")
	# The rate it measured is the rate the model has at the trim kept
	m.advance()
	m.hz = m.word("s_LocoHz") & 0xFFFFFFFF
	# The error the model has at the trim found
	m.advance()
	true_err = (32768.0 / m.rate() - 1) * 1e6
	return m, ok, trim, trim0, err0, err, true_err, bytes(mact)


def main():
	parser = argparse.ArgumentParser()
	parser.add_argument("--tool-prefix", default="riscv-none-elf-")
	tool = parser.parse_args().tool_prefix
	if shutil.which(tool + "gcc") is None:
		print("SKIP: no %sgcc" % tool)
		return 0
	failures = []
	with tempfile.TemporaryDirectory(prefix="r9a02-loco-") as name:
		tmp = Path(name)
		for opt in ("-Os", "-O0"):
			elf = build(tool, tmp, opt)
			# CPU, LOCO Hz, ppm of a code, sign of a code, trim at the start
			cases = (
				("48 MHz, LOCO +1.2 percent, 0.15 percent a code", 48000000, 33143.0, 0.0015, 1, 0),
				("48 MHz, LOCO +1.2 percent, 0.3 percent a code", 48000000, 33143.0, 0.003, 1, 0),
				("48 MHz, LOCO +1.2 percent, 0.05 percent a code", 48000000, 33143.0, 0.0005, 1, 0),
				("48 MHz, LOCO +1.2 percent, 4 percent a code", 48000000, 33143.0, 0.04, 1, 0),
				("24 MHz, LOCO +1.2 percent, 0.15 percent a code", 24000000, 33143.0, 0.0015, 1, 0),
				("48 MHz, LOCO -2 percent, 0.2 percent a code", 48000000, 32113.0, 0.002, 1, 0),
				("48 MHz, LOCO +1.2 percent, a code slows it", 48000000, 33143.0, 0.0015, -1, 0),
				("48 MHz, LOCO -2 percent, a code slows it", 48000000, 32113.0, 0.002, -1, 0),
				("48 MHz, LOCO +1.2 percent, 0.15 percent a code, trim 20", 48000000, 33143.0, 0.0015, 1, 20),
				("48 MHz, LOCO on, 0.15 percent a code, trim -110", 48000000, 32768.0, 0.0015, 1, -110),
				("32 MHz, LOCO +0.3 percent, 0.1 percent a code", 32000000, 32866.0, 0.001, 1, 0),
			)
			if opt == "-O0":
				cases = cases[:1] + cases[5:6] + cases[8:9]
			for label, cpu, loco, step, sign, trim in cases:
				m, ok, found, start, err0, err, true_err, _ = run_case(
					elf, tool, label, cpu, loco, step, sign, failures, trim=trim)
				# A step coarser than twice the limit leaves the error of the best code
				half = step * 1e6 / 2 + 300
				good = abs(true_err) <= max(half, 0) and abs(err) <= half
				# Done is 1, the best trim outside the limit 9
				good = good and m.status == (1 if abs(err) <= 2000 else 9) and 2 <= m.measures <= 8
				good = good and abs(m.hz / m.rate() - 1) < 200e-6
				verdict = "PASS" if good and ok else "FAIL"
				if verdict == "FAIL":
					failures.append("%s %s: trim %d, error %d ppm, model %.0f ppm, ok %s"
						% (opt, label, found, err, true_err, ok))
				print("%s %s: %s, trim %d -> %d, error %d -> %d ppm (model %.0f), rate %d Hz"
					% (opt, label, verdict, struct.unpack("b", bytes([start]))[0], found,
					err0, err, true_err, m.hz), flush=True)

			# The error is larger than the trim reaches: the best trim is kept
			m, ok, found, start, err0, err, true_err, _ = run_case(
				elf, tool, "range", 48000000, 34000.0, 0.0001, 1, failures)
			good = ok and found == -128 and abs(err) < abs(err0) and m.status == 9 \
				and abs(m.hz / m.rate() - 1) < 200e-6
			print("%s range of the trim: %s, trim %d, error %d -> %d ppm"
				% (opt, "PASS" if good else "FAIL", found, err0, err), flush=True)
			if not good:
				failures.append("%s range: trim %d, ok %s, error %d -> %d" % (opt, found, ok, err0, err))

			# Cases that leave the LOCO alone
			for label, status, kw in (
					("machine timer held and stopped", 5, dict(held=1, mactcr=0, trim=3)),
					("no LF clock user", 6, dict(lf_users=0, trim=3)),
					("CPU clock from the LOCO", 2, dict(sck=2, trim=3)),
					("CPU clock from the SOSC", 2, dict(sck=4, trim=3))):
				m, ok, found, start, err0, err, true_err, mact = run_case(
					elf, tool, label, 48000000, 33143.0, 0.0015, 1, failures, **kw)
				good = not ok and found == 3 and m.uc.mem_read(MACTCR, 4) == mact and m.status == status
				print("%s %s: %s" % (opt, label, "PASS" if good else "FAIL"), flush=True)
				if not good:
					failures.append("%s %s: ok %s trim %d" % (opt, label, ok, found))

			# The machine timer of the user runs on: MACTCR stays enabled. One that
			# was off is off again.
			for label, mactcr, held in (("machine timer running", 1, 1),
					("machine timer not in use", 0, 0)):
				m, ok, found, start, err0, err, true_err, mact = run_case(
					elf, tool, label, 48000000, 33143.0, 0.0015, 1, failures,
					mactcr=mactcr, held=held)
				after = struct.unpack("<I", m.uc.mem_read(MACTCR, 4))[0]
				good = ok and after == mactcr
				print("%s %s: %s, MACTCR %d -> %d"
					% (opt, label, "PASS" if good else "FAIL", mactcr, after), flush=True)
				if not good:
					failures.append("%s %s: ok %s MACTCR %d" % (opt, label, ok, after))
	if failures:
		print("\n".join(failures))
		print("LOCO trim: %d failures" % len(failures))
		return 1
	print("LOCO trim: PASS")
	return 0


if __name__ == "__main__":
	sys.exit(main())
