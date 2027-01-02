#!/usr/bin/env python3
"""Run the managed nRF7120E images on a Cortex-M33 register model.

Build first with build_managed_power_clock.py --target nrf7120x --config Debug
--config Release. Requires pyelftools and Unicorn 2. Oscillators start immediately.
This checks the firmware's register accesses, not elapsed time or physical wake.
"""
import struct
from pathlib import Path

from elftools.elf.elffile import ELFFile
from unicorn import UC_ARCH_ARM, UC_HOOK_INTR, UC_HOOK_MEM_WRITE, UC_MODE_MCLASS, UC_MODE_THUMB, Uc
from unicorn.arm_const import (UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_PRIMASK,
                               UC_ARM_REG_R0, UC_ARM_REG_SP, UC_CPU_ARM_CORTEX_M33)

EXAMPLES = Path(__file__).resolve().parents[2] / "ARM/Nordic/nRF71/nRF7120x/exemples"
RETURN = 0x2BC000
RAM = 0x20000000
RAM_SIZE = 1016 * 1024
FICR_RAM = 0xFFC328

# nRF7120E application core, secure aliases from the Nordic MDK.
PLL, CURRENT = 0x50120800, 0x50120804
CLOCK = 0x5010E000
XO_START, XO_STOP, PLL_START = CLOCK, CLOCK + 4, CLOCK + 8
LF_START, LF_STOP = CLOCK + 16, CLOCK + 20
LF_STATUS, CLOAD = 0x50122400, 0x50122484
RET, RET2, VPR = 0x500CF508, 0x500CF50C, 0x500CF518
OFF, RESET = 0x50120500, 0x5010E600
AIRCR, SCR = 0xE000ED0C, 0xE000ED10
SWITCH_POWER, P0 = 0x5010F780, 0x5010A000
SWITCH_PIN = P0 + 0x80 + 5 * 4
PIN2, PIN4 = 0x50050480, 0x500D8880
GPIOTE20 = 0x500DA000
PLL_CODE = {64: 4, 96: 3, 128: 2, 192: 1, 256: 0}


def semihost(cpu, number, user):
    # Debug links rdimon. Report no debugger files during newlib startup.
    pc = cpu.reg_read(UC_ARM_REG_PC)
    assert cpu.mem_read(pc, 2) == b"\xab\xbe", (number, hex(pc))
    cpu.reg_write(UC_ARM_REG_R0, 0xFFFFFFFF)
    cpu.reg_write(UC_ARM_REG_PC, (pc + 2) | 1)


class Board:
    instruction_limit = 180000

    def __init__(self, mode, name="CorePowerTest"):
        self.cpu = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        self.cpu.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M33)
        for addr, size in [(0, 0x2C0000), (0xFF0000, 0x10000), (RAM, RAM_SIZE),
                           (0x40000000, 0x200000), (0x50000000, 0x200000), (0xE0000000, 0x100000)]:
            self.cpu.mem_map(addr, size)
        with (EXAMPLES / name / "ioc" / mode / (name + ".elf")).open("rb") as stream:
            elf = ELFFile(stream)
            self.sym = {s.name: s["st_value"] for s in elf.get_section_by_name(".symtab").iter_symbols()}
            for seg in elf.iter_segments():
                if seg["p_type"] == "PT_LOAD" and seg["p_filesz"]:
                    # Load .data in MRAM. ResetEntry must copy the board descriptor.
                    self.cpu.mem_write(seg["p_paddr"], seg.data())
                    if seg["p_vaddr"] == RAM:
                        self.osc = seg["p_paddr"] + self.sym["g_McuOsc"] - RAM
        self.write(FICR_RAM, RAM_SIZE // 1024)
        self.write(0xFFC400, 0xFFFFFFFF)         # end of TRIMCNF
        self.write(0xFFC980, 0xFFFFFFFF)         # no LFRC trim
        self.write(PLL, PLL_CODE[64])
        self.write(RET, 0xFFFFFFFF)
        self.write(RET2, 0xFFFFFFFF)
        self.write(VPR, 0xE)
        self.events = []
        self.cpu.hook_add(UC_HOOK_INTR, semihost)
        # Model peripherals and reset only. In Unicorn 2.1.4, a write hook
        # on NVIC priority bytes can disturb subsequent Thumb IT execution.
        self.peripheral_hook = self.cpu.hook_add(UC_HOOK_MEM_WRITE, self.event,
                                                 begin=0x40000000, end=0x5FFFFFFF)
        self.cpu.hook_add(UC_HOOK_MEM_WRITE, self.event, begin=AIRCR, end=AIRCR)

    def read(self, addr):
        return int.from_bytes(self.cpu.mem_read(addr, 4), "little")

    def write(self, addr, value):
        self.cpu.mem_write(addr, struct.pack("<I", value))

    def event(self, cpu, access, addr, size, value, user):
        if addr == PLL_START:
            self.write(CURRENT, self.read(PLL))
            self.write(CLOCK + 0x104, 1)
        elif addr == OFF or (addr == AIRCR and value & 4):
            self.stop = addr
            cpu.emu_stop()
        elif addr in (XO_START, XO_STOP):
            self.write(CLOCK + 0x40C, 0x10000 if addr == XO_START else 0)
        elif addr in (LF_START, LF_STOP):
            src = self.read(CLOCK + 0x440)
            self.write(CLOCK + 0x450, src)
            self.write(CLOCK + 0x44C, 0x10000 | src if addr == LF_START else 0)
            if addr == LF_START:
                self.write(CLOCK + 0x108, 1)
        self.events.append(addr)

    def run(self, entry, end=RETURN, stop=None, count=None):
        if count is None:
            count = self.instruction_limit
        self.stop = None
        self.cpu.reg_write(UC_ARM_REG_LR, RETURN | 1)
        self.cpu.emu_start(entry | 1, end & ~1, count=count)
        pc = self.cpu.reg_read(UC_ARM_REG_PC)
        assert self.stop == stop, (self.stop, stop, hex(pc))
        if stop is None:
            assert pc == end & ~1, (hex(entry), hex(pc), hex(end))

    def boot(self, stop=None):
        vector = self.sym["__isr_vector"]
        if vector:
            self.write(0xE000ED08, vector)  # VTOR set by DfuBoot
        self.cpu.reg_write(UC_ARM_REG_SP, self.read(vector))
        assert self.read(vector + 4) == self.sym["ResetEntry"]
        # Allow for the data copy and BSS clear in the BLE and MQTT TLS images.
        self.run(self.read(vector + 4), self.sym["main"], stop, count=1000000)

    def call(self, name, *args, stop=None):
        sp = self.read(self.sym["__isr_vector"]) - 32
        self.cpu.reg_write(UC_ARM_REG_SP, sp)
        for i, value in enumerate(args):
            if i < 4:
                self.cpu.reg_write(UC_ARM_REG_R0 + i, value)
            else:
                self.write(sp + (i - 4) * 4, value)
        self.run(self.sym[name], stop=stop)
        return self.cpu.reg_read(UC_ARM_REG_R0)


def check_rates(board, mhz):
    hz = mhz * 1000000
    assert board.call("SystemCoreClockGet") == hz
    assert board.call("SystemPeriphClockGet", 0) == 16000000
    # Use the actual Q16 factors, independently of the implementation's multipliers.
    for name, cycles, scale in [("SystemMicroSecLoopCnt", 6, 10**6),
                                ("SystemnsDelayFactor", 3, 10**9)]:
        factor = board.read(board.sym[name])
        assert abs(factor - hz * 65536 / (cycles * scale)) <= 1, (mhz, name, factor)


def startup(mode):
    for mhz in (64, 128, 256):
        board = Board(mode)
        if mhz != 256:
            board.write(board.osc + 36, mhz * 1000000)  # g_McuOsc.CoreFreq
        board.boot()
        assert board.read(PLL) == PLL_CODE[mhz]
        assert board.events.index(PLL) < board.events.index(PLL_START) < board.events.index(CLOAD)
        assert board.read(CLOAD) == 0x14  # VAL1 plus 4 pF
        assert board.read(0xE0082404) == 1  # ICACHE.ENABLE
        assert not set(board.events).intersection((XO_START, LF_START))
        check_rates(board, mhz)
    for mhz, code in PLL_CODE.items():
        board.write(CURRENT, code)
        board.call("SystemCoreClockUpdate")
        check_rates(board, mhz)
    board = Board(mode)
    board.write(PLL, PLL_CODE[256])
    board.write(board.osc + 36, 64000000)
    board.boot(stop=AIRCR)
    assert board.read(PLL) == PLL_CODE[64] and PLL_START not in board.events
    for rc in (True, False):
        board = Board(mode)
        board.write(CLOAD, 9)
        if rc:
            board.write(board.osc + 16, 0)  # LowPwrOsc.Type = OSC_TYPE_RC
        else:
            board.write(LF_STATUS, 0x20)   # LFXO already running
        board.boot()
        assert CLOAD not in board.events and board.read(CLOAD) == 9
    for load, encoded in [(0, 0), (94, 9), (95, 0x10), (255, 0x1F)]:
        board = Board(mode)
        board.write(CLOAD, 5)
        board.write(board.osc + 28, load)  # LowPwrOsc.LoadCap, tenths of a pF
        board.boot()
        assert board.read(CLOAD) == encoded


def clocks(mode):
    board = Board(mode, "CoreClockTest")
    board.boot()
    for root, start, stop in [("High", XO_START, XO_STOP), ("Low", LF_START, LF_STOP)]:
        clock = "System" + root + "FreqClock"
        assert board.call(clock + "Enable") == 1
        assert board.call(clock + "Enable") == 1
        board.call(clock + "Disable")
        assert board.events.count(start) == 1 and stop not in board.events
        board.call(clock + "Disable")
        board.call(clock + "Disable")
        assert board.events.count(stop) == 1
    assert board.read(CLOCK + 0x450) == 1  # LFCLK.SRCCOPY = LFXO
    board = Board(mode, "CoreClockTest")
    board.write(board.osc + 16, 0)  # LowPwrOsc.Type = OSC_TYPE_RC
    board.boot()
    assert board.call("SystemLowFreqClockEnable") == 1
    assert board.read(CLOCK + 0x450) == 0 and LF_START in board.events
    board.call("SystemLowFreqClockDisable")
    assert LF_STOP in board.events


def wake(mode):
    board = Board(mode)
    board.boot()
    cpu = board.cpu
    # Unicorn stops at WFI. Resume on the following instruction as on an IRQ.
    for mask in (0, 1):
        board.write(SCR, 6)
        cpu.reg_write(UC_ARM_REG_PRIMASK, mask)
        cpu.reg_write(UC_ARM_REG_LR, RETURN | 1)
        cpu.emu_start(board.sym["SystemSleep"], RETURN, count=100)
        pc = cpu.reg_read(UC_ARM_REG_PC)
        assert cpu.mem_read(pc - 2, 2) == b"\x30\xbf"
        assert cpu.reg_read(UC_ARM_REG_PRIMASK) == 1 and board.read(SCR) == 0
        board.run(pc)
        assert cpu.reg_read(UC_ARM_REG_PRIMASK) == mask and board.read(SCR) == 6
    cpu.reg_write(UC_ARM_REG_PRIMASK, 0)

    # Use the actual CorePowerTest callback and the secure GPIOTE20 vector.
    handler = next(v for k, v in board.sym.items() if "CorePowerTestWakeHandler" in k)
    flag = next(v for k, v in board.sym.items() if k.endswith("s_ButtonWoke"))
    assert board.read(4 * (16 + 219)) == board.sym["GPIOTE20_1_IRQHandler"]
    assert board.call("IOPinAllocateInterrupt", 6, 2, 0, 1, handler, 0) == 0xFFFFFFFF
    assert board.call("IOPinEnableInterrupt", 4, 6, 2, 0, 1, handler, 0) == 0
    board.call("IOPinSetSense", 2, 0, 1)
    assert PIN2 not in board.events
    board.call("IOPinConfig", 4, 0, 0, 0, 1, 0)
    for _ in range(2):
        assert board.call("IOPinAllocateInterrupt", 6, 4, 0, 1, handler, 0) == 4
        assert board.read(GPIOTE20 + 0x510) == 0x20801  # channel 0, P4.00, falling edge
        assert board.read(GPIOTE20 + 0x314) == 1
        cpu.mem_write(flag, b"\x00")
        board.write(GPIOTE20 + 0x100, 1)
        board.call("GPIOTE20_1_IRQHandler")
        assert cpu.mem_read(flag, 1) == b"\x01" and board.read(GPIOTE20 + 0x100) == 0
        board.call("IOPinDisableInterrupt", 4)
        assert board.read(GPIOTE20 + 0x510) == 0 and board.read(PIN4) & 0x30000 == 0
    board.call("IOPinSetSense", 4, 0, 1)
    assert board.read(PIN4) & 0x30000 == 0x30000


def power(mode):
    # Either watchdog reset is reported as SYSTEM_RESET_WDT and stays
    # available after RESETREAS has been cleared.
    for dog in (0x02, 0x04):
        board = Board(mode)
        board.write(RESET, dog)
        board.boot()
        assert board.call("SystemResetReason") == 0x04
        board.write(RESET, 0)
        assert board.call("SystemResetReason") == 0x04

    board = Board(mode)
    board.boot()
    assert board.call("SystemPowerCapabilitiesGet") == 0x3F
    assert board.call("SystemPowerModeSet", 1) == 0
    assert board.call("SystemPowerModeGet") == 0
    board.write(RESET, 0x100)
    assert board.call("SystemResetReason") == 0x100
    board.write(RESET, 0)
    assert board.call("SystemResetReason") == 0x100
    assert board.call("SystemRetRegCount") == 2
    assert board.call("SystemRetRegWrite", 1, 0x123) == 1
    assert board.call("SystemRetRegRead", 1) == 0x23
    assert board.call("SystemRetRegWrite", 2, 1) == 0

    # Cross a section boundary, release the second section and keep the last byte.
    for addr, size in [(RAM - 1, 1), (RAM, 0), (RAM + RAM_SIZE - 1, 2), (RAM, 0xFFFFFFFF)]:
        assert board.call("SystemRamRetain", addr, size, 1) == 0
    for addr, size, retain in [(RAM + 0x87FFF, 2, 1), (RAM + 0x88000, 1, 0),
                               (RAM + RAM_SIZE - 1, 1, 1)]:
        assert board.call("SystemRamRetain", addr, size, retain) == 1
    assert board.call("SystemHighFreqClockEnable") == 1
    board.call("SystemPowerOff")
    assert not set(board.events).intersection((RET, RET2, OFF))
    board.call("SystemHighFreqClockDisable")
    board.call("SystemPowerOff", stop=OFF)
    assert board.read(RET) == board.read(RET2) == 0x80010000
    assert VPR not in board.events and board.read(OFF) == 1

    # With no requests all 32 bits must clear, including the partial section.
    for size in (RAM_SIZE // 1024, 0xFFFFFFFF):
        board = Board(mode)
        board.write(FICR_RAM, size)
        board.boot()
        assert board.call("SystemRamRetain", RAM + RAM_SIZE, 1, 1) == 0
        assert board.call("SystemRamRetain", RAM + RAM_SIZE - 1, 1, 0) == 1
        board.call("SystemPowerOff", stop=OFF)
        assert board.read(RET) == board.read(RET2) == 0


if __name__ == "__main__":
    for config in ("Debug", "Release"):
        for check in (startup, clocks, wake, power):
            check(config)
            print(config, check.__name__, "PASS")
