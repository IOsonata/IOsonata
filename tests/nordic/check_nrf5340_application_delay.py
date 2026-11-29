#!/usr/bin/env python3
"""Check nRF5340 application-core delay factors and explicit calibration separation."""
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[2]
SYSTEM = ROOT / "ARM/Nordic/nRF53/nRF5340_App/lib/src/system_nrf5340_application.c"
NETWORK = ROOT / "ARM/Nordic/nRF53/nRF5340_Net/lib/src/system_nrf5340_network.c"
DELAY = ROOT / "ARM/include/idelay.h"
CAL = ROOT / "ARM/include/system_core_clock_calibration.h"
TEST = ROOT / "exemples/misc/core_clock_test.cpp"


class Nrf5340ApplicationDelay(unittest.TestCase):
	@classmethod
	def setUpClass(cls):
		cls.system = SYSTEM.read_text(encoding="utf-8")
		cls.network = NETWORK.read_text(encoding="utf-8")
		cls.delay = DELAY.read_text(encoding="utf-8")
		cls.cal = CAL.read_text(encoding="utf-8")
		cls.test = TEST.read_text(encoding="utf-8")

	def test_default_factors_are_preserved_at_default_frequency(self):
		self.assertIn("128000000UL, 6399488UL", self.system)
		self.assertIn("64000000UL, 2908624UL", self.system)
		self.assertIn("SystemMicroSecLoopCnt = UsDelayFactor(CalcDelayFactor(cpuHz,", self.system)
		self.assertIn("SystemCoreClock = cpuHz;", self.system)
		self.assertNotIn("ArmDelayCalibrate(", self.system)
		self.assertIn("NRF_APP_CLOCK->HFCLKCTRL & ~CLOCK_HFCLKCTRL_HCLK_Msk", self.system)
		self.assertIn("SystemnsDelayFactor = NsDelayFactor(CalcDelayFactor(cpuHz,", self.system)
		self.assertIn("64000000UL, 2908624UL, 128000000UL, 6399488UL", self.system)


	def test_hf_timer_calibration_without_dwt(self):
		self.assertIn("static inline bool ArmDelayCalibrate(", self.cal)
		self.assertIn("DWT->CYCCNT", self.cal)
		self.assertIn("SystemMicroSecLoopCnt = UsDelayFactor(CalcDelayFactor(cpuHz,", self.system)
		self.assertIn("DelayCalibrationMeasure(pSample)", self.test)
		self.assertIn("DelayCalibrationFromTimer(", self.cal)

	def test_both_cores_are_dwt_free_at_runtime(self):
		for core in (self.system, self.network):
			self.assertNotIn("ArmDelayCalibrate(", core)
			self.assertNotIn("ArmDelayDwtInit(", core)
			self.assertNotIn("DWT->", core)
			self.assertTrue("CalcDelayFactor(" in core or "ArmDelayClockSetDivisors(" in core)
		self.assertIn("SystemnsDelayFactor = NsDelayFactor(CalcDelayFactor(cpuHz,", self.system)
		self.assertIn("23003229UL, 3000329UL", self.network)
		self.assertIn("64000000UL, 2908624UL", self.system)
		delay = self.delay
		start = delay.index("static inline __attribute__((always_inline)) void usDelay(")
		end = delay.index('static inline void msDelay(', start)
		for name in ("DWT->", "CoreDebug->", "ArmDelayCalibrate("):
			self.assertNotIn(name, delay[start:end])

	def test_nsdelay_owns_its_assembly(self):
		start = self.delay.index("static inline __attribute__((always_inline)) void nsDelay(")
		end = self.delay.index('static inline void msDelay(', start)
		runtime = self.delay[start:end]
		self.assertIn('" SUBS %[loops], #1\\n"', runtime)
		self.assertIn('" BGT 1b\\n"', runtime)
		self.assertNotIn("ArmDelayNsLoop(", self.delay)
		self.assertNotIn("ArmDelayUsLoop(", self.delay)
		# nsDelay is for short delays: 1000 calls of 100 us, and of 1 us
		self.assertIn("nsDelay(CORE_CLOCK_TEST_DELAY_US * 1000U / CORE_CLOCK_TEST_NS_CALLS);", self.test)
		self.assertIn("nsDelay(1000U);", self.test)

	def test_both_runtime_delays_use_original_countdowns(self):
		us_start = self.delay.index("static inline __attribute__((always_inline)) void usDelay(")
		ns_start = self.delay.index("static inline __attribute__((always_inline)) void nsDelay(")
		# Each function up to its closing brace, in any order in the header
		us_loop = self.delay[us_start:self.delay.index("\n}\n", us_start)]
		ns_loop = self.delay[ns_start:self.delay.index("\n}\n", ns_start)]
		self.assertEqual(us_loop.count('" NOP\\n"'), 10)
		for loop in (us_loop, ns_loop):
			# The count is a multiply
			self.assertIn('" MULS %[loops], ', loop)
			self.assertIn('" SUBS %[loops], #1\\n"', loop)
			self.assertIn('" BGT 1b\\n"', loop)
			self.assertNotIn("1000000", loop)
			self.assertNotIn('" BNE ', loop)
			self.assertNotIn("NRF5340", loop)
		# Each 65536 us more runs SystemMicroSecLoopCnt loops
		self.assertIn('" MOVS %[loops], %[factor]\\n"', us_loop)
		self.assertIn('" .p2align 5\\n"', ns_loop)

	def test_250ms_nominal_loop_scale(self):
		for frequency in (64000000, 128000000,):
			us_cycles = 20 if frequency == 128000000 else 22
			us = 6399488 if frequency == 128000000 else 2908624
			ns = 42664106 if frequency == 128000000 else 21330560
			us_loops = (250000 * us + 999999) // 1000000
			ns_loops = (250000000 * ns + 999999999) // 1000000000
			self.assertLess(abs(us_loops * us_cycles - frequency // 4), 5000)
			self.assertLess(abs(ns_loops * 3 - frequency // 4), 5000)
		self.assertIn("usDelay(ms * 1000U)", self.delay)


if __name__ == "__main__":
	unittest.main()
