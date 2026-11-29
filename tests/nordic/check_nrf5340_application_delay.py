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
		self.assertIn("SystemMicroSecLoopCnt = CalcDelayFactor(cpuHz,", self.system)
		self.assertIn("SystemCoreClock = cpuHz;", self.system)
		self.assertNotIn("ArmDelayCalibrate(", self.system)
		self.assertIn("NRF_APP_CLOCK->HFCLKCTRL & ~CLOCK_HFCLKCTRL_HCLK_Msk", self.system)
		self.assertIn("SystemnsDelayFactor = CalcDelayFactor(cpuHz,", self.system)
		self.assertIn("64000000UL, 2908624UL, 128000000UL, 6399488UL", self.system)


	def test_hf_timer_calibration_without_dwt(self):
		self.assertIn("static inline bool ArmDelayCalibrate(", self.cal)
		self.assertIn("DWT->CYCCNT", self.cal)
		self.assertIn("SystemMicroSecLoopCnt = CalcDelayFactor(cpuHz,", self.system)
		self.assertIn("DelayCalibrationMeasure(pSample)", self.test)
		self.assertIn("DelayCalibrationFromTimer(", self.cal)

	def test_both_cores_are_dwt_free_at_runtime(self):
		for core in (self.system, self.network):
			self.assertNotIn("ArmDelayCalibrate(", core)
			self.assertNotIn("ArmDelayDwtInit(", core)
			self.assertNotIn("DWT->", core)
			self.assertTrue("CalcDelayFactor(" in core or "ArmDelayClockSetDivisors(" in core)
		self.assertIn("SystemnsDelayFactor = CalcDelayFactor(cpuHz,", self.system)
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
		self.assertIn('" SUBS r2, #1\\n"', runtime)
		self.assertIn('" BGT 1b\\n"', runtime)
		self.assertNotIn("ArmDelayNsLoop(", self.delay)
		self.assertNotIn("ArmDelayUsLoop(", self.delay)
		self.assertIn("nsDelay(100000000U);", self.test)

	def test_both_runtime_delays_use_original_countdowns(self):
		us_start = self.delay.index("static inline __attribute__((always_inline)) void usDelay(")
		ns_start = self.delay.index("static inline __attribute__((always_inline)) void nsDelay(")
		# Each function up to its closing brace, in any order in the header
		us_loop = self.delay[us_start:self.delay.index("\n}\n", us_start)]
		ns_loop = self.delay[ns_start:self.delay.index("\n}\n", ns_start)]
		# One countdown for the Cortex-M0 and M0+, one for the M3 and above,
		# each from its fetch block alignment to its BGT
		for loop, nops in ((us_loop, 10), (ns_loop, 0)):
			blocks = [part.split('" BGT 1b\\n"')[0]
				for part in loop.split('".p2align 5\\n"')[1:]]
			self.assertEqual(len(blocks), 2)
			self.assertEqual(loop.count('" BGT 1b\\n"'), 2)
			for block in blocks:
				self.assertIn('"1:\\n"', block)
				self.assertEqual(block.count('" NOP\\n"'), nops)
				self.assertEqual(block.count('" SUBS r2, #1\\n"'), 1)
				self.assertNotIn('" B', block)
			self.assertNotIn("NRF5340", loop)
		# A 64-bit count runs in chunks of INT32_MAX, as BGT is signed: the
		# Cortex-M0 usDelay and the Cortex-M3 delays
		chunk = '" LSLS r2, r2, #31\\n"\n\t\t" SUBS r2, #1\\n"'
		self.assertEqual(us_loop.count(chunk), 1)
		for loop in (us_loop, ns_loop):
			self.assertEqual(loop.count('" MVNNE r2, #0x80000000\\n"'), 1)
		self.assertIn('".p2align 5\\n"', ns_loop)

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
