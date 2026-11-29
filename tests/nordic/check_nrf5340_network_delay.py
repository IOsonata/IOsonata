#!/usr/bin/env python3
"""Check nRF5340 network-core delay factors and explicit calibration separation."""
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[2]
SYSTEM = ROOT / "ARM/Nordic/nRF53/nRF5340_Net/lib/src/system_nrf5340_network.c"
DELAY = ROOT / "ARM/include/idelay.h"
CAL = ROOT / "ARM/include/system_core_clock_calibration.h"
TEST = ROOT / "exemples/misc/core_clock_test.cpp"


class Nrf5340NetworkDelay(unittest.TestCase):
	@classmethod
	def setUpClass(cls):
		cls.system = SYSTEM.read_text(encoding="utf-8")
		cls.delay = DELAY.read_text(encoding="utf-8")
		cls.cal = CAL.read_text(encoding="utf-8")
		cls.test = TEST.read_text(encoding="utf-8")

	def test_original_network_lfclk_default(self):
		self.assertIn(".LowPwrOsc = { OSC_TYPE_XTAL, 32768, 20, 0 }", self.system)
		self.assertIn("__WEAK McuOsc_t g_McuOsc", self.system)
		self.assertNotIn(".LowPwrOsc = { OSC_TYPE_RC, 32768", self.system)

	def test_fixed_frequency_network_uses_port_defaults(self):
		self.assertIn("23003229UL, 3000329UL", self.system)
		self.assertIn("ArmDelayClockSetDivisors(__SYSTEM_CLOCK_DEFAULT,", self.system)
		self.assertNotIn("ArmDelayCalibrate(", self.system)
		self.assertNotIn("ArmDelayClockUpdate(&s_DelayCalibration", self.system)


	def test_hf_timer_calibration_without_dwt(self):
		self.assertIn("static inline bool ArmDelayCalibrate(", self.cal)
		self.assertIn("DWT->CYCCNT", self.cal)
		self.assertIn("DelayCalibrationMeasure(pSample)", self.test)
		self.assertIn("DelayCalibrationFromTimer(", self.cal)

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
		self.assertNotIn("ArmDelayUsLoop(", self.delay)
		self.assertNotIn("ArmDelayNsLoop(", self.delay)
		self.assertIn('" .p2align 5\\n"', ns_loop)

	def test_250ms_nominal_loop_scale(self):
		for frequency in (64000000,):
			us = frequency * 1000000 // 23003229
			ns = frequency * 1000000 // 3000329
			us_loops = (250000 * us + 999999) // 1000000
			ns_loops = (250000000 * ns + 999999999) // 1000000000
			self.assertLess(abs(us_loops * 23 - frequency // 4), 5000)
			self.assertLess(abs(ns_loops * 3 - frequency // 4), 12000)
		self.assertIn("usDelay(ms * 1000U)", self.delay)


if __name__ == "__main__":
	unittest.main()
