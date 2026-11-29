#!/usr/bin/env python3
"""Check the Nordic nRF52 delay calibration used by ClockDemo.

The constants calibrate assembly delay loops against nRF52832 hardware.
This checks fixed-point scaling and source assignments, not actual timing
on hardware. The nanosecond factor uses the measured effective loop rate.
"""
from pathlib import Path
import re
import unittest

ROOT = Path(__file__).resolve().parents[2]
SYSTEM = ROOT / "ARM/Nordic/nRF52/src/system_nrf52.c"
DELAY = ROOT / "ARM/include/idelay.h"


class Nrf52DelayCalibration(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.system = SYSTEM.read_text(encoding="utf-8")
        cls.delay = DELAY.read_text(encoding="utf-8")

    def test_measured_nrf52832_factor_is_retained(self):
        self.assertIn("ArmDelayClockSetDivisors(SystemCoreClock,", self.system)
        self.assertIn("13001042UL, 3000240UL", self.system)
        self.assertIn("13001174UL, 3000210UL", self.system)
        self.assertEqual(64000000 * 1000000 // 13001042, 4922682)
        self.assertEqual(64000000 * 1000000 // 3000240, 21331626)
        self.assertIn('#include "idelay.h"', self.system)

    def test_clock_change_factor_math_is_generic(self):
        helper = (ROOT / "ARM/include/system_core_clock_calibration.h").read_text(
            encoding="utf-8")
        self.assertIn("bool ArmDelayClockSetDivisors(", helper)
        self.assertIn("usFactor = ((uint64_t)CpuHz * 1000000ULL) / UsDivisor", helper)
        self.assertIn("nsFactor = ((uint64_t)CpuHz * 1000000ULL) / NsDivisor", helper)

    def test_fixed_point_loop_units(self):
        # The counts are calculated in assembly, run_delay_count.py checks
        # them against cnt * rate / 10^6 or 10^9 rounded up on an emulator.
        self.assertIn("cnt * SystemMicroSecLoopCnt / 10^6", self.delay)
        self.assertIn("cnt * SystemnsDelayFactor / 10^9 rounded up", self.delay)
        self.assertIn("1000000 = 64 * 15625", self.delay)
        self.assertIn("1000000000 = 512 * 1953125", self.delay)
        self.assertIn("ArmDelayUs(cnt, SystemMicroSecLoopCnt);", self.delay)
        self.assertIn("ArmDelayNs(cnt, SystemnsDelayFactor);", self.delay)

    def test_250ms_scale_at_64mhz(self):
        frequency = 64000000
        us_factor = frequency * 1000000 // 13001042
        ns_factor = frequency * 1000000 // 3000240
        long_loops = (250000 * us_factor + 999999) // 1000000
        short_loops = (250000000 * ns_factor + 999999999) // 1000000000
        self.assertLess(abs(long_loops * 13001042 // 1000000 - 16000000), 128)
        # nRF52832 hardware measured 21331626 SUBS/BGT iterations/s.
        # A previous divisor of 3189000 measured 235299 us.
        self.assertLess(abs(short_loops * 3000240 // 1000 - 16000000000), 128000)


if __name__ == "__main__":
    unittest.main()
