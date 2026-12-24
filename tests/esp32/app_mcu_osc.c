/**-------------------------------------------------------------------------
@file app_mcu_osc.c
@brief Application crystal descriptor for startup_clock_test.c (TEST_APP_OSC):
the C5 startup keeps it as given.
@license MIT License
Copyright (c) 2026 I-SYST inc. All rights reserved.
----------------------------------------------------------------------------*/
#include "coredev/system_core_clock.h"

McuOsc_t g_McuOsc = {
	{OSC_TYPE_XTAL, 40000000, 30, 0}, {OSC_TYPE_RC, 32000, 5000, 0}, false
};
