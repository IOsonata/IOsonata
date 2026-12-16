/**-------------------------------------------------------------------------
@file	phy_esp32c6.cpp

@brief	ESP32-C6 radio PHY crystal reference for Bluetooth and Wi-Fi.

@author	Hoang Nguyen Hoan
@date	Dec. 16, 2026

@license

MIT License

Copyright (c) 2026, I-SYST inc., all rights reserved

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.

----------------------------------------------------------------------------*/

#include "coredev/system_core_clock.h"
#include "phy_esp32c6.h"

// phy_get_xtal_freq uses whole MHz to select the crystal setting and
// programs PCR_XTAL_TICK_NUM with MHz - 1. Reject RC before radio startup.
int rtc_clk_xtal_freq_get(void)
{
	const OscDesc_t *osc = GetHighFreqOscDesc();

	if ((osc->Type != OSC_TYPE_XTAL && osc->Type != OSC_TYPE_TCXO) ||
		osc->Freq % 1000000U != 0U)
	{
		return 0;
	}

	return osc->Freq / 1000000U;
}
