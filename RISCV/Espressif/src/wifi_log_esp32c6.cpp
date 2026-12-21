/**-------------------------------------------------------------------------
@file	wifi_log_esp32c6.cpp

@brief	ESP32-C6 Wi-Fi vendor diagnostics through SysLog.

@author	Hoang Nguyen Hoan
@date	Dec. 19, 2026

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

#include "syslog.h"
#include "wifi_osi_esp32c6.h"

// These names are required by the pinned vendor archives; ordinary IOsonata
// callers use SysLog. Keep the printf ABI here, not in UART or the PHY driver.
extern "C" {
int net80211_printf(const char *pFormat, ...);
int pp_printf(const char *pFormat, ...);
int phy_printf(const char *pFormat, ...);
int mesh_printf(const char *pFormat, ...);
}

static_assert(offsetof(Esp32WifiOsi_t, _log_write) == 332, "C6 Wi-Fi log ABI");
static_assert(offsetof(Esp32WifiOsi_t, _log_writev) == 336, "C6 Wi-Fi log ABI");

static void WifiLogV(unsigned Level, const char *pTag, const char *pFormat, va_list Args)
{
	(void)pTag;
	// The archive applies its log level and supplies its own prefix/newline.
	// Forward each fragment exactly; SysLog owns storage, truncation and the
	// selected transport. A dormant SysLog consumes no output resources.
	if (Level && pFormat)
	{
		SysLogVPrintf(SysLogGet(), pFormat, Args);
	}
}

static void WifiLog(unsigned Level, const char *pTag, const char *pFormat, ...)
{
	va_list args;

	va_start(args, pFormat);
	WifiLogV(Level, pTag, pFormat, args);
	va_end(args);
}

bool Esp32WifiLogInit(Esp32WifiOsi_t *pOsi)
{
	if (pOsi == nullptr)
	{
		return false;
	}
	pOsi->_log_write = WifiLog;
	pOsi->_log_writev = WifiLogV;

	return true;
}

int net80211_printf(const char *pFormat, ...)
{
	va_list args;
	int count;

	va_start(args, pFormat);
	count = SysLogVPrintf(SysLogGet(), pFormat, args);
	va_end(args);

	return count;
}

int pp_printf(const char *pFormat, ...)
{
	va_list args;
	int count;

	va_start(args, pFormat);
	count = SysLogVPrintf(SysLogGet(), pFormat, args);
	va_end(args);

	return count;
}

int phy_printf(const char *pFormat, ...)
{
	va_list args;
	int count;

	va_start(args, pFormat);
	count = SysLogVPrintf(SysLogGet(), pFormat, args);
	va_end(args);

	return count;
}

int mesh_printf(const char *pFormat, ...)
{
	va_list args;
	int count;

	va_start(args, pFormat);
	count = SysLogVPrintf(SysLogGet(), pFormat, args);
	va_end(args);

	return count;
}
