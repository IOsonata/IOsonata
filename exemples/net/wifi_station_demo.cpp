/**-------------------------------------------------------------------------
@file	wifi_station_demo.cpp

@brief	Shared Wi-Fi station example using the portable frame interface and IP service.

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

#include <string.h>
#include "app_evt_handler.h"
#include "coredev/uart.h"
#include "net/wifi.h"
#include "net/ip.h"
#include "syslog.h"
#include "board.h"
#include "wifi_config.h"

static void StationEvent(WifiDev_t *, WIFI_EVT, const WifiEvtData_t *, void *);
static void Report(uint32_t, void *);

alignas(4) uint8_t g_AppEvtHandlerQueMem[APPEVT_HANDLER_QUE_MEMSIZE(32)];
static const IOPinCfg_t s_UartPins[] = UART_PINS;
alignas(4) static uint8_t s_UartTx[CFIFO_MEMSIZE(2048)];
alignas(4) static uint8_t s_UartRx[CFIFO_MEMSIZE(64)];
static const UARTCfg_t s_UartCfg = {
	.DevNo = UART_DEVNO,
	.pIOPinMap = s_UartPins,
	.NbIOPins = sizeof(s_UartPins) / sizeof(s_UartPins[0]),
	.Rate = 1000000,
	.DataBits = 8,
	.Parity = UART_PARITY_NONE,
	.StopBits = 1,
	.FlowControl = UART_FLWCTRL_NONE,
	.bIntMode = true,
	.IntPrio = 2,
	.bFifoBlocking = false,
	.RxMemSize = sizeof(s_UartRx),
	.pRxMem = s_UartRx,
	.TxMemSize = sizeof(s_UartTx),
	.pTxMem = s_UartTx,
};
static const TimerCfg_t s_WifiTimerCfg = {
	.DevNo = WIFI_TIMER_DEVNO,
	.ClkSrc = TIMER_CLKSRC_DEFAULT,
	.Freq = 1000000,
	.IntPrio = 2,
};
static const TimerCfg_t s_IpTimerCfg = {
	.DevNo = IP_TIMER_DEVNO,
	.ClkSrc = TIMER_CLKSRC_DEFAULT,
	.Freq = 1000000,
	.IntPrio = 2,
};
// Initial C6 pool profile. Verify its high-water demand on the board before
// reducing it. All radio and supplicant allocations use these fixed buffers.
alignas(8) static uint8_t s_Pool64[64 * 32];
alignas(8) static uint8_t s_Pool128[128 * 32];
alignas(8) static uint8_t s_Pool256[256 * 32];
alignas(8) static uint8_t s_Pool512[512 * 32];
alignas(8) static uint8_t s_Pool2048[2048 * 32];
alignas(8) static uint8_t s_Pool8192[8192 * 4];
alignas(8) static uint8_t s_Pool16384[16384 * 2];
static const WifiMemPoolCfg_t s_Pools[] = {
	{s_Pool64, 64, 32},
	{s_Pool128, 128, 32},
	{s_Pool256, 256, 32},
	{s_Pool512, 512, 32},
	{s_Pool2048, 2048, 32},
	{s_Pool8192, 8192, 4},
	{s_Pool16384, 16384, 2},
};
static const WifiCfg_t s_WifiCfg = {
	.DevNo = WIFI_DEVNO,
	.pPools = s_Pools,
	.PoolCount = sizeof(s_Pools) / sizeof(s_Pools[0]),
	.pTimerCfg = &s_WifiTimerCfg,
	.Country = WIFI_DEMO_COUNTRY,
	.WifiEvtCB = StationEvent,
};
static const IpCfg_t s_IpCfg = {.bDhcp = true};
alignas(4) static uint8_t s_LogMem[SYSLOG_MEMSIZE(64, 192)];
static const SysLogCfg_t s_LogCfg = {
	.pMem = s_LogMem,
	.MemSize = sizeof(s_LogMem),
	.RecordLen = 192,
	.bBlocking = false,
};
static UART s_Uart;
static Wifi s_Wifi;
static TimerDev_t s_IpTimer;
static bool s_IpStarted;
static bool s_ScanDone;
static bool s_WaitScan;
static uint32_t s_ScanStart;
static bool s_AutoConnect;
static bool s_WaitConnect;
static bool s_WaitDhcp;
static bool s_WasReady;
static uint32_t s_WaitStart;
static int32_t s_LastError;
static volatile bool s_ReportQueued;

static void Failure(const char *pOperation)
{
	WifiStatus_t status = s_Wifi.Status();

	SysLogPrintf(SysLogGet(), "%s failed: error=%ld close=%ld owned=%u\r\n",
		pOperation, (long)status.Error, (long)status.CloseError, status.bOwned);
}

static bool Scan(void)
{
	if (!s_Wifi.Scan())
	{
		Failure("Scan");
		return false;
	}
	s_WaitScan = true;
	s_ScanStart = TimerGetMilisecond(&s_IpTimer);
	return true;
}

static void Connect(void)
{
	WifiNetworkCfg_t cfg = {
		.Ssid = WIFI_DEMO_SSID,
		.Password = WIFI_DEMO_PASSWORD,
		.Security = WIFI_SECURITY_WPA2_PSK,
	};
	volatile uint8_t *wipe = (volatile uint8_t *)&cfg;
	bool result;
	size_t i;

	if (!cfg.Ssid[0])
	{
		SysLogPrintf(SysLogGet(), "Set SSID/password in wifi_config.h; scan-only mode\r\n");
		return;
	}
	result = s_Wifi.Connect(cfg);
	for (i = 0; i < sizeof(cfg); i++)
	{
		wipe[i] = 0;
	}
	if (!result)
	{
		Failure("Connect");
		return;
	}
	s_WaitConnect = true;
	s_WaitDhcp = false;
	s_WaitStart = TimerGetMilisecond(&s_IpTimer);
	SysLogPrintf(SysLogGet(), "Connecting to %s\r\n", WIFI_DEMO_SSID);
}

static void StationEvent(WifiDev_t *, WIFI_EVT Event, const WifiEvtData_t *pData, void *)
{
	switch (Event)
	{
		case WIFI_EVT_STARTED:
			SysLogPrintf(SysLogGet(), "Station started\r\n");
			break;
		case WIFI_EVT_STOPPED:
			s_WaitConnect = false;
			s_WaitDhcp = false;
			s_WaitScan = false;
			SysLogPrintf(SysLogGet(), "Station stopped\r\n");
			break;
		case WIFI_EVT_SCAN_DONE:
			s_WaitScan = false;
			SysLogPrintf(SysLogGet(), "Scan complete: status=%ld found=%u\r\n",
				(long)pData->Status, pData->Count);
			s_ScanDone = true;
			break;
		case WIFI_EVT_CONNECTED:
			s_WaitConnect = false;
			s_WaitDhcp = true;
			s_WaitStart = TimerGetMilisecond(&s_IpTimer);
			SysLogPrintf(SysLogGet(), "Connected: %s channel=%u; waiting for DHCP\r\n",
				pData->Ssid, pData->Channel);
			break;
		case WIFI_EVT_DISCONNECTED:
			s_WaitConnect = false;
			s_WaitDhcp = false;
			SysLogPrintf(SysLogGet(), "Disconnected: reason=%u; r=reconnect\r\n", pData->Reason);
			break;
	}
}

static void Report(uint32_t, void *)
{
	WifiScanResult_t records[8];
	WifiStatus_t status;
	uint16_t count = sizeof(records) / sizeof(records[0]);
	uint16_t i;
	uint8_t address[4];
	uint8_t command;
	uint32_t now;
	bool ready;

	s_ReportQueued = false;
	if (s_ScanDone)
	{
		s_ScanDone = false;
		if (!s_Wifi.ScanResults(records, &count))
		{
			Failure("Read scan results");
		}
		for (i = 0; i < count; i++)
		{
			SysLogPrintf(SysLogGet(), "AP %s channel=%u RSSI=%d security=%u\r\n",
				records[i].Ssid, records[i].Channel, records[i].Rssi, records[i].Security);
		}
		if (s_AutoConnect)
		{
			s_AutoConnect = false;
			Connect();
		}
	}
	// Read one buffered command per pass; all station/IP work stays on AppRun.
	if (s_Uart.Rx(0, &command, 1) == 1)
	{
		switch (command)
		{
			case 'r':
				Connect();
				break;
			case 's':
				Scan();
				break;
			case 'd':
				if (!s_Wifi.Disconnect())
				{
					Failure("Disconnect");
				}
				break;
			case 'q':
				if (s_IpStarted)
				{
					IpClose();
					s_IpStarted = false;
				}
				s_AutoConnect = false;
				s_WaitScan = false;
				s_WaitConnect = false;
				s_WaitDhcp = false;
				if (!s_Wifi.Close())
				{
					Failure("Close; q=retry");
				}
				else
				{
					SysLogPrintf(SysLogGet(), "Closed; reset to start again\r\n");
				}
				break;
		}
	}
	status = s_Wifi.Status();
	if (status.Error != s_LastError)
	{
		s_LastError = status.Error;
		if (status.Error)
		{
			Failure("Station");
		}
	}
	ready = s_IpStarted && IpReady();
	if (ready != s_WasReady)
	{
		s_WasReady = ready;
		if (ready && IpAddress(address))
		{
			s_WaitDhcp = false;
			SysLogPrintf(SysLogGet(), "IPv4 %u.%u.%u.%u\r\n",
				address[0], address[1], address[2], address[3]);
		}
		else
		{
			SysLogPrintf(SysLogGet(), "IP down\r\n");
		}
	}
	now = TimerGetMilisecond(&s_IpTimer);
	if (s_WaitScan && (uint32_t)(now - s_ScanStart) >= 30000U)
	{
		s_WaitScan = false;
		s_AutoConnect = false;
		SysLogPrintf(SysLogGet(), "Scan timeout after 30 s; q=close\r\n");
	}
	if ((s_WaitConnect || s_WaitDhcp) && (uint32_t)(now - s_WaitStart) >= 30000U)
	{
		SysLogPrintf(SysLogGet(), "%s timeout after 30 s; d=disconnect then r=connect\r\n",
			s_WaitConnect ? "Connection" : "DHCP");
		s_WaitConnect = false;
		s_WaitDhcp = false;
	}
}

static void ReportTimer(TimerDev_t *, int, void *)
{
	if (!s_ReportQueued)
	{
		s_ReportQueued = true;
		if (!AppEvtHandlerQue(0, nullptr, Report))
		{
			s_ReportQueued = false;
		}
	}
}

int main()
{
	AppEvtHandlerInit(g_AppEvtHandlerQueMem, sizeof(g_AppEvtHandlerQueMem));
	if (!s_Uart.Init(s_UartCfg))
	{
		return 1;
	}
	SysLogInit(SysLogGet(), &s_LogCfg, (DevIntrf_t *)s_Uart, 0, nullptr, 0);
	SysLogPrintf(SysLogGet(), "Wi-Fi station: WPA2-Personal, DHCP\r\n");
	SysLogPrintf(SysLogGet(), "Commands: s=scan r=connect d=disconnect q=close\r\n");
	if (!TimerInit(&s_IpTimer, &s_IpTimerCfg) ||
		!msTimerEnableTrigger(&s_IpTimer, 1, 100, TIMER_TRIG_TYPE_CONTINUOUS, ReportTimer, nullptr))
	{
		SysLogPrintf(SysLogGet(), "IP/console timer initialization failed\r\n");
	}
	else if (!s_Wifi.Init(s_WifiCfg))
	{
		Failure("Station initialization");
	}
	else if (!IpInit(&s_IpCfg, (WifiDev_t *)s_Wifi, &s_IpTimer, 0))
	{
		SysLogPrintf(SysLogGet(), "IP initialization failed; closing station\r\n");
		if (!s_Wifi.Close())
		{
			Failure("Close; q=retry");
		}
	}
	else
	{
		s_IpStarted = true;
		s_AutoConnect = true;
		if (!Scan())
		{
			s_AutoConnect = false;
			SysLogPrintf(SysLogGet(), "Initial scan failed; r=connect\r\n");
		}
	}
	AppRun();

	return 0;
}
