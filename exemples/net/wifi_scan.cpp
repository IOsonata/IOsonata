/**-------------------------------------------------------------------------
@file	wifi_scan.cpp

@brief	List nearby Wi-Fi access points on the UART.

@author	Hoang Nguyen Hoan
@date	Jan. 2, 2027

@license

MIT License

Copyright (c) 2027, I-SYST inc., all rights reserved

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
#include "app_evt_handler.h"
#include "coredev/iopincfg.h"
#include "coredev/uart.h"
#include "net/wifi.h"
#include "syslog.h"
#include "board.h"

static void StationEvent(WifiDev_t *pDev, WIFI_EVT Event, const WifiEvtData_t *pData, void *pContext);
static void Report(uint32_t Event, void *pContext);

alignas(4) uint8_t g_AppEvtHandlerQueMem[APPEVT_HANDLER_QUE_MEMSIZE(16)];

static const IOPinCfg_t s_UartPins[] = UART_PINS;
alignas(4) static uint8_t s_UartTx[CFIFO_MEMSIZE(2048)];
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
	.bFifoBlocking = true,	// SysLog retries unsent scan output on TX_READY.
	.TxMemSize = sizeof(s_UartTx),
	.pTxMem = s_UartTx,
};

static const WifiCfg_t s_WifiCfg = {
	.DevNo = WIFI_DEVNO,
	.Country = WIFI_COUNTRY,
	.WifiEvtCB = StationEvent,
};

alignas(4) static uint8_t s_LogMem[SYSLOG_MEMSIZE(48, 128)];
static const SysLogCfg_t s_LogCfg = {
	.pMem = s_LogMem,
	.MemSize = sizeof(s_LogMem),
	.RecordLen = 128,
	.bBlocking = false,
};

static UART s_Uart;
static Wifi s_Wifi;
static WifiScanResult_t s_Results[32];

static void StationEvent(WifiDev_t *pDev, WIFI_EVT Event, const WifiEvtData_t *pData, void *pContext)
{
	if (Event == WIFI_EVT_SCAN_DONE)
	{
		// Read the list and release the station after the callback returns.
		if (!AppEvtHandlerQue(pData->Status, nullptr, Report))
		{
			SysLogPrintf(SysLogGet(), "Scan report queue full\r\n");
		}
	}
}

static void Report(uint32_t Event, void *pContext)
{
	uint16_t count = sizeof(s_Results) / sizeof(s_Results[0]);
	uint16_t i;
	uint8_t *p;
	char *pName;

	if (Event || !s_Wifi.ScanResults(s_Results, &count))
	{
		SysLogPrintf(SysLogGet(), "Scan failed, error %ld\r\n", (long)s_Wifi.Status().Error);
	}
	else
	{
		SysLogPrintf(SysLogGet(), "Scan complete, %u APs\r\n", count);
		for (i = 0; i < count; i++)
		{
			p = s_Results[i].Bssid;
			pName = s_Results[i].Ssid;
			while (*pName)
			{
				if ((uint8_t)*pName < 32 || *pName == 127)
				{
					*pName = '?';
				}
				pName++;
			}
			SysLogPrintf(SysLogGet(), "%02x:%02x:%02x:%02x:%02x:%02x ch %u RSSI %d security %u %s\r\n",
						 p[0], p[1], p[2], p[3], p[4], p[5], s_Results[i].Channel,
						 s_Results[i].Rssi, s_Results[i].Security, s_Results[i].Ssid);
		}
	}
	if (!s_Wifi.Close())
	{
		SysLogPrintf(SysLogGet(), "Wi-Fi close failed, error %ld\r\n", (long)s_Wifi.Status().CloseError);
	}
	else
	{
		SysLogPrintf(SysLogGet(), "Wi-Fi stopped\r\n");
	}
}

int main()
{
	WifiStatus_t status;

	AppEvtHandlerInit(g_AppEvtHandlerQueMem, sizeof(g_AppEvtHandlerQueMem));
	if (!s_Uart.Init(s_UartCfg))
	{
		return 1;
	}
	SysLogInit(SysLogGet(), &s_LogCfg, (DevIntrf_t *)s_Uart, 0, nullptr, 0);
	SysLogPrintf(SysLogGet(), "WifiScan\r\n");
	if (!s_Wifi.Init(s_WifiCfg))
	{
		status = s_Wifi.Status();
		SysLogPrintf(SysLogGet(), "Wi-Fi initialization failed, error %ld close %ld\r\n",
					 (long)status.Error, (long)status.CloseError);
	}
	else if (!s_Wifi.Scan())
	{
		Report(1, nullptr);
	}
	else
	{
		SysLogPrintf(SysLogGet(), "Scanning\r\n");
	}
	AppRun();

	return 0;
}
