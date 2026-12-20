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
#include "crypto/crypto.h"
#include "net/wifi.h"
#include "net/ip.h"
#include "syslog.h"
#include "board.h"
#include "wifi_config.h"

static void StationEvent(WifiDev_t *, WIFI_EVT, const WifiEvtData_t *, void *);
static void Report(uint32_t, void *);
static void Credentials(void);
static void ReportTimer(TimerDev_t *, uint32_t);
static bool ResumeConsoleTimer(void);

enum StationInput {
	STATION_INPUT_COMMAND,
	STATION_INPUT_SCAN,
	STATION_INPUT_SSID,
	STATION_INPUT_PASSWORD,
};

enum StationInputError {
	STATION_INPUT_BAD_CHAR = 1,
	STATION_INPUT_TOO_LONG = 2,
};

alignas(4) uint8_t g_AppEvtHandlerQueMem[APPEVT_HANDLER_QUE_MEMSIZE(32)];
static const IOPinCfg_t s_UartPins[] = UART_PINS;
alignas(4) static uint8_t s_UartTx[CFIFO_MEMSIZE(2048)];
alignas(4) static uint8_t s_UartRx[CFIFO_MEMSIZE(256)];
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
static const TimerCfg_t s_IpTimerCfg = {
	.DevNo = IP_TIMER_DEVNO,
	.ClkSrc = TIMER_CLKSRC_DEFAULT,
	.Freq = 1000000,
	.IntPrio = 2,
	.EvtHandler = ReportTimer,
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
	.pTimerCfg = nullptr,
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
static WifiScanResult_t s_ScanResults[32];
static uint16_t s_ScanCount;
static uint32_t s_ScanStart;
static bool s_AutoConnect;
static bool s_WaitConnect;
static bool s_WaitDhcp;
static bool s_WasReady;
static uint32_t s_WaitStart;
static int32_t s_LastError;
static volatile bool s_ReportQueued;
static uint32_t s_LastReport;
static WifiNetworkCfg_t s_Network = {
	.Ssid = WIFI_DEMO_SSID,
	.Password = WIFI_DEMO_PASSWORD,
	.Security = WIFI_SECURITY_WPA2_PSK,
};
static StationInput s_InputState;
static char s_Input[WIFI_PASSWORD_SIZE];
static unsigned s_InputLength;
static uint8_t s_InputInvalid;
static bool s_SkipLf;

static void Wipe(void *pData, size_t Length)
{
	volatile uint8_t *p = (volatile uint8_t *)pData;

	while (Length--)
	{
		*p++ = 0;
	}
}

static void InputClear(void)
{
	Wipe(s_Input, sizeof(s_Input));
	s_InputLength = 0;
	s_InputInvalid = 0;
}

static void CheckCrypto(void)
{
	// The same RFC 3610 vector used by CryptoEngineTest. This application
	// check uses the selected MCU provider and never changes provider policy.
	static const uint8_t keyBytes[16] = {
		0xC0, 0xC1, 0xC2, 0xC3, 0xC4, 0xC5, 0xC6, 0xC7,
		0xC8, 0xC9, 0xCA, 0xCB, 0xCC, 0xCD, 0xCE, 0xCF,
	};
	static const uint8_t nonce[13] = {0, 0, 0, 3, 2, 1, 0, 0xA0, 0xA1, 0xA2, 0xA3, 0xA4, 0xA5};
	static const uint8_t expected[31] = {
		0x58, 0x8C, 0x97, 0x9A, 0x61, 0xC6, 0x63, 0xD2,
		0xF0, 0x66, 0xD0, 0xC2, 0xC0, 0xF9, 0x89, 0x80,
		0x6D, 0x5F, 0x6B, 0x61, 0xDA, 0xC3, 0x84, 0x17,
		0xE8, 0xD1, 0x2C, 0xFD, 0xF9, 0x26, 0xE0,
	};
	Crypto crypto;
	CryptoKey key = {};
	uint8_t aad[8];
	uint8_t plain[23];
	uint8_t output[31] = {};
	uint8_t recovered[23] = {};
	unsigned i;
	bool seal;
	bool open;
	bool reject;

	if (!crypto.Init())
	{
		SysLogPrintf(SysLogGet(), "Crypto CCM check: provider initialization FAILED\r\n");
		return;
	}
	key.Type = CRYPTO_KEY_AES_128;
	key.Loc = CRYPTO_KEY_LOC_PLAIN;
	key.Usage = CRYPTO_KEY_USE_ENCRYPT | CRYPTO_KEY_USE_DECRYPT;
	key.Plain.pData = keyBytes;
	key.Plain.Len = sizeof(keyBytes);
	for (i = 0; i < sizeof(aad); i++)
	{
		aad[i] = i;
	}
	for (i = 0; i < sizeof(plain); i++)
	{
		plain[i] = i + sizeof(aad);
	}
	seal = crypto.Seal(CRYPTO_AEAD_AES_CCM, key, nonce, sizeof(nonce), aad, sizeof(aad),
		plain, sizeof(plain), output, output + sizeof(plain), 8) == CRYPTO_STATUS_OK &&
		!memcmp(output, expected, sizeof(expected));
	open = crypto.Open(CRYPTO_AEAD_AES_CCM, key, nonce, sizeof(nonce), aad, sizeof(aad),
		expected, sizeof(plain), recovered, expected + sizeof(plain), 8) == CRYPTO_STATUS_OK &&
		!memcmp(recovered, plain, sizeof(plain));
	memcpy(output, expected, sizeof(expected));
	output[sizeof(output) - 1] ^= 1;
	reject = crypto.Open(CRYPTO_AEAD_AES_CCM, key, nonce, sizeof(nonce), aad, sizeof(aad),
		output, sizeof(plain), recovered, output + sizeof(plain), 8) == CRYPTO_STATUS_FAIL;
	crypto.Disable();
	SysLogPrintf(SysLogGet(), "Crypto CCM check: encrypt=%s decrypt=%s reject-bad-tag=%s\r\n",
		seal ? "PASS" : "FAIL", open ? "PASS" : "FAIL", reject ? "PASS" : "FAIL");
}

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
	s_ScanCount = 0;
	s_WaitScan = true;
	s_ScanStart = TimerGetMilisecond(&s_IpTimer);
	return true;
}

static void Connect(void)
{
	bool result;

	if (!s_Network.Ssid[0])
	{
		Credentials();
		return;
	}
	result = s_Wifi.Connect(s_Network);
	if (!result)
	{
		Failure("Connect");
		return;
	}
	s_WaitConnect = true;
	s_WaitDhcp = false;
	s_WaitStart = TimerGetMilisecond(&s_IpTimer);
	SysLogPrintf(SysLogGet(), "Connecting to %s\r\n", s_Network.Ssid);
}

static void Credentials(void)
{
	WifiStatus_t status = s_Wifi.Status();

	if (!status.bReady || s_WaitScan || s_WaitConnect || status.bConnected)
	{
		SysLogPrintf(SysLogGet(), "Credential entry needs an idle station; wait for scan or use d to disconnect\r\n");
		return;
	}
	Wipe(&s_Network, sizeof(s_Network));
	s_Network.Security = WIFI_SECURITY_WPA2_PSK;
	InputClear();
	SysLogPrintf(SysLogGet(), "Credentials stay in RAM; ESC cancels.\r\n");
	if (s_ScanCount)
	{
		s_InputState = STATION_INPUT_SCAN;
		SysLogPrintf(SysLogGet(), "Network number (1-%u from scan, 0=type SSID): ", s_ScanCount);
	}
	else
	{
		s_InputState = STATION_INPUT_SSID;
		SysLogPrintf(SysLogGet(), "SSID (UTF-8, spaces and punctuation; 1-32 bytes)\r\nSSID: ");
	}
}

static void CredentialBackspace(void)
{
	unsigned first;
	unsigned length;
	uint8_t lead;

	if (!s_InputLength)
	{
		return;
	}
	first = s_InputLength - 1;
	if (s_InputState == STATION_INPUT_SSID)
	{
		// Keep the original bytes; only group complete UTF-8 characters for
		// editing. A byte outside such a sequence is deleted on its own.
		while (first && ((uint8_t)s_Input[first] & 0xC0U) == 0x80U)
		{
			first--;
		}
		length = s_InputLength - first;
		lead = (uint8_t)s_Input[first];
		if (!((length == 2 && lead >= 0xC2 && lead <= 0xDF) ||
			(length == 3 && lead >= 0xE0 && lead <= 0xEF) ||
			(length == 4 && lead >= 0xF0 && lead <= 0xF4)))
		{
			first = s_InputLength - 1;
		}
	}
	while (s_InputLength > first)
	{
		s_Input[--s_InputLength] = 0;
	}
	if (s_InputState == STATION_INPUT_SSID)
	{
		// Redraw rather than assuming a UTF-8 character occupies one column.
		SysLogPrintf(SysLogGet(), "\rSSID: %s                                \rSSID: %s", s_Input, s_Input);
	}
	else if (s_InputState == STATION_INPUT_SCAN)
	{
		SysLogPrintf(SysLogGet(), "\b \b");
	}
}

static void CredentialByte(uint8_t Value)
{
	unsigned limit = s_InputState == STATION_INPUT_SSID ? WIFI_SSID_SIZE - 1 : WIFI_PASSWORD_SIZE - 1;
	unsigned i;
	unsigned selection = 0;
	bool valid;
	char c;

	if (Value == 27 || Value == 3)
	{
		InputClear();
		Wipe(&s_Network, sizeof(s_Network));
		s_Network.Security = WIFI_SECURITY_WPA2_PSK;
		s_InputState = STATION_INPUT_COMMAND;
		SysLogPrintf(SysLogGet(), "\r\nCredential entry cancelled; c=configure\r\n");
		return;
	}
	if (Value == '\b' || Value == 127)
	{
		CredentialBackspace();
		return;
	}
	if (s_InputState == STATION_INPUT_SCAN)
	{
		limit = 2;
	}
	if (Value != '\r' && Value != '\n')
	{
		if (Value < 32 || (s_InputState != STATION_INPUT_SSID && Value > 126))
		{
			s_InputInvalid |= STATION_INPUT_BAD_CHAR;
			return;
		}
		if (s_InputLength == limit)
		{
			s_InputInvalid |= STATION_INPUT_TOO_LONG;
			return;
		}
		s_Input[s_InputLength++] = (char)Value;
		if (s_InputState != STATION_INPUT_PASSWORD)
		{
			SysLogPrintf(SysLogGet(), "%c", Value);
		}
		return;
	}
	// Blank lines and extra command terminators must not reject an empty
	// password before the user has entered it. Validation still requires 8.
	if (!s_InputLength && !s_InputInvalid)
	{
		return;
	}
	if (s_InputState == STATION_INPUT_SCAN)
	{
		valid = !s_InputInvalid;
		for (i = 0; i < s_InputLength; i++)
		{
			c = s_Input[i];
			valid &= c >= '0' && c <= '9';
			selection = selection * 10U + (unsigned)(c - '0');
		}
		InputClear();
		if (!valid || selection > s_ScanCount ||
			(selection && !s_ScanResults[selection - 1].Ssid[0]))
		{
			SysLogPrintf(SysLogGet(), "\r\nChoose a listed nonempty SSID, or 0 to type it.\r\nNetwork number (1-%u, 0=type SSID): ", s_ScanCount);
			return;
		}
		if (!selection)
		{
			s_InputState = STATION_INPUT_SSID;
			SysLogPrintf(SysLogGet(), "\r\nSSID (UTF-8, spaces and punctuation; 1-32 bytes)\r\nSSID: ");
			return;
		}
		memcpy(s_Network.Ssid, s_ScanResults[selection - 1].Ssid, sizeof(s_Network.Ssid));
		s_InputState = STATION_INPUT_PASSWORD;
		SysLogPrintf(SysLogGet(), "\r\nSelected SSID: %s\r\nPassword (not echoed): ", s_Network.Ssid);
		return;
	}
	if (s_InputState == STATION_INPUT_SSID)
	{
		if (s_InputInvalid)
		{
			SysLogPrintf(SysLogGet(), "\r\nSSID rejected: retained=%u bytes, control-input=%u, over-32-bytes=%u.\r\n",
				s_InputLength, !!(s_InputInvalid & STATION_INPUT_BAD_CHAR),
				!!(s_InputInvalid & STATION_INPUT_TOO_LONG));
			InputClear();
			SysLogPrintf(SysLogGet(), "Re-enter the complete SSID (1-32 bytes). SSID: ");
			return;
		}
		memcpy(s_Network.Ssid, s_Input, s_InputLength + 1);
		InputClear();
		s_InputState = STATION_INPUT_PASSWORD;
		SysLogPrintf(SysLogGet(), "\r\nPassword (not echoed): ");
		return;
	}
	valid = !s_InputInvalid && s_InputLength >= 8;
	if (s_InputLength == 64)
	{
		for (i = 0; i < s_InputLength; i++)
		{
			c = s_Input[i];
			valid &= (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F');
		}
	}
	if (!valid)
	{
		SysLogPrintf(SysLogGet(), "\r\nPassword rejected: retained=%u printable characters, control/non-ASCII-input=%u, over-64-characters=%u.\r\n",
			s_InputLength, !!(s_InputInvalid & STATION_INPUT_BAD_CHAR),
			!!(s_InputInvalid & STATION_INPUT_TOO_LONG));
		InputClear();
		SysLogPrintf(SysLogGet(), "Use 8-63 printable ASCII characters (digits allowed), or 64 hex PMK digits. Password: ");
		return;
	}
	memcpy(s_Network.Password, s_Input, s_InputLength + 1);
	InputClear();
	s_InputState = STATION_INPUT_COMMAND;
	SysLogPrintf(SysLogGet(), "\r\n");
	Connect();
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
			s_WaitScan = false;
			s_AutoConnect = false;
			SysLogPrintf(SysLogGet(), "Disconnected: reason=%u; r=reconnect\r\n", pData->Reason);
			break;
	}
}

static void ConsoleByte(uint8_t Command)
{
	if (s_SkipLf)
	{
		s_SkipLf = false;
		if (Command == '\n')
		{
			return;
		}
	}
	s_SkipLf = Command == '\r';
	if (s_InputState != STATION_INPUT_COMMAND)
	{
		CredentialByte(Command);
		return;
	}
	switch (Command)
	{
		case 'c':
			Credentials();
			break;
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
				if (!ResumeConsoleTimer())
				{
					SysLogPrintf(SysLogGet(), "Console timer restart failed; reset required\r\n");
				}
			}
			s_AutoConnect = false;
			s_WaitScan = false;
			s_WaitConnect = false;
			s_WaitDhcp = false;
			InputClear();
			Wipe(&s_Network, sizeof(s_Network));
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

static void Report(uint32_t, void *)
{
	WifiStatus_t status;
	uint16_t i;
	uint8_t address[4];
	uint8_t command;
	uint32_t now;
	bool ready;

	s_ReportQueued = false;
	if (s_ScanDone)
	{
		s_ScanDone = false;
		s_ScanCount = sizeof(s_ScanResults) / sizeof(s_ScanResults[0]);
		if (!s_Wifi.ScanResults(s_ScanResults, &s_ScanCount))
		{
			s_ScanCount = 0;
			Failure("Read scan results");
		}
		for (i = 0; i < s_ScanCount; i++)
		{
			SysLogPrintf(SysLogGet(), "AP %u: %s channel=%u RSSI=%d security=%u\r\n",
				i + 1, s_ScanResults[i].Ssid, s_ScanResults[i].Channel,
				s_ScanResults[i].Rssi, s_ScanResults[i].Security);
		}
		if (s_AutoConnect)
		{
			s_AutoConnect = false;
			Connect();
		}
	}
	// Drain a bounded input batch so a pasted SSID/password pair fits in the
	// application's RX FIFO. All input, station and IP work stays on AppRun.
	for (i = 0; i < 128; i++)
	{
		if (s_Uart.Rx(0, &command, 1) != 1)
		{
			break;
		}
		ConsoleByte(command);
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

static bool ResumeConsoleTimer(void)
{
	// IpInit owns trigger 0 while IP is running. After IpClose (including a
	// failed IP start), keep console commands available using the same alarm.
	if (s_IpTimer.FindAvailTrigger(&s_IpTimer) != 0)
	{
		return true;
	}
	return msTimerEnableTrigger(&s_IpTimer, 0, 100,
		TIMER_TRIG_TYPE_CONTINUOUS, nullptr, nullptr) != 0;
}

static void ReportTimer(TimerDev_t *pTimer, uint32_t Event)
{
	uint32_t now;

	if (!(Event & TIMER_EVT_TRIGGER(0)) || s_ReportQueued)
	{
		return;
	}
	now = TimerGetMilisecond(pTimer);
	if ((uint32_t)(now - s_LastReport) >= 100U)
	{
		s_ReportQueued = true;
		if (AppEvtHandlerQue(0, nullptr, Report))
		{
			s_LastReport = now;
		}
		else
		{
			s_ReportQueued = false;
		}
	}
}

int main()
{
	bool timerReady;

	AppEvtHandlerInit(g_AppEvtHandlerQueMem, sizeof(g_AppEvtHandlerQueMem));
	if (!s_Uart.Init(s_UartCfg))
	{
		return 1;
	}
	SysLogInit(SysLogGet(), &s_LogCfg, (DevIntrf_t *)s_Uart, 0, nullptr, 0);
	SysLogPrintf(SysLogGet(), "Wi-Fi station: WPA2-Personal, DHCP\r\n");
	SysLogPrintf(SysLogGet(), "Commands: c=credentials s=scan r=connect d=disconnect q=close\r\n");
	CheckCrypto();
	timerReady = TimerInit(&s_IpTimer, &s_IpTimerCfg);
	if (!timerReady)
	{
		SysLogPrintf(SysLogGet(), "IP timer device initialization failed\r\n");
	}
	else if (TimerGetMaxTrigger(&s_IpTimer) < 1 || !ResumeConsoleTimer())
	{
		SysLogPrintf(SysLogGet(), "Console timer trigger 0 initialization failed\r\n");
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
	if (timerReady && TimerGetMaxTrigger(&s_IpTimer) > 0 && !ResumeConsoleTimer())
	{
		SysLogPrintf(SysLogGet(), "Console timer restart failed; reset required\r\n");
	}
	AppRun();

	return 0;
}
