/**-------------------------------------------------------------------------
@file	wifi_frame_test.cpp

@brief	ESP32-C6 station frame tests with a simulated radio.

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

#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "syslog.h"
#include "wifi_sta_esp32c6.h"

static int s_Status;
static int s_Received;
static int s_Changes;
static uint8_t s_Tx[NET_INTRF_FRAME_SIZE];
static uint8_t *s_PendingFrame;
static const uint8_t s_Mac[] = {2, 1, 2, 3, 4, 5};
static char s_Log[8192];
static unsigned s_LogSize;

SysLog_t *SysLogGet(void)
{
	return nullptr;
}

int SysLogPrintf(SysLog_t *, const char *pFormat, ...)
{
	va_list args;
	int count;

	va_start(args, pFormat);
	count = vsnprintf(s_Log + s_LogSize, sizeof(s_Log) - s_LogSize, pFormat, args);
	va_end(args);
	assert(count >= 0 && (unsigned)count < sizeof(s_Log) - s_LogSize);
	s_LogSize += count;
	return count;
}

static void CheckDhcpTrace(DevIntrf_t *pDev)
{
	uint8_t frame[286] = {};
	uint8_t rx[sizeof(frame)];
	unsigned before;
	unsigned i;

	frame[12] = 8;
	frame[14] = 0x45;
	frame[16] = 1;
	frame[17] = 16; // IPv4 total: 20 + 8 + 244.
	frame[23] = 17;
	frame[42] = 1;
	frame[43] = 1;
	frame[44] = 6;
	memcpy(frame + 46, "\x12\x34\x56\x78", 4);
	memcpy(frame + 70, s_Mac, sizeof(s_Mac));
	frame[35] = 68;
	frame[37] = 67;
	frame[39] = 252;
	memcpy(frame + 278, "\x63\x82\x53\x63\x35\x01\x01\xff", 8);
	before = s_LogSize;
	for (i = 14; i < sizeof(frame); i++)
	{
		assert(DeviceIntrfTx(pDev, 0, frame, i) == (int)i);
	}
	assert(!strstr(s_Log + before, "DHCP TX type="));
	assert(strstr(s_Log + before, "reason=IP-length"));
	// A new link starts a fresh, bounded capture after the malformed inputs.
	Esp32WifiLink((NetIntrfDev_t *)pDev->pDevData, false);
	Esp32WifiLink((NetIntrfDev_t *)pDev->pDevData, true);
	before = s_LogSize;
	assert(DeviceIntrfTx(pDev, 0, frame, sizeof(frame)) == sizeof(frame));
	assert(strstr(s_Log + before, "DHCP TX type=1 bytes=286 accepted=1"));
	assert(strstr(s_Log + before, "xid=12345678 op=1 flags=0000 client=1 transaction=1 IP-sum=bad UDP-sum=none"));
	s_Status = -1;
	assert(!DeviceIntrfTx(pDev, 0, frame, sizeof(frame)));
	assert(strstr(s_Log + before, "DHCP TX type=1 bytes=286 accepted=0"));
	s_Status = 0;
	frame[35] = 67;
	frame[37] = 68;
	frame[284] = 2;
	frame[42] = 2;
	Esp32WifiReceive(frame, sizeof(frame));
	assert(DeviceIntrfRx(pDev, 0, rx, sizeof(rx)) == sizeof(frame));
	assert(!memcmp(frame, rx, sizeof(frame)));
	assert(strstr(s_Log + before, "DHCP RX type=2 bytes=286 delivered to IP"));
	assert(strstr(s_Log + before, "DHCP RX xid=12345678 op=2"));
	before = s_LogSize;
	frame[283] = 255; // Option length exceeds the bounded UDP payload.
	assert(DeviceIntrfTx(pDev, 0, frame, sizeof(frame)) == sizeof(frame));
	assert(strstr(s_Log + before, "message type unavailable"));
	frame[283] = 1;
	for (i = 0; i < 20; i++)
	{
		assert(DeviceIntrfTx(pDev, 0, frame, sizeof(frame)) == sizeof(frame));
	}
	before = s_LogSize;
	assert(DeviceIntrfTx(pDev, 0, frame, sizeof(frame)) == sizeof(frame));
	assert(before == s_LogSize); // Per-packet logging stops after eight messages.
	// Observations do not reject bad checksums, other-client replies or
	// truncated DHCP. IP remains responsible for its normal input checks.
	frame[46] ^= 1;
	frame[70] ^= 1;
	frame[40] = 1;
	before = s_LogSize;
	Esp32WifiReceive(frame, sizeof(frame));
	assert(DeviceIntrfRx(pDev, 0, rx, sizeof(rx)) == sizeof(frame));
	assert(strstr(s_Log + before, "client=0 transaction=0 IP-sum=bad UDP-sum=bad"));
	assert(!memcmp(frame, rx, sizeof(frame)));
	Esp32WifiReceiveReport();
	assert(strstr(s_Log + before, "Ethernet types IPv4=2 ARP=0 IPv6=0 other=0"));
}

bool Esp32WifiProcess(void)
{
	if (s_PendingFrame)
	{
		Esp32WifiReceive(s_PendingFrame, 64);
		s_PendingFrame = nullptr;
	}
	return false;
}

void Esp32PhyMac(uint8_t *pMac)
{
	memcpy(pMac, s_Mac, sizeof(s_Mac));
}

int Esp32WifiFrameSend(const uint8_t *pData, size_t Len, bool Eapol)
{
	assert(!Eapol && Len >= 14 && Len <= sizeof(s_Tx));
	memcpy(s_Tx, pData, Len);
	return s_Status;
}

static int Event(DevIntrf_t *, DEVINTRF_EVT Evt, uint8_t *, int)
{
	if (Evt == DEVINTRF_EVT_RX_DATA)
	{
		s_Received++;
	}
	else
	{
		assert(Evt == DEVINTRF_EVT_STATECHG);
		s_Changes++;
	}

	return 0;
}

int main(void)
{
	NetIntrfDev_t sta = {};
	NetIntrfDev_t other = {};
	DevIntrf_t *dev = &sta.DevIntrf;
	uint8_t frame[NET_INTRF_FRAME_SIZE] = {};
	uint8_t rx[sizeof(frame)];
	int i;

	s_Status = 0;
	assert(Esp32WifiAttach(&sta, Event));
	assert(!Esp32WifiAttach(&other, Event) && !Esp32WifiDetach(&other));
	assert(!memcmp(sta.MacAddr, s_Mac, sizeof(s_Mac)));
	assert(dev->Type == DEVINTRF_TYPE_WIFI && DeviceIntrfGetHandle(dev) == &sta);
	assert(!NetIntrfLinkUp(&sta) && !sta.PollLink);
	assert(!DeviceIntrfTx(dev, 0, frame, sizeof(frame)));
	Esp32WifiReceive(frame, 64);
	Esp32WifiLink(&sta, true);
	Esp32WifiLink(&sta, true);
	assert(s_Changes == 1 && NetIntrfLinkUp(&sta) && !DeviceIntrfGetRate(dev));
	assert(!DeviceIntrfTx(dev, 0, frame, 13));
	assert(!DeviceIntrfTx(dev, 0, frame, sizeof(frame) + 1));
	s_Status = -1;
	assert(!DeviceIntrfTx(dev, 0, frame, 64));
	s_Status = 0;
	frame[1513] = 42;
	assert(DeviceIntrfTx(dev, 0, frame, sizeof(frame)) == sizeof(frame));
	assert(!memcmp(s_Tx, frame, sizeof(frame)));
	Esp32WifiReceive(frame, 13);
	Esp32WifiReceive(frame, sizeof(frame) + 1);
	for (i = 0; i < 5; i++)
	{
		frame[0] = i;
		Esp32WifiReceive(frame, sizeof(frame));
	}
	assert(s_Received == 4);
	for (i = 0; i < 4; i++)
	{
		assert(DeviceIntrfRx(dev, 0, rx, sizeof(rx)) == sizeof(rx));
		assert(rx[0] == i && rx[1513] == 42);
	}
	Esp32WifiReceive(frame, 64);
	assert(!DeviceIntrfRx(dev, 0, rx, 63));
	assert(!DeviceIntrfRx(dev, 0, rx, sizeof(rx)));
	Esp32WifiReceive(frame, 64);
	Esp32WifiLink(&sta, false);
	Esp32WifiLink(&sta, true);
	assert(!DeviceIntrfRx(dev, 0, rx, sizeof(rx)));
	DeviceIntrfDisable(dev);
	assert(!NetIntrfLinkUp(&sta));
	DeviceIntrfEnable(dev);
	assert(NetIntrfLinkUp(&sta) && s_Changes == 5);
	// Foreground radio work must advance when IP calls the frame interface
	// from a synchronous socket wait, without dispatching application events.
	s_PendingFrame = frame;
	assert(DeviceIntrfRx(dev, 0, rx, sizeof(rx)) == 64);
	assert(!s_PendingFrame && !memcmp(frame, rx, 64));
	assert(Esp32WifiDetach(&sta) && !DeviceIntrfGetHandle(dev));
	assert(Esp32WifiAttach(&other, Event));
	Esp32WifiLink(&other, true);
	assert(!DeviceIntrfTx(dev, 0, frame, 64));
	CheckDhcpTrace(&other.DevIntrf);
	DeviceIntrfPowerOff(&other.DevIntrf);
	assert(!NetIntrfLinkUp(&other));

	return 0;
}
