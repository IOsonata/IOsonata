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
static bool s_Room = true;
static bool s_ProcessFrees;
static int s_Waits;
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

// A whole Ethernet frame of Len bytes to the station receive function
static void Receive(const uint8_t *pFrame, uint16_t Len)
{
	Esp32WifiReceive(pFrame, pFrame + 6, pFrame + 12, Len - 12);
}

bool Esp32WifiProcess(void)
{
	if (s_PendingFrame)
	{
		Receive(s_PendingFrame, 64);
		s_PendingFrame = nullptr;
	}
	if (s_ProcessFrees)
	{
		// The foreground ends what held the transmit queue (EAPOL result)
		s_Room = true;
		s_ProcessFrees = false;
	}
	return false;
}

// Transmit queue of the station: room for a data frame or not
bool Esp32WifiFrameTxRoom(void)
{
	return s_Room;
}

bool Esp32WifiFrameTxWait(uint32_t TimeoutUs)
{
	assert(TimeoutUs == 5000);
	s_Waits++;
	return s_Room;
}

void Esp32PhyMac(uint8_t *pMac)
{
	memcpy(pMac, s_Mac, sizeof(s_Mac));
}

// Data rate of the station: MCS 7 with the short guard interval
uint32_t Esp32WifiFrameRate(void)
{
	return 72222222;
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
	int received;
	int waits;
	int i;

	s_Status = 0;
	assert(Esp32WifiAttach(&sta, Event));
	assert(!Esp32WifiAttach(&other, Event) && !Esp32WifiDetach(&other));
	assert(!memcmp(sta.MacAddr, s_Mac, sizeof(s_Mac)));
	assert(dev->Type == DEVINTRF_TYPE_WIFI && DeviceIntrfGetHandle(dev) == &sta);
	assert(!NetIntrfLinkUp(&sta) && !sta.PollLink && !DeviceIntrfGetRate(dev));
	assert(!DeviceIntrfTx(dev, 0, frame, sizeof(frame)));
	Receive(frame, 64);
	Esp32WifiLink(&sta, true);
	Esp32WifiLink(&sta, true);
	// The rate is the one of the station while the link is up, as Ethernet
	assert(s_Changes == 1 && NetIntrfLinkUp(&sta) && DeviceIntrfGetRate(dev) == 72222222);
	assert(DeviceIntrfSetRate(dev, 1000000) == 72222222);
	assert(!DeviceIntrfTx(dev, 0, frame, 13));
	assert(!DeviceIntrfTx(dev, 0, frame, sizeof(frame) + 1));
	s_Status = -1;
	assert(!DeviceIntrfTx(dev, 0, frame, 64));
	s_Status = 0;
	frame[1513] = 42;
	assert(DeviceIntrfTx(dev, 0, frame, sizeof(frame)) == sizeof(frame));
	assert(!memcmp(s_Tx, frame, sizeof(frame)));
	Receive(frame, 13);
	Receive(frame, sizeof(frame) + 1);
	// Eight frames wait for IP; the ninth is dropped
	for (i = 0; i < 9; i++)
	{
		frame[0] = i;
		Receive(frame, sizeof(frame));
	}
	assert(s_Received == 8);
	for (i = 0; i < 8; i++)
	{
		assert(DeviceIntrfRx(dev, 0, rx, sizeof(rx)) == sizeof(rx));
		assert(rx[0] == i && rx[1513] == 42);
	}
	Receive(frame, 64);
	assert(!DeviceIntrfRx(dev, 0, rx, 63));
	assert(!DeviceIntrfRx(dev, 0, rx, sizeof(rx)));
	Receive(frame, 64);
	Esp32WifiLink(&sta, false);
	Esp32WifiLink(&sta, true);
	assert(!DeviceIntrfRx(dev, 0, rx, sizeof(rx)));
	DeviceIntrfDisable(dev);
	assert(!NetIntrfLinkUp(&sta) && !DeviceIntrfGetRate(dev));
	DeviceIntrfEnable(dev);
	assert(NetIntrfLinkUp(&sta) && s_Changes == 5);
	// Foreground radio work must advance when IP calls the frame interface
	// from a synchronous socket wait, without dispatching application events.
	s_PendingFrame = frame;
	assert(DeviceIntrfRx(dev, 0, rx, sizeof(rx)) == 64);
	assert(!s_PendingFrame && !memcmp(frame, rx, 64));
	// A frame for IP stays while the transmit queue has no room for its
	// reply. A freed block reports it again only when a data frame then fits;
	// nothing is reported with no frame kept.
	s_Room = false;
	Receive(frame, 64);
	received = s_Received;
	assert(!DeviceIntrfRx(dev, 0, rx, sizeof(rx)) && !DeviceIntrfRx(dev, 0, rx, sizeof(rx)));
	Esp32WifiTxFreed();
	assert(s_Received == received);
	s_Room = true;
	Esp32WifiTxFreed();
	assert(s_Received == received + 1);
	assert(DeviceIntrfRx(dev, 0, rx, sizeof(rx)) == 64 && !memcmp(frame, rx, 64));
	Esp32WifiTxFreed();
	assert(s_Received == received + 1);
	// Foreground work that frees the queue lets the frame go in the same call
	s_Room = false;
	s_ProcessFrees = true;
	Receive(frame, 64);
	assert(DeviceIntrfRx(dev, 0, rx, sizeof(rx)) == 64);
	// A frame from IP waits for room first; the station refuses it or not
	waits = s_Waits;
	assert(DeviceIntrfTx(dev, 0, frame, 64) == 64 && s_Waits == waits + 1);
	// A link loss drops the kept frame with the others
	s_Room = false;
	Receive(frame, 64);
	assert(!DeviceIntrfRx(dev, 0, rx, sizeof(rx)));
	Esp32WifiLink(&sta, false);
	Esp32WifiLink(&sta, true);
	s_Room = true;
	received = s_Received;
	Esp32WifiTxFreed();
	assert(s_Received == received && !DeviceIntrfRx(dev, 0, rx, sizeof(rx)));
	assert(Esp32WifiDetach(&sta) && !DeviceIntrfGetHandle(dev));
	assert(Esp32WifiAttach(&other, Event));
	Esp32WifiLink(&other, true);
	assert(!DeviceIntrfTx(dev, 0, frame, 64));
	DeviceIntrfPowerOff(&other.DevIntrf);
	assert(!NetIntrfLinkUp(&other));

	return 0;
}
