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
#include <string.h>
#include "wifi_esp32c6.h"

static int (*s_Rx)(void *, uint16_t, void *);
static int s_Status;
static int s_Freed;
static int s_Received;
static int s_Changes;
static uint8_t s_Tx[NET_INTRF_FRAME_SIZE];
static uint8_t *s_PendingFrame;
static const uint8_t s_Mac[] = {2, 1, 2, 3, 4, 5};

bool Esp32WifiProcess(void)
{
	if (s_PendingFrame)
	{
		s_Rx(s_PendingFrame, 64, &s_Freed);
		s_PendingFrame = nullptr;
	}
	return false;
}

extern "C" int esp_wifi_get_mac(int Id, uint8_t *pMac)
{
	assert(Id == 0);
	memcpy(pMac, s_Mac, sizeof(s_Mac));

	return 0;
}

extern "C" int esp_wifi_internal_reg_rxcb(int Id, int (*Cb)(void *, uint16_t, void *))
{
	assert(Id == 0);
	if (!s_Status)
	{
		s_Rx = Cb;
	}

	return s_Status;
}

extern "C" void esp_wifi_internal_free_rx_buffer(void *pBuffer)
{
	assert(pBuffer == &s_Freed);
	s_Freed++;
}

extern "C" int esp_wifi_internal_tx(int Id, void *pData, uint16_t Len)
{
	assert(Id == 0 && Len >= 14 && Len <= sizeof(s_Tx));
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

	s_Status = -1;
	assert(!Esp32WifiAttach(&sta, Event) && !s_Rx && !dev->pDevData);
	s_Status = 0;
	assert(Esp32WifiAttach(&sta, Event));
	assert(!Esp32WifiAttach(&other, Event) && !Esp32WifiDetach(&other));
	assert(!memcmp(sta.MacAddr, s_Mac, sizeof(s_Mac)));
	assert(dev->Type == DEVINTRF_TYPE_WIFI && DeviceIntrfGetHandle(dev) == &sta);
	assert(!NetIntrfLinkUp(&sta) && !sta.PollLink);
	assert(!DeviceIntrfTx(dev, 0, frame, sizeof(frame)));
	s_Rx(frame, 64, &s_Freed);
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
	s_Rx(frame, 13, &s_Freed);
	s_Rx(frame, sizeof(frame) + 1, &s_Freed);
	for (i = 0; i < 5; i++)
	{
		frame[0] = i;
		s_Rx(frame, sizeof(frame), &s_Freed);
	}
	assert(s_Freed == 8 && s_Received == 4);
	for (i = 0; i < 4; i++)
	{
		assert(DeviceIntrfRx(dev, 0, rx, sizeof(rx)) == sizeof(rx));
		assert(rx[0] == i && rx[1513] == 42);
	}
	s_Rx(frame, 64, &s_Freed);
	assert(!DeviceIntrfRx(dev, 0, rx, 63));
	assert(!DeviceIntrfRx(dev, 0, rx, sizeof(rx)));
	s_Rx(frame, 64, &s_Freed);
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
	s_Status = -1;
	assert(!Esp32WifiDetach(&sta) && NetIntrfLinkUp(&sta));
	s_Status = 0;
	assert(Esp32WifiDetach(&sta) && !s_Rx && !DeviceIntrfGetHandle(dev));
	assert(Esp32WifiAttach(&other, Event));
	Esp32WifiLink(&other, true);
	assert(!DeviceIntrfTx(dev, 0, frame, 64));
	DeviceIntrfPowerOff(&other.DevIntrf);
	assert(!s_Rx && !NetIntrfLinkUp(&other));

	return 0;
}
