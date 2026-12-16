/**-------------------------------------------------------------------------
@file	net_intrf.h

@brief	Network frame interface for wired and wireless LANs.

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

#ifndef __NET_INTRF_H__
#define __NET_INTRF_H__

#include "device_intrf.h"

#define NET_INTRF_ADDR_SIZE		6
#define NET_INTRF_FRAME_SIZE	1514

/// One Rx or Tx transfers one complete Ethernet-format frame without FCS.
/// The driver owns the hardware and reports whether it can carry LAN traffic.
/// LinkUp reads cached state. PollLink is optional for event-driven drivers.
#pragma pack(push, 4)
typedef struct __Net_Intrf_Dev {
	DevIntrf_t DevIntrf;
	uint8_t MacAddr[NET_INTRF_ADDR_SIZE];
	bool (*LinkUp)(struct __Net_Intrf_Dev *pDev);
	void (*PollLink)(struct __Net_Intrf_Dev *pDev);
} NetIntrfDev_t;
#pragma pack(pop)

static inline bool NetIntrfLinkUp(NetIntrfDev_t *pDev)
{
	return pDev && pDev->LinkUp && pDev->LinkUp(pDev);
}

static inline void NetIntrfPollLink(NetIntrfDev_t *pDev)
{
	if (pDev && pDev->PollLink)
	{
		pDev->PollLink(pDev);
	}
}

#ifdef __cplusplus
class NetIntrf : public DeviceIntrf {
public:
	bool LinkUp(void)
	{
		return NetIntrfLinkUp(&vDevData);
	}

	void PollLink(void)
	{
		NetIntrfPollLink(&vDevData);
	}

	uint32_t Rate(uint32_t DataRate) override
	{
		return DeviceIntrfSetRate(&vDevData.DevIntrf, DataRate);
	}

	uint32_t Rate(void) override
	{
		return DeviceIntrfGetRate(&vDevData.DevIntrf);
	}

	operator DevIntrf_t *() override
	{
		return &vDevData.DevIntrf;
	}

	operator NetIntrfDev_t *()
	{
		return &vDevData;
	}

protected:
	NetIntrf() = default;
	NetIntrf(const NetIntrf &) = delete;
	NetIntrf &operator = (const NetIntrf &) = delete;

	NetIntrfDev_t vDevData = {};
};
#endif

#endif
