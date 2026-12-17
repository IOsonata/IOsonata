/**-------------------------------------------------------------------------
@file	bt_hci_ctlr_ipc_test.cpp

@brief	IPC link ownership and release for the HCI controller port.

@author	Hoang Nguyen Hoan
@date	Dec. 17, 2026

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
#include <cassert>
#include <cstdio>
#include <cstring>
#include "bluetooth/bt_hci_h4_ctlr.h"
#include "bluetooth/bt_hci_ipc.h"
#include "bluetooth/bt_hcievt.h"

// Linker-reserved IPC0 region, as in the application-core project.
extern "C" {
alignas(8) uint8_t __start_ipc0[8192];
}
#if defined(__APPLE__)
__asm__(".globl ___stop_ipc0\n.set ___stop_ipc0, ___start_ipc0 + 8192");
#else
__asm__(".globl __stop_ipc0\n.set __stop_ipc0, __start_ipc0 + 8192");
#endif

void BtHciCtlrH4Close(BtHciH4Dev_t *pLink);

static IpcIntrfDev_t *s_pPorts[2];
static bool s_RxEnabled[2];
static unsigned s_Disabled;
static unsigned s_Ready;
static unsigned s_Received;

bool IpcCtrlrInit(IpcIntrfDev_t * const pDev)
{
	assert(pDev->RxChan >= 0 && pDev->RxChan < 2);
	s_pPorts[pDev->RxChan] = pDev;
	s_RxEnabled[pDev->RxChan] = true;

	return true;
}

void IpcCtrlrSend(int Chan)
{
	assert(Chan >= 0 && Chan < 2);
	if (s_pPorts[Chan] != nullptr && s_RxEnabled[Chan])
	{
		IpcIntrfIrqHandler(s_pPorts[Chan]);
	}
}

void IpcCtrlrRxEnable(IpcIntrfDev_t * const pDev, bool bEnable)
{
	assert(s_pPorts[pDev->RxChan] == pDev);
	s_RxEnabled[pDev->RxChan] = bEnable;
	if (!bEnable)
	{
		s_Disabled++;
	}
}

void BtHciH4CtlrRxReady(void)
{
	s_Ready++;
}

void BtHciH4CtlrRx(uint8_t Type, uint8_t *pPkt, uint16_t Len)
{
	assert(Type == BT_HCI_H4_PKT_EVT && Len == 6);
	assert(pPkt[0] == BT_HCI_EVT_DISCONN_COMPLETE && pPkt[1] == 4);
	s_Received++;
}

void BtHciH4CtlrCmdRsp(uint8_t, uint8_t *, uint16_t)
{
	assert(false);
}

int main(void)
{
	IpcIntrfDev_t owner = {};
	IpcIntrfCfg_t cfg = {};
	BtHciH4Dev_t other = {};
	BtHciH4Dev_t *link;
	alignas(8) uint8_t packets[BT_HCI_H4_PKTMEM_SIZE(2)];
	uint8_t event[] = {BT_HCI_H4_PKT_EVT, BT_HCI_EVT_DISCONN_COMPLETE, 4, 0, 0x40, 0, 0x13};
	unsigned ready;

	cfg.pMemBlk = __start_ipc0;
	cfg.MemSize = sizeof(__start_ipc0);
	cfg.bOwner = true;
	cfg.TxNbBlk = 2;
	cfg.RxNbBlk = 2;
	cfg.TxBlkSize = BT_HCI_IPC_BLKSIZE;
	cfg.RxBlkSize = BT_HCI_IPC_BLKSIZE;
	cfg.TxChan = 0;
	cfg.RxChan = 1;
	assert(IpcIntrfInit(&owner, &cfg));
	assert(BtHciCtlrH4Open(nullptr, sizeof(packets)) == nullptr);
	link = BtHciCtlrH4Open(packets, sizeof(packets));
	assert(link != nullptr && link->bPktPhy && s_RxEnabled[0]);
	assert(DeviceIntrfTx(&owner.DevIntrf, 0, event, sizeof(event)) == sizeof(event));
	assert(s_Ready > 0);
	BtHciH4Process(link, 0);
	assert(s_Received == 1);

	BtHciCtlrH4Close(&other);
	assert(s_Disabled == 0 && s_RxEnabled[0]);
	BtHciCtlrH4Close(link);
	assert(s_Disabled == 1 && !s_RxEnabled[0]);
	ready = s_Ready;
	assert(DeviceIntrfTx(&owner.DevIntrf, 0, event, sizeof(event)) == sizeof(event));
	assert(s_Ready == ready);
	// Even a late notification from the physical interface is detached.
	BtHciH4RxNotify(link);
	assert(s_Ready == ready);

	link = BtHciCtlrH4Open(packets, sizeof(packets));
	assert(link != nullptr && s_RxEnabled[0]);
	BtHciH4Flush(link);
	assert(DeviceIntrfTx(&owner.DevIntrf, 0, event, sizeof(event)) == sizeof(event));
	assert(s_Ready > ready);
	BtHciH4Process(link, 0);
	assert(s_Received == 2);
	BtHciCtlrH4Close(link);
	assert(s_Disabled == 2 && !s_RxEnabled[0]);
	puts("HCI controller IPC open, receive, release and reopen: PASS");

	return 0;
}
