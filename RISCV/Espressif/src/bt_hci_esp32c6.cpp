/**-------------------------------------------------------------------------
@file	bt_hci_esp32c6.cpp

@brief	ESP32-C6 vendor packet transport for the shared ESP32 HCI controller.

@author	Hoang Nguyen Hoan
@date	Dec. 14, 2026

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
#include "bluetooth/bt_app.h"
#include "bt_hci_esp32.h"

// libble_app.a host side transport, ESP-IDF v5.5.1
extern "C" {
struct os_mbuf;
extern void r_ble_hci_trans_cfg_hs(int (*evt)(uint8_t *, void *), void *evt_arg,
								   int (*acl)(struct os_mbuf *, void *), void *acl_arg);
extern uint8_t *r_ble_hci_trans_buf_alloc(int type);
extern void r_ble_hci_trans_buf_free(uint8_t *buf);
extern int r_ble_hci_trans_hs_cmd_tx(uint8_t *cmd);
extern int r_ble_hci_trans_hs_acl_tx(struct os_mbuf *om);
extern struct os_mbuf *r_os_msys_get_pkthdr(uint16_t size, uint16_t user_hdr_len);
extern int r_os_mbuf_append(struct os_mbuf *om, const void *data, uint16_t len);
extern int r_os_mbuf_copydata(const struct os_mbuf *om, int off, int len, void *dst);
extern uint16_t r_os_mbuf_len(const struct os_mbuf *om);
extern int r_os_mbuf_free_chain(struct os_mbuf *om);
}

// Controller callbacks, bt_osi_esp32c6.cpp
void Esp32C6OsiAbort(void);
int Esp32C6OsiInit(uint8_t Links, uint8_t Buffers, uint16_t DataLen, int8_t Power);
void Esp32C6OsiCheckStatus(void);

extern "C" bool r_ble_ll_ctrl_is_inited_check(void);

static bool s_Owned;

static int ReceiveEvent(uint8_t *pEvt, void *)
{
	int res = Esp32BtHciReceive(true, pEvt, (size_t)pEvt[1] + 2U);

	r_ble_hci_trans_buf_free(pEvt);
	return res;
}

static int ReceiveAcl(os_mbuf *pAcl, void *)
{
	uint8_t data[BT_HCI_CTLR_MTU_MAX];
	uint16_t len = r_os_mbuf_len(pAcl);
	int res = -1;

	if (len >= 4 && len <= sizeof(data) && !r_os_mbuf_copydata(pAcl, 0, len, data))
	{
		res = Esp32BtHciReceive(false, data, len);
	}
	r_os_mbuf_free_chain(pAcl);
	return res;
}

bool Esp32BtControllerInUse(void)
{
	return s_Owned || r_ble_ll_ctrl_is_inited_check();
}

int Esp32BtControllerStart(BtHciCtlrDev_t *pDev, const BtHciCtlrCfg_t *pCfg)
{
	uint16_t links = (pCfg->Role & BT_GAP_ROLE_PERIPHERAL) ? pCfg->CentralDevMax : 0;
	uint8_t buffers = pCfg->TxPktCount > pCfg->RxPktCount ? pCfg->TxPktCount : pCfg->RxPktCount;
	int status;

	if (Esp32BtControllerInUse())
	{
		return -19;
	}
	if (pCfg->Role & BT_GAP_ROLE_CENTRAL)
	{
		if (!pCfg->PeriphDevMax)
		{
			BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_CFG_SET, 0);
			return -1;
		}
		links += pCfg->PeriphDevMax;
	}
	else if (pCfg->PeriphDevMax)
	{
		BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_CFG_SET, pCfg->PeriphDevMax);
		return -1;
	}
	if (links > 2 || buffers > 10 || pCfg->MaxDataLen > 251 ||
		pCfg->PeriodicAdvCount || pCfg->PeriodicSyncCount || pCfg->PawrAdvCount || pCfg->PawrSyncCount)
	{
		BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_CFG_SET, links);
		return -1;
	}
	status = Esp32C6OsiInit((uint8_t)links, buffers ? buffers : 4,
							 pCfg->MaxDataLen ? pCfg->MaxDataLen : 251, pCfg->TxPower);
	if (!status)
	{
		s_Owned = true;
		r_ble_hci_trans_cfg_hs(ReceiveEvent, pDev, ReceiveAcl, pDev);
	}
	return status;
}

void Esp32BtControllerStop(void)
{
	if (s_Owned)
	{
		Esp32C6OsiAbort();
		s_Owned = false;
	}
}

size_t Esp32BtControllerSend(bool bCommand, const uint8_t *pData, size_t Len)
{
	uint8_t *cmd;
	os_mbuf *acl;

	if (!s_Owned)
	{
		return 0;
	}
	if (bCommand)
	{
		cmd = r_ble_hci_trans_buf_alloc(3);
		if (!cmd)
		{
			return 0;
		}
		memcpy(cmd, pData, Len);
		return r_ble_hci_trans_hs_cmd_tx(cmd) == 0 ? Len : 0;
	}
	acl = r_os_msys_get_pkthdr(Len, 4);
	if (!acl)
	{
		return 0;
	}
	if (r_os_mbuf_append(acl, pData, Len))
	{
		r_os_mbuf_free_chain(acl);
		return 0;
	}
	return r_ble_hci_trans_hs_acl_tx(acl) == 0 ? Len : 0;
}

void Esp32BtControllerProcess(void)
{
}

void Esp32BtControllerCheckStatus(void)
{
	Esp32C6OsiCheckStatus();
}
