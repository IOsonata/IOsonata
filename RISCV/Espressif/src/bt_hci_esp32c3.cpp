/**-------------------------------------------------------------------------
@file	bt_hci_esp32c3.cpp

@brief	ESP32-C3 virtual HCI transport for the shared ESP32 controller.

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
#include "bluetooth/bt_hci_h4.h"
#include "bt_hci_esp32.h"

// ESP-IDF v5.5.1 esp_bt.h virtual HCI
struct vhci_host_callback {
	void (*ready)(void);
	int (*recv)(uint8_t *, uint16_t);
};

extern "C" {
int API_vhci_host_register_callback(const vhci_host_callback *pCallbacks);
bool API_vhci_host_check_send_available(void);
void API_vhci_host_send_packet(uint8_t *pData, uint16_t Len);
}

bool Esp32C3ControllerStart(uint8_t Activities, bool bLink, bool bScan);
void Esp32C3ControllerStop(void);
void Esp32C3ControllerProcess(void);
void Esp32C3ControllerCheckStatus(void);

static bool s_Owned;
static bool s_TxBusy;
static uint8_t s_Tx[1 + BT_HCI_CTLR_MTU_MAX];

static void TransmitDone(void);
static int Receive(uint8_t *pData, uint16_t Len);
static const vhci_host_callback s_Callbacks = { TransmitDone, Receive };

static void TransmitDone(void)
{
	__atomic_store_n(&s_TxBusy, false, __ATOMIC_RELEASE);
}

static int Receive(uint8_t *pData, uint16_t Len)
{
	if (!s_Owned || !pData || Len < 2 ||
		(pData[0] != BT_HCI_H4_PKT_EVT && pData[0] != BT_HCI_H4_PKT_ACL))
	{
		return -1;
	}
	return Esp32BtHciReceive(pData[0] == BT_HCI_H4_PKT_EVT, pData + 1, Len - 1);
}

int Esp32BtControllerStart(BtHciCtlrDev_t *, const BtHciCtlrCfg_t *pCfg)
{
	uint16_t links = (pCfg->Role & BT_GAP_ROLE_PERIPHERAL) ? pCfg->CentralDevMax : 0;
	bool scan = (pCfg->Role & (BT_GAP_ROLE_CENTRAL | BT_GAP_ROLE_OBSERVER)) != 0;
	int status;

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
	// The controller counts activities: the advertising set, the scan or
	// initiation and each link. Esp32C3ControllerStart checks the total.
	// Periodic advertising is not configured.
	if (links > 9 || pCfg->PeriodicAdvCount || pCfg->PeriodicSyncCount ||
		pCfg->PawrAdvCount || pCfg->PawrSyncCount)
	{
		BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_CFG_SET, links);
		return -1;
	}
	if (!Esp32C3ControllerStart(1U + scan + links, links != 0, scan))
	{
		return -1;
	}
	s_Owned = true;
	TransmitDone();
	status = API_vhci_host_register_callback(&s_Callbacks);
	if (status)
	{
		Esp32BtControllerStop();
	}
	return status;
}

void Esp32BtControllerStop(void)
{
	if (s_Owned)
	{
		s_Owned = false;
		Esp32C3ControllerStop();
		TransmitDone();
	}
}

size_t Esp32BtControllerSend(bool bCommand, const uint8_t *pData, size_t Len)
{
	if (!s_Owned || Len + 1U > sizeof(s_Tx) ||
		__atomic_load_n(&s_TxBusy, __ATOMIC_ACQUIRE) || !API_vhci_host_check_send_available())
	{
		return 0;
	}
	s_Tx[0] = bCommand ? BT_HCI_H4_PKT_CMD : BT_HCI_H4_PKT_ACL;
	memcpy(s_Tx + 1, pData, Len);
	__atomic_store_n(&s_TxBusy, true, __ATOMIC_RELEASE);
	API_vhci_host_send_packet(s_Tx, Len + 1);
	return Len;
}

void Esp32BtControllerProcess(void)
{
	Esp32C3ControllerProcess();
}

void Esp32BtControllerCheckStatus(void)
{
	Esp32C3ControllerCheckStatus();
}
