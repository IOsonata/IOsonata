/**-------------------------------------------------------------------------
@file	bt_hci_esp32c3.cpp

@brief	ESP32-C3 virtual HCI callbacks for the Espressif controller.

@author	IOsonata contributors
@date	Dec. 2026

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
#include "bluetooth/bt_hci_ctlr.h"
#include "esp32_bt_hci.h"

typedef struct {
	void (*notify_host_send_available)(void);
	int (*notify_host_recv)(uint8_t *data, uint16_t len);
} vhci_host_callback_t;

extern "C" {
extern bool btdm_controller_is_enabled(void);
extern int API_vhci_host_register_callback(const vhci_host_callback_t *callback);
extern bool API_vhci_host_check_send_available(void);
extern void API_vhci_host_send_packet(uint8_t *data, uint16_t len);
}

static void Esp32BtTxDone(void);
static int Esp32BtRx(uint8_t *pData, uint16_t Len);

static const vhci_host_callback_t s_Callbacks = { Esp32BtTxDone, Esp32BtRx };
static uint8_t s_Tx[1 + BT_HCI_H4_PKT_MAXLEN];
static bool s_TxBusy;

static void Esp32BtTxDone(void)
{
	__atomic_store_n(&s_TxBusy, false, __ATOMIC_RELEASE);
}

static int Esp32BtRx(uint8_t *pData, uint16_t Len)
{
	if (pData == NULL || Len < 2)
	{
		return -1;
	}
	return Esp32BtHciReceive(pData[0], pData + 1, Len - 1);
}

bool Esp32BtHciRegister(void)
{
	int status;

	/* The vendor transport requires the link layer's packet pools. */
	if (!btdm_controller_is_enabled())
	{
		BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_CTLR_ENABLE, 0);
		return false;
	}

	status = API_vhci_host_register_callback(&s_Callbacks);
	if (status != 0)
	{
		BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_CTLR_INIT, status);
		return false;
	}
	return true;
}

bool Esp32BtHciTxReady(void)
{
	return !__atomic_load_n(&s_TxBusy, __ATOMIC_ACQUIRE) && API_vhci_host_check_send_available();
}

bool Esp32BtHciSend(const uint8_t *pPacket, uint16_t Len)
{
	if (Len > sizeof(s_Tx) || !Esp32BtHciTxReady())
	{
		return false;
	}

	// H4's transmit buffer is on the stack. Keep this copy until VHCI
	// calls notify_host_send_available, including a callback during send.
	memcpy(s_Tx, pPacket, Len);
	__atomic_store_n(&s_TxBusy, true, __ATOMIC_RELEASE);
	API_vhci_host_send_packet(s_Tx, Len);
	return true;
}
