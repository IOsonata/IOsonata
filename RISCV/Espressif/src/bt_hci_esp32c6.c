/* SPDX-License-Identifier: MIT */
/* ESP-IDF v5.5.1 esp_hci_internal.h and os/os_mbuf.h. Only the controller
 * archive sees the layout of an mbuf. It can hold an ACL in several blocks. */
#include <string.h>
#include "bluetooth/bt_hci_ctlr.h"
#include "esp32_bt_hci.h"

struct os_mbuf;
extern bool r_ble_ll_ctrl_is_inited_check(void);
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

#define ESP_HCI_CMD_POOL	3
#define ESP_HCI_ACL_LEADING_SPACE	4

static int Esp32BtRxEvent(uint8_t *pEvt, void *pArg)
{
	int res;

	(void)pArg;
	res = Esp32BtHciReceive(BT_HCI_H4_PKT_EVT, pEvt, 2U + pEvt[1]);
	r_ble_hci_trans_buf_free(pEvt);
	return res;
}

static int Esp32BtRxAcl(struct os_mbuf *pAcl, void *pArg)
{
	uint8_t data[BT_HCI_H4_PKT_MAXLEN];
	uint16_t len = r_os_mbuf_len(pAcl);
	int res = -1;

	(void)pArg;
	if (len <= sizeof(data) && r_os_mbuf_copydata(pAcl, 0, len, data) == 0)
	{
		res = Esp32BtHciReceive(BT_HCI_H4_PKT_ACL, data, len);
	}
	r_os_mbuf_free_chain(pAcl);
	return res;
}

bool Esp32BtHciRegister(void)
{
	/* The vendor transport requires the link layer's packet pools. */
	if (!r_ble_ll_ctrl_is_inited_check())
	{
		BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_CTLR_INIT, 0);
		return false;
	}

	r_ble_hci_trans_cfg_hs(Esp32BtRxEvent, NULL, Esp32BtRxAcl, NULL);
	return true;
}

bool Esp32BtHciTxReady(void)
{
	// The C6 has separate command and ACL pools. Allocation during the
	// write determines whether the pool for this packet has space.
	return true;
}

bool Esp32BtHciSend(const uint8_t *pPacket, uint16_t Len)
{
	uint8_t *cmd;
	struct os_mbuf *acl;
	uint16_t len = Len - 1;

	if (pPacket[0] == BT_HCI_H4_PKT_CMD)
	{
		cmd = r_ble_hci_trans_buf_alloc(ESP_HCI_CMD_POOL);
		if (cmd == NULL)
		{
			return false;
		}

		memcpy(cmd, pPacket + 1, len);
		return r_ble_hci_trans_hs_cmd_tx(cmd) == 0;
	}

	acl = r_os_msys_get_pkthdr(len, ESP_HCI_ACL_LEADING_SPACE);
	if (acl == NULL)
	{
		return false;
	}

	if (r_os_mbuf_append(acl, pPacket + 1, len) != 0)
	{
		r_os_mbuf_free_chain(acl);
		return false;
	}
	return r_ble_hci_trans_hs_acl_tx(acl) == 0;
}
