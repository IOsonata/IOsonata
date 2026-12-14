/* SPDX-License-Identifier: MIT */
/* Exercise IOsonata broadcaster startup with a scripted HCI controller.
 * The application event loop has not started during BtAppInit. */
#include <cassert>
#include <cstring>
#include "bluetooth/bt_app.h"
#include "bluetooth/bt_hci.h"
#include "bluetooth/bt_hcievt.h"
#include "bluetooth/bt_hci_ctlr.h"
#include "coredev/iopincfg.h"
#include "esp32_bt_hci.h"
#include "syslog.h"

static bool s_Ready;
static bool s_Reset;
static bool s_Buffers;
static bool s_Data;
static bool s_Advertising;
static BtEvtQueHandler_t s_Pending;
static uint8_t s_Reply[14] = { BT_HCI_EVT_COMMAND_COMPLETE, 4, 1 };

static void Command(const uint8_t *pkt)
{
	uint16_t op = pkt[0] | (pkt[1] << 8);

	assert(s_Reset || op == BT_HCI_CMD_BASEBAND_RESET);
	s_Reply[1] = 4;
	s_Reply[3] = pkt[0];
	s_Reply[4] = pkt[1];
	s_Reply[5] = 0;
	switch (op)
	{
		case BT_HCI_CMD_BASEBAND_RESET:
			assert(!s_Reset);
			s_Reset = true;
			break;
		case BT_HCI_CMD_CTLR_READ_BUFF_SIZE:
			s_Reply[1] += 3;
			s_Reply[6] = 251;
			s_Reply[7] = 0;
			s_Reply[8] = 4;
			s_Buffers = true;
			break;
		case BT_HCI_CMD_VS_ISYST_READ_STATIC_ADDR:
		case BT_HCI_CMD_CTLR_READ_MAX_DATA_LEN:
			s_Reply[5] = BT_HCI_ERR_UNKNOWN_COMMAND;
			break;
		case BT_HCI_CMD_INFO_READ_BD_ADDR:
			s_Reply[1] += 6;
			memcpy(s_Reply + 6, "ABCDEF", 6);
			break;
		case BT_HCI_CMD_CTLR_SET_EXT_ADV_PARAM:
			++s_Reply[1];
			s_Reply[6] = 0;
			break;
		case BT_HCI_CMD_CTLR_SET_EXT_ADV_DATA:
			assert(pkt[2] > 4);
			s_Data = true;
			break;
		case BT_HCI_CMD_CTLR_SET_EXT_ADV_ENABLE:
			assert(s_Data && s_Buffers);
			s_Advertising = pkt[3] != 0;
			break;
		case BT_HCI_CMD_CTLR_SET_EVENT_MASK:
		case BT_HCI_CMD_BASEBAND_SET_EVENT_MASK:
		case BT_HCI_CMD_BASEBAND_SET_EVENT_MASK_PAGE2:
		case BT_HCI_CMD_CTLR_SET_EXT_SCAN_RESP_DATA:
		case BT_HCI_CMD_CTLR_SET_ADV_SET_RAND_ADDR:
			break;
		default:
			assert(false);
	}
}

#if defined(ESP32C3)
struct Callbacks {
	void (*Ready)(void);
	int (*Receive)(uint8_t *, uint16_t);
};
static const Callbacks *s_Callbacks;

extern "C" bool btdm_controller_is_enabled(void) { return s_Ready; }
extern "C" bool API_vhci_host_check_send_available(void) { return true; }
extern "C" int API_vhci_host_register_callback(const Callbacks *cb)
{
	assert(s_Ready);
	s_Callbacks = cb;
	return 0;
}

extern "C" void API_vhci_host_send_packet(uint8_t *pkt, uint16_t len)
{
	uint8_t frame[1 + sizeof(s_Reply)] = { BT_HCI_H4_PKT_EVT };

	assert(pkt[0] == BT_HCI_H4_PKT_CMD && len == pkt[3] + 4);
	Command(pkt + 1);
	memcpy(frame + 1, s_Reply, s_Reply[1] + 2);
	assert(s_Callbacks->Receive(frame, s_Reply[1] + 3) == 0);
	s_Callbacks->Ready();
}
#else
struct os_mbuf;
static uint8_t s_Cmd[258];
static int (*s_Event)(uint8_t *, void *);

extern "C" bool r_ble_ll_ctrl_is_inited_check(void) { return s_Ready; }
extern "C" void r_ble_hci_trans_cfg_hs(int (*evt)(uint8_t *, void *), void *,
	int (*)(os_mbuf *, void *), void *)
{
	assert(s_Ready);
	s_Event = evt;
}

extern "C" uint8_t *r_ble_hci_trans_buf_alloc(int type)
{
	assert(type == 3);
	return s_Cmd;
}

extern "C" int r_ble_hci_trans_hs_cmd_tx(uint8_t *pkt)
{
	Command(pkt);
	return s_Event(s_Reply, nullptr);
}

extern "C" void r_ble_hci_trans_buf_free(uint8_t *pkt) { assert(pkt == s_Reply); }
extern "C" os_mbuf *r_os_msys_get_pkthdr(uint16_t, uint16_t) { assert(false); }
extern "C" int r_os_mbuf_append(os_mbuf *, const void *, uint16_t) { assert(false); }
extern "C" int r_ble_hci_trans_hs_acl_tx(os_mbuf *) { assert(false); }
extern "C" uint16_t r_os_mbuf_len(const os_mbuf *) { assert(false); }
extern "C" int r_os_mbuf_copydata(const os_mbuf *, int, int, void *) { assert(false); }
extern "C" int r_os_mbuf_free_chain(os_mbuf *) { assert(false); }
#endif

bool BtEvtQue(uint32_t, void *, BtEvtQueHandler_t handler)
{
	assert(!s_Pending);
	s_Pending = handler;
	return true;
}

SysLog_t *SysLogGet(void) { return nullptr; }
int SysLogPrintf(SysLog_t * const, const char *, ...) { return 0; }
void IOPinConfig(int, int, int, IOPINDIR, IOPINRES, IOPINTYPE) { assert(false); }

int main()
{
	static BtAppCfg_t cfg = {};

	cfg.Role = BTAPP_ROLE_BROADCASTER;
	cfg.pDevName = "IOsonata";
	cfg.AdvInterval = 100;
	cfg.ConnLedPort = -1;
	cfg.ConnLedPin = -1;
	assert(!BtAppInit(&cfg));
	assert(!s_Reset && !s_Pending);
	s_Ready = true;
	assert(BtAppInit(&cfg));
	assert(s_Advertising && s_Pending);
	s_Pending(0, nullptr);
	return 0;
}
