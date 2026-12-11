/* SPDX-License-Identifier: MIT */
#include <cassert>
#include <cstring>
#include "bluetooth/bt_hci_h4_ctlr.h"
#include "esp32_bt_hci.h"

static unsigned s_RxCount;
static unsigned s_RspCount;
static unsigned s_NotifyCount;
static unsigned s_SubmitCount;
static bool s_Refuse;
static const uint8_t s_Acl[] = { 1, 0x20, 2, 0, 0xA1, 0xA2 };
static const uint8_t s_Reset[] = { 3, 0x0C, 0 };
static uint8_t s_Complete[] = { 0x0E, 4, 1, 3, 0x0C, 0 };

static bool s_CommandPending;

void BtHciH4CtlrRxReady(void)
{
	s_NotifyCount++;
}

void BtHciH4CtlrRx(uint8_t type, uint8_t *pkt, uint16_t len)
{
	assert(type == BT_HCI_H4_PKT_ACL);
	assert(len == sizeof(s_Acl));
	assert(memcmp(pkt, s_Acl, len) == 0);
	s_RxCount++;
}

void BtHciH4CtlrCmdRsp(uint8_t type, uint8_t *pkt, uint16_t len)
{
	assert(type == BT_HCI_H4_PKT_EVT);
	assert(len == sizeof(s_Complete));
	assert(memcmp(pkt, s_Complete, len) == 0);
	s_RspCount++;
}

#if defined(ESP32C3)
struct vhci_host_callback {
	void (*ready)(void);
	int (*recv)(uint8_t *, uint16_t);
};

static const vhci_host_callback *s_Callbacks;
static const uint8_t *s_InFlight;

extern "C" int API_vhci_host_register_callback(const vhci_host_callback *cb)
{
	if (s_Refuse)
	{
		return -1;
	}
	s_Callbacks = cb;
	return 0;
}

extern "C" bool API_vhci_host_check_send_available(void)
{
	return !s_Refuse;
}

extern "C" void API_vhci_host_send_packet(uint8_t *pkt, uint16_t len)
{
	s_InFlight = pkt;
	s_SubmitCount++;
	if (pkt[0] == BT_HCI_H4_PKT_CMD)
	{
		assert(len == 1 + sizeof(s_Reset));
		assert(memcmp(pkt + 1, s_Reset, sizeof(s_Reset)) == 0);
		s_CommandPending = true;
	}
}

static int ReceiveAcl()
{
	uint8_t buf[1 + sizeof(s_Acl)] = { BT_HCI_H4_PKT_ACL };

	memcpy(buf + 1, s_Acl, sizeof(s_Acl));
	return s_Callbacks->recv(buf, sizeof(buf));
}

#else
struct os_mbuf {
	uint16_t len;
	uint8_t first[4];
	uint8_t rest[BT_HCI_H4_PKT_MAXLEN];
};

static int (*s_EvtCb)(uint8_t *, void *);
static int (*s_AclCb)(os_mbuf *, void *);
static uint8_t s_Cmd[258];
static os_mbuf s_Buf;
static unsigned s_FreedEvt;
static unsigned s_FreedAcl;
static bool s_AppendError;

extern "C" void r_ble_hci_trans_cfg_hs(int (*evt)(uint8_t *, void *), void *,
									  int (*acl)(os_mbuf *, void *), void *)
{
	s_EvtCb = evt;
	s_AclCb = acl;
}

extern "C" uint8_t *r_ble_hci_trans_buf_alloc(int type)
{
	assert(type == 3);
	return s_Refuse ? nullptr : s_Cmd;
}

extern "C" void r_ble_hci_trans_buf_free(uint8_t *pkt)
{
	assert(pkt == s_Complete);
	s_FreedEvt++;
}

extern "C" int r_ble_hci_trans_hs_cmd_tx(uint8_t *pkt)
{
	assert(pkt == s_Cmd && memcmp(pkt, s_Reset, sizeof(s_Reset)) == 0);
	s_SubmitCount++;
	s_CommandPending = true;
	return 0;
}

extern "C" os_mbuf *r_os_msys_get_pkthdr(uint16_t len, uint16_t space)
{
	assert(len == sizeof(s_Acl) && space == 4);
	return s_Refuse ? nullptr : &s_Buf;
}

extern "C" int r_os_mbuf_append(os_mbuf *buf, const void *pkt, uint16_t len)
{
	assert(buf == &s_Buf && len == sizeof(s_Acl));
	assert(memcmp(pkt, s_Acl, len) == 0);
	return s_AppendError ? -1 : 0;
}

extern "C" int r_ble_hci_trans_hs_acl_tx(os_mbuf *buf)
{
	assert(buf == &s_Buf);
	s_SubmitCount++;
	return 0;
}

extern "C" uint16_t r_os_mbuf_len(const os_mbuf *buf)
{
	return buf->len;
}

extern "C" int r_os_mbuf_copydata(const os_mbuf *buf, int off, int len, void *data)
{
	assert(off == 0 && len == sizeof(s_Acl));
	memcpy(data, buf->first, 4);
	memcpy((uint8_t *)data + 4, buf->rest, len - 4);
	return 0;
}

extern "C" int r_os_mbuf_free_chain(os_mbuf *)
{
	s_FreedAcl++;
	return 0;
}

static int ReceiveAcl()
{
	os_mbuf buf = {};

	buf.len = sizeof(s_Acl);
	memcpy(buf.first, s_Acl, 4);
	memcpy(buf.rest, s_Acl + 4, sizeof(s_Acl) - 4);
	return s_AclCb(&buf, nullptr);
}
#endif

// The simulated controller returns Command Complete on its next worker turn.
extern "C" void Esp32BtWorkerPoll(void)
{
#if defined(ESP32C3)
	uint8_t rsp[1 + sizeof(s_Complete)] = { BT_HCI_H4_PKT_EVT };
#endif
	if (s_CommandPending)
	{
		s_CommandPending = false;
#if defined(ESP32C3)
		memcpy(rsp + 1, s_Complete, sizeof(s_Complete));
		assert(s_Callbacks->recv(rsp, sizeof(rsp)) == 0);
		s_Callbacks->ready();
#else
		assert(s_EvtCb(s_Complete, nullptr) == 0);
#endif
	}
}

int main()
{
	alignas(CFifo_t) static uint8_t pktmem[BT_HCI_H4_PKTMEM_SIZE(2)];
	BtHciH4Dev_t *h4;
	uint8_t malformed[] = { 0x0E, 4, 1 };
	const int depth = BT_HCI_H4_CTLR_PKT_COUNT;

	assert(!Esp32BtHciAttach(pktmem, 0));
#if defined(ESP32C3)
	s_Refuse = true;
	assert(!Esp32BtHciAttach(pktmem, sizeof(pktmem)));
	s_Refuse = false;
#endif
	h4 = Esp32BtHciAttach(pktmem, sizeof(pktmem));
	assert(h4);
	assert(!Esp32BtHciAttach(pktmem, sizeof(pktmem)));
	h4->TimeoutMs = 1;
	assert(BtHciH4Send(h4, BT_HCI_H4_PKT_CMD, s_Reset, sizeof(s_Reset)));
	assert(s_CommandPending && s_NotifyCount == 0 && s_RspCount == 0);
	BtHciH4Poll(h4);
	assert(!s_CommandPending && s_NotifyCount == 1 && s_RspCount == 1);
	assert(Esp32BtHciReceive(BT_HCI_H4_PKT_EVT, malformed, sizeof(malformed)) != 0);
	assert(Esp32BtHciReceive(BT_HCI_H4_PKT_CMD, s_Reset, sizeof(s_Reset)) != 0);
	assert(!BtHciH4Send(h4, BT_HCI_H4_PKT_EVT, s_Complete, sizeof(s_Complete)));
	assert(s_NotifyCount == 1);

	for (int i = 0; i < depth; i++)
	{
		assert(ReceiveAcl() == 0);
	}
	assert(ReceiveAcl() != 0);
	assert(s_RxCount == 0);
	assert(!BtHciH4Process(h4, 0));
	assert(s_RxCount == (unsigned)depth);
	assert(ReceiveAcl() == 0);
	assert(!BtHciH4Process(h4, 0));
	assert(s_RxCount == (unsigned)depth + 1);

	s_Refuse = true;
	assert(!BtHciH4Send(h4, BT_HCI_H4_PKT_ACL, s_Acl, sizeof(s_Acl)));
	assert(!BtHciH4Send(h4, BT_HCI_H4_PKT_CMD, s_Reset, sizeof(s_Reset)));
	assert(s_SubmitCount == 1);
	s_Refuse = false;
	assert(BtHciH4Send(h4, BT_HCI_H4_PKT_ACL, s_Acl, sizeof(s_Acl)));
	assert(s_SubmitCount == 2);
#if defined(ESP32C3)
	assert(!Esp32BtHciTxReady());
	assert(s_InFlight[0] == BT_HCI_H4_PKT_ACL);
	assert(memcmp(s_InFlight + 1, s_Acl, sizeof(s_Acl)) == 0);
	s_Callbacks->ready();
	assert(Esp32BtHciTxReady());
#else
	assert(s_FreedEvt == 1);
	assert(s_FreedAcl == (unsigned)depth + 2);
	s_AppendError = true;
	assert(!BtHciH4Send(h4, BT_HCI_H4_PKT_ACL, s_Acl, sizeof(s_Acl)));
	assert(s_FreedAcl == (unsigned)depth + 3 && s_SubmitCount == 2);
#endif
	return 0;
}
