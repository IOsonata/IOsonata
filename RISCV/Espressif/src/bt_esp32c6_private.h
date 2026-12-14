/* SPDX-License-Identifier: MIT */
/* Private C ABI of the ESP32-C6 controller port. */
#pragma once
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

#define ESP32_BT_POOL_ERROR		(-18)

void Esp32C6OsiAbort(void);
int Esp32C6OsiInit(uint8_t Links, uint8_t Buffers, uint16_t DataLen, int8_t Power);
void Esp32C6OsiCheckStatus(void);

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

#ifdef __cplusplus
}
#endif
