/**-------------------------------------------------------------------------
@file	bt_esp32c6_private.h

@brief	Private ESP32-C6 controller initialization and HCI buffer functions.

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
#ifndef IOSONATA_BT_ESP32C6_PRIVATE_H
#define IOSONATA_BT_ESP32C6_PRIVATE_H

#include <stdint.h>

#define ESP32_BT_POOL_ERROR		(-18)

#define BT_MAC_SOURCE 4
#define BT_RTC_SOURCE 7

bool Esp32C6BtNvmEnable(void);
void Esp32C6BtNvmDisable(void);
bool Esp32C6BtAlarmPending(uint32_t BudgetUs);
void Esp32C6OsiAbort(void);
int Esp32C6OsiInit(uint8_t Links, uint8_t Buffers, uint16_t DataLen, int8_t Power);
void Esp32C6OsiCheckStatus(void);

/* Private PHY interface for the C6 controller. */
void Esp32BtPhyDisable(void);
void Esp32BtPhyAddress(uint8_t *pAddr);

extern "C" {
struct os_mbuf;
int __real_r_ble_hw_encrypt_block(uint8_t *pBlock);
int __wrap_r_ble_hw_encrypt_block(uint8_t *pBlock);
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

#endif
