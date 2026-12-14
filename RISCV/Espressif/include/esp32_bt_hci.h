/* SPDX-License-Identifier: MIT */
#ifndef IOSONATA_ESP32_BT_HCI_H
#define IOSONATA_ESP32_BT_HCI_H

#include "bluetooth/bt_hci_h4.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Internal to the ESP32 controller port. The chip startup code must enable
 * the controller and its packet pools before attaching the host, once. */
BtHciH4Dev_t *Esp32BtHciAttach(uint8_t *pPktMem, uint32_t PktMemSize);

/* Controller callbacks deliver one complete event or ACL packet, excluding
 * its H4 type byte. The caller owns pData and may release it on return. */
int Esp32BtHciReceive(uint8_t Type, const uint8_t *pData, uint16_t Len);

/* Implemented by the selected chip's controller transport. */
bool Esp32BtHciRegister(void);
bool Esp32BtHciTxReady(void);
bool Esp32BtHciSend(const uint8_t *pPacket, uint16_t Len);

#ifdef __cplusplus
}
#endif

#endif
