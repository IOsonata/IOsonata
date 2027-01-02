/**-------------------------------------------------------------------------
@file	wifi_ipc_nrf71.h

@brief	nRF71 Wi-Fi core mailboxes and shared data.

@author	Hoang Nguyen Hoan
@date	Jan. 2, 2027

@license

MIT License

Copyright (c) 2027, I-SYST inc., all rights reserved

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
#ifndef __WIFI_IPC_NRF71_H__
#define __WIFI_IPC_NRF71_H__

#include <stdint.h>

#define WIFI_RX_COUNT			9
#define WIFI_RX_SIZE			2048
#define WIFI_CMD_SIZE			1024
#define WIFI_AUTH_SIZE			2124
#define WIFI_TX_COUNT			4
#define WIFI_TX_SIZE			1600
#define WIFI_CMD_COUNT			8
#define WIFI_MBOX_SIZE			2048

typedef struct {
	volatile uint32_t Read;
	volatile uint32_t Write;
	uint8_t Data[WIFI_MBOX_SIZE - 8];
} WifiMailbox_t;

typedef struct {
	volatile uint32_t Ack;
	uint8_t Data[WIFI_CMD_SIZE];
} WifiCmdBuffer_t;

// RAM2 is visible to both Wi-Fi processors. Host state stays in application RAM.
typedef struct {
	WifiMailbox_t Tx;
	WifiMailbox_t Rx;
	volatile uint32_t Spare[4096];
	uint32_t Vtf[4];
	WifiCmdBuffer_t Cmd[WIFI_CMD_COUNT];
	volatile uint32_t AuthAck;
	uint8_t Auth[WIFI_AUTH_SIZE];
	uint8_t Rf[768];
	uint8_t Scan[8192];
	uint8_t Packet[WIFI_RX_COUNT][WIFI_RX_SIZE];
	uint8_t Frame[WIFI_TX_COUNT][WIFI_TX_SIZE];
} WifiShared_t;

enum {
	WIFI_ERROR_ACCESS = 1,
	WIFI_ERROR_WICR,
	WIFI_ERROR_RESET,
	WIFI_ERROR_BIND,
	WIFI_ERROR_IPC,
	WIFI_ERROR_INIT,
	WIFI_ERROR_INTERFACE,
	WIFI_ERROR_BUSY,
	WIFI_ERROR_CONFIG,
	WIFI_ERROR_SCAN,
	WIFI_ERROR_NETWORK,
	WIFI_ERROR_AUTH,
	WIFI_ERROR_ASSOC,
	WIFI_ERROR_WPA,
	WIFI_ERROR_TIMEOUT,
	WIFI_ERROR_KEYS,
};

typedef void (*WifiIpcHandler_t)(const uint8_t *pData, uint32_t Len);

extern WifiShared_t g_nRF71WifiMem;

int nRF71WifiIpcInit(WifiIpcHandler_t Handler);
bool nRF71WifiIpcClose(void);
bool nRF71WifiIpcSend(const void *pData, uint32_t Len, bool bKey = false);
bool nRF71WifiIpcProcess(void);
void nRF71WifiIpcEnable(void);
void nRF71WifiIpcService(void);

#endif // __WIFI_IPC_NRF71_H__
