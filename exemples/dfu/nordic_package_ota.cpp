// Nordic Secure DFU over the board UART, with S140 installed and disabled.
// SPDX-License-Identifier: MIT
#include "coredev/uart.h"
#include "crypto/crypto_softsha256.h"
#include "crypto/crypto_uecc.h"
#include "dfu/dfu_nordic_objects.h"
#include "board.h"

extern const uint8_t pk[64];
extern const uint8_t __dfu_nordic_stage_start[];
extern const uint8_t __dfu_nordic_stage_end[];

static const IOPinCfg_t s_Pins[] = UART_PINS;
alignas(4) static uint8_t s_Rx[CFIFO_MEMSIZE(1024)];
alignas(4) static uint8_t s_Tx[CFIFO_MEMSIZE(128)];
alignas(4) static uint8_t s_Object[4096];
static uint8_t s_Frame[DFU_UART_MTU + 1];
static const UARTCfg_t s_UartCfg = {
	.DevNo = UART_DEVNO,
	.pIOPinMap = s_Pins,
	.NbIOPins = sizeof(s_Pins) / sizeof(s_Pins[0]),
	.Rate = 115200,
	.DataBits = 8,
	.Parity = UART_PARITY_NONE,
	.StopBits = 1,
	.FlowControl = UART_FLWCTRL_NONE,
	.bIntMode = true,
	.IntPrio = 6,
	.bFifoBlocking = true,
	.RxMemSize = sizeof(s_Rx),
	.pRxMem = s_Rx,
	.TxMemSize = sizeof(s_Tx),
	.pTxMem = s_Tx,
};

int main()
{
	static UART uart;
	static DfuNordicObjects objects;
	static DfuNordicSerial serial;
	static CryptoSoftSha256Hash sha;
	alignas(16) static uint8_t ecc[CRYPTO_UECC_VERIFY_MEMSIZE];
	// DER SubjectPublicKeyInfo prefix for an uncompressed P-256 public key.
	uint8_t der[DFU_IMG_P256_DER_LEN] = {
		0x30,0x59,0x30,0x13,0x06,0x07,0x2a,0x86,0x48,0xce,0x3d,0x02,0x01,
		0x06,0x08,0x2a,0x86,0x48,0xce,0x3d,0x03,0x01,0x07,0x03,0x42,0x00,0x04
	};
	DfuImgKey_t key = { der, sizeof(der) };
	DfuBootCfg_t keys = { &sha, CryptoUeccVerifyCreate(ecc, sizeof(ecc)), &key, 1, true, false };
	DfuStore_t store;
	uintptr_t start = (uintptr_t)__dfu_nordic_stage_start;
	UARTDev_t *dev = uart;

	for (unsigned i = 0; i < 32; i++)
	{
		der[DFU_IMG_P256_DER_POINT + i] = pk[31-i];
		der[DFU_IMG_P256_DER_POINT + 32 + i] = pk[63-i];
	}
	if (!DfuStoreTgt(&store, start, (uintptr_t)__dfu_nordic_stage_end - start) ||
		!objects.Init(store, keys, s_Object, sizeof(s_Object), DFU_UART_MTU) ||
		!uart.Init(s_UartCfg) || !serial.Init(objects, uart, s_Frame, sizeof(s_Frame)))
	{
		return 1;
	}
	for (;;)
	{
		serial.Poll();
		if (objects.Pending() && !CFifoPeek(dev->hTxFifo) && dev->bTxReady)
		{
			DfuTgtReset();
		}
	}
}
