/**-------------------------------------------------------------------------
@file	wifi_mac_packet_esp32c6.cpp

@brief	Independent C6, C61 and C5 packet initialization, RX DMA and frame TX.

@author	Hoang Nguyen Hoan
@date	Dec. 20, 2026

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
#include "app_evt_handler.h"
#include "net/wifi.h"
#include "coredev/system_core_clock.h"
#include "idelay.h"
#include "interrupt_esp32.h"
#include "phy_esp32.h"
#include "system_modem_esp32c6.h"
#include "syslog.h"
#include "wifi_mac_packet_esp32c6.h"

// Hardware observations and their pinned reference functions are recorded in
// WifiMacPacketTest/register-notes.md. No libpp or net80211 code is linked.
//
// The C61 and C5 MAC is MAC version 3 (ESP-IDF SOC_WIFI_MAC_VERSION_NUM, 2 on
// the C6). Its offsets and values come from the same functions of the pinned
// C61 and C5 libpp: some registers moved and a few vendor values differ.
// MAC_V2_V3 selects the value of the MAC version for a register or a value
// used once, MAC_V3 the C61 or the C5 value where these two differ.
#if defined(ESP32C61) || defined(ESP32C5)
#define MAC_VERSION_3
#define MAC_V2_V3(V2, V3)    (V3)
#else
#define MAC_V2_V3(V2, V3)    (V2)
#endif
#if defined(ESP32C5)
#define MAC_V3(C61, C5)      (C5)
#define MAC_CHIP             "C5"
#elif defined(ESP32C61)
#define MAC_V3(C61, C5)      (C61)
#define MAC_CHIP             "C61"
#else
#define MAC_V3(C61, C5)      (C61)
#define MAC_CHIP             "C6"
#endif
// phy_get_max_pwr bytes per rate: TX power, response power, and on the C5 the
// power the C5 MAC takes for its trigger based and HT response tables
#if defined(ESP32C5)
#define MAC_POWER_BYTES      3U
#define MAC_POWER_HE         2U
// The C5 runs on a 40 or 48 MHz crystal, the C6 and C61 on 40 MHz
#define MAC_XTAL_OK(Mhz)     ((Mhz) == 40 || (Mhz) == 48)
#else
#define MAC_POWER_BYTES      2U
#define MAC_POWER_HE         0U
#define MAC_XTAL_OK(Mhz)     ((Mhz) == 40)
#endif

// Retained libphy ABI, checked against the pinned C6 PHY and its callers.
extern "C" {
void phy_wifi_enable_set(uint8_t Enable);
#if defined(MAC_VERSION_3)
// The C61 and C5 libphy name of chip_v7_set_chan (same callers and arguments)
void phy_chip_set_chan(uint16_t Channel, uint8_t Secondary);
#else
void chip_v7_set_chan(uint16_t Channel, uint8_t Secondary);
#endif
// The C5 fills three bytes per rate, the C6 and C61 two
void phy_get_max_pwr(uint8_t Rate, int8_t *pPower);
void phy_disable_low_rate(void);
}
#define MAC_BASE             0x600A4000U
#define MAC_RX_CONTROL       0x080U
#define MAC_RX_BASE          0x084U
#define MAC_RX_NEXT          0x088U
#define MAC_RX_LAST          0x08CU
#define MAC_CONTROL          0xC00U
#define MAC_IRQ_ENABLE       0xC40U
#define MAC_IRQ_RAW          0xC44U
#define MAC_IRQ_EVENT        0xC48U
#define MAC_IRQ_CLEAR        0xC4CU
#define MAC_ADDRESS_HIGH     0xC70U
#define MAC_BLOCK_CONTROL    0xCA8U
#define MAC_BLOCK_STOP_MASK  0x00FF1000U
#define MAC_BLOCK_BUSY_MASK  MAC_V2_V3(0x00006000U, 0x0000E000U)
#define MAC_TX_ERROR_CLEAR   0xCACU
#define MAC_TX_ERROR         0xCB0U
#define MAC_TX_DONE_CLEAR    0xCB4U
#define MAC_TX_DONE          0xCB8U
#define MAC_TX_QUEUE         0xD6CU
#define MAC_READY            0xDDCU
// Transmit slot of queue 0 (slot n at these offsets minus n times the
// stride). The C61 and C5 slot has one more register after +1490.
#define MAC_TX_PLCP          MAC_V2_V3(0x1488U, 0x14B0U)
#define MAC_TX_PRIORITY      MAC_V2_V3(0x1490U, 0x14B8U)
#define MAC_TX_HTSIG         MAC_V2_V3(0x1494U, 0x14C0U)
#define MAC_TX_POWER         MAC_V2_V3(0x14ACU, 0x14D8U)
#define MAC_TX_AMPDU         MAC_V2_V3(0x14B0U, 0x14DCU)
#define MAC_TX_LENGTH        MAC_V2_V3(0x14B8U, 0x14E4U)
#define MAC_TX_RTS           MAC_V2_V3(0x14BCU, 0x14E8U)
#define MAC_TX_DURATION      MAC_V2_V3(0x14C0U, 0x14ECU)
#define MAC_TX_RESULT        MAC_V2_V3(0x14E8U, 0x1514U)
#define MAC_TX_SLOT_STRIDE   MAC_V2_V3(116U, 120U)
// Block ack that answered queue 0, C6 hal_mac_tx_get_blockack: starting
// sequence number in bits 15:4, then the bitmap, bits 0 to 31 and 32 to 63
#define MAC_TX_BA_SEQUENCE   MAC_V2_V3(0x14DCU, 0x1508U)
#define MAC_TX_BA_LOW        MAC_V2_V3(0x14D8U, 0x1504U)
#define MAC_TX_BA_HIGH       MAC_V2_V3(0x14D4U, 0x1500U)
#define MAC_IRQ_RX           (1U << 14)
#define MAC_IRQ_TX           (1U << 7)
#define MAC_IRQ_TX_COLLISION (1U << 8)
#define MAC_IRQ_TX_LIFETIME  (1U << 19)
#define MAC_IRQ_TX_MASK      (MAC_IRQ_TX | MAC_IRQ_TX_COLLISION | MAC_IRQ_TX_LIFETIME)
#define MAC_IRQ_MASK         (MAC_IRQ_RX | MAC_IRQ_TX_MASK)
#define MAC_RX_ENABLE        (1U << 31)
#define MAC_RX_RELOAD        1U
#define MAC_DMA_OWNER        (1U << 31)
#define MAC_DMA_EOF          (1U << 30)
#define MAC_DMA_SIZE_MASK    0x3FFFU
#define MAC_IRQ_SOURCE       0U
#define MAC_IRQ_CPU          1U
#define MAC_RX_COUNT         8U
#define MAC_RX_BYTES         2048U
#define MAC_RX_FRAME_MAX     4096U
// Copy buffer of a frame sent from outside the transmit memory, with its
// eight-byte DMA header and the FCS or MIC
#define MAC_TX_BYTES         2048U
#define MAC_GUARD            0xDEADBEEFU
#define MAC_TX_TIMEOUT_MS    500U
#define MAC_CRYPTO_CONTROL   0x800U
#define MAC_KEY_VALID        0x814U
#define MAC_KEY_TABLE        0x1800U
#define MAC_KEY_STRIDE       40U
#define MAC_KEY_COUNT        5U
#define MAC_KEY_PAIRWISE     4U
#define MAC_CRYPTO_CCMP      0x00030103U
// Block ack agreements for received frames, C6 hal_agreement_add_rx_ba:
// entry n at the offsets below minus the stride times n (40 on the C6, 36 on
// the C61 and C5). The station interface takes entries 0 to 3. The MAC
// answers the A-MPDU and block ack requests of an agreement with a block ack.
#define MAC_BA_CONFIG        MAC_V2_V3(0x290U, 0x274U)
#define MAC_BA_PEER_HIGH     MAC_V2_V3(0x294U, 0x278U)
#define MAC_BA_PEER_LOW      MAC_V2_V3(0x298U, 0x27CU)
#define MAC_BA_SSN           MAC_V2_V3(0x2A0U, 0x284U)
#define MAC_BA_CLEAR0        MAC_V2_V3(0x2A8U, 0x28CU)
#define MAC_BA_CLEAR1        MAC_V2_V3(0x2B0U, 0x294U)
#define MAC_BA_USED          MAC_V2_V3(0x2B4U, 0x298U)
#define MAC_BA_STRIDE        MAC_V2_V3(40U, 36U)
// Enable bits of an agreement: the low field is 5 on the C6, 1 on the C61
// and C5
#define MAC_BA_ENABLE        MAC_V2_V3(0xC0000005U, 0xC0000001U)
#define MAC_BA_COUNT         4U
#define MAC_BA_WINDOW        64U

// C6 uses fourteen-bit size/length, not the older ESP32 twelve-bit layout.
typedef struct {
	volatile uint32_t Control;
	uint32_t Buffer;
	volatile uint32_t Next;
} MacDescriptor_t;

// One bounded SRAM region, as in the existing C6 controller allocation.
// Only memory accessed by packet DMA belongs in this block.
typedef struct {
	MacDescriptor_t RxDesc[MAC_RX_COUNT];
	uint8_t RxMem[MAC_RX_COUNT][MAC_RX_BYTES + 4];
	MacDescriptor_t TxDesc[WIFI_MAC_AMPDU_COUNT];
	uint8_t TxMem[MAC_TX_BYTES + 4];
	// The caller's transmit queue: its frames are sent in place
	uint8_t TxQueue[WIFI_MAC_TX_QUEUE_BYTES];
} MacDmaMemory_t;

typedef struct {
	uint16_t Offset;
	uint32_t Clear;
	uint32_t Set;
} MacSetting_t;

typedef struct {
	uint8_t Key[16];
	uint8_t Bssid[6];
	uint8_t Index;
} MacKey_t;

static_assert(sizeof(MacDescriptor_t) == 12, "C6 DMA descriptor size");
static_assert(sizeof(MacDmaMemory_t) == 31972, "C6 bounded DMA allocation");
static_assert(offsetof(MacDmaMemory_t, RxMem) % 4 == 0, "C6 RX buffer alignment");
static_assert(offsetof(MacDmaMemory_t, TxMem) % 4 == 0, "C6 TX buffer alignment");
static_assert(offsetof(MacDmaMemory_t, TxQueue) % 4 == 0, "C6 TX queue alignment");
static_assert(WIFI_MAC_AMPDU_COUNT * MAC_TX_BYTES <= 0xFFFFU, "A-MPDU length in the HT-SIG length");
alignas(4) static MacDmaMemory_t s_Dma;
alignas(4) static uint8_t s_Frame[MAC_RX_FRAME_MAX];
static int8_t s_Power[43][MAC_POWER_BYTES];
static WifiMacPacketCfg_t s_Cfg;
static WifiMacPacketStats_t s_Stats;
static MacDescriptor_t *s_pRxHead;
static MacDescriptor_t *s_pRxTail;
static MacDescriptor_t *s_pLastRx;
static volatile uint32_t s_PendingEvents;
static volatile bool s_bPending;
static volatile bool s_bQueued;
static bool s_bHoldRx;
static bool s_bClocks;
static bool s_bPhy;
static bool s_bIrq;
static bool s_bRam;
static bool s_bActive;
static bool s_bBuffers;
static bool s_bRearm;
static bool s_bFault;
static volatile bool s_bTx;			// Also set and cleared in the MAC interrupt
static bool s_bProcessing;
static bool s_bAck;
static bool s_bBlockAck;			// The transmission expects a block ack
static bool s_bBlockAckValid;		// and it came: s_BlockAckSsn, s_BlockAckBitmap
static uint16_t s_BlockAckSsn;
static uint64_t s_BlockAckBitmap;
static volatile uint32_t s_TxStart;	// Cycle count at the start, also set there
static volatile uint32_t s_TxNotice;	// Lifetime or collision result to print
static uint32_t s_Cpu;
static uint32_t s_Mie;
// Protection of OFDM and HT frames: RTS at s_ProtectRate first
static volatile bool s_bProtect;
static volatile uint8_t s_ProtectRate;
static uint8_t s_Channel;
static MacKey_t s_KeyChange[MAC_KEY_COUNT];
static uint32_t s_KeyPending;
static uint32_t s_KeyValid;
static bool s_bKeyClear;
// Modem syscon clock registers: 0x600A9800 on the C6, 0x600A9C00 on the C61
// and C5
#define MAC_SYSCON           MAC_V2_V3(0x600A9800U, 0x600A9C00U)
static const uintptr_t s_ClockAddress[] = {
	MAC_SYSCON + 4U, MAC_SYSCON + 0x14U, MAC_SYSCON + 0xCU, 0x600AF018U, 0x600AF020U,
};
static uint32_t s_ClockBefore[sizeof(s_ClockAddress) / sizeof(s_ClockAddress[0])];
// Read the existing System Core service's modem SRAM policy for diagnostics
// and release verification. All policy writes stay in that service.
static const uintptr_t s_RamAddress[] = {
	0x60098010U, 0x60099000U, 0x60099010U,
	0x60099014U, 0x60099018U, 0x600990C4U,
};
static uint32_t s_RamBefore[sizeof(s_RamAddress) / sizeof(s_RamAddress[0])];
static const unsigned s_DumpRegisters[] = {
	MAC_READY, MAC_CONTROL, MAC_IRQ_ENABLE, MAC_IRQ_RAW, MAC_IRQ_EVENT,
	MAC_RX_CONTROL, MAC_RX_BASE, MAC_RX_NEXT, MAC_RX_LAST,
	MAC_ADDRESS_HIGH, MAC_BLOCK_CONTROL, 0x0A8,
	MAC_TX_QUEUE, MAC_TX_ERROR, MAC_TX_DONE, MAC_TX_RESULT,
	0xD68, MAC_TX_PLCP, MAC_TX_PRIORITY, MAC_TX_POWER, MAC_TX_RTS,
};
static uint32_t s_DumpValues[sizeof(s_DumpRegisters) / sizeof(s_DumpRegisters[0])];
static uint32_t s_DumpDescriptors[MAC_RX_COUNT][3];
static uint32_t s_DumpRamValues[sizeof(s_RamAddress) / sizeof(s_RamAddress[0])];
// Read-only diagnostics: active radio state and hardware RX counters remain
// useful even when the packet engine produces no DMA completion or interrupt.
static const uintptr_t s_RadioAddress[] = {
	MAC_SYSCON + 0x14U, MAC_SYSCON + 0xCU, MAC_SYSCON + 0x10U, MAC_SYSCON + 0x18U,
	MAC_SYSCON + 0x1CU, 0x600A0910U, 0x600AF018U, 0x600AF020U,
};
static uint32_t s_DumpRadioValues[sizeof(s_RadioAddress) / sizeof(s_RadioAddress[0])];
// dbg_read_rx_count: the C61 and C5 counters from 0x354 on are 12 bytes
// higher
#define MAC_RX_COUNTER(C6)   ((C6) >= 0x354U ? MAC_V2_V3((C6), (C6) + 12U) : (C6))
static const unsigned s_RxCounterRegisters[] = {
	0x30C, MAC_RX_COUNTER(0x380), MAC_RX_COUNTER(0x37C), MAC_RX_COUNTER(0x358),
	MAC_RX_COUNTER(0x354), MAC_RX_COUNTER(0x360), MAC_RX_COUNTER(0x35C),
	MAC_RX_COUNTER(0x384), MAC_RX_COUNTER(0x388), 0x310, 0x318, 0x320, 0x324,
};
static uint32_t s_DumpRxCounters[sizeof(s_RxCounterRegisters) / sizeof(s_RxCounterRegisters[0])];

static void MacDispatch(uint32_t Evt, void *pCtx);
static void MacFail(const char *pReason);
static void MacCryptoApply(void);

static uint32_t MacRead(unsigned Offset)
{
	return *(volatile uint32_t *)(MAC_BASE + Offset);
}

static void MacWrite(unsigned Offset, uint32_t Value)
{
	*(volatile uint32_t *)(MAC_BASE + Offset) = Value;
}

static void MacModify(unsigned Offset, uint32_t Clear, uint32_t Set)
{
	MacWrite(Offset, (MacRead(Offset) & ~Clear) | Set);
}

static void MacFence(void)
{
	__asm__ volatile ("fence iorw, iorw" ::: "memory");
}

static uint32_t MacWord(const uint8_t *pData)
{
	return (uint32_t)pData[0] | ((uint32_t)pData[1] << 8) |
		((uint32_t)pData[2] << 16) | ((uint32_t)pData[3] << 24);
}

static void MacKeyWipe(void *pMemory, size_t Length)
{
	volatile uint8_t *p = (volatile uint8_t *)pMemory;

	while (Length--)
	{
		*p++ = 0;
	}
}

static void MacCryptoErase(void)
{
	unsigned slot;
	unsigned word;

	// Called with DMA stopped/reset and the Wi-Fi clock still owned. The
	// station exclusively owns these five entries; BLE has a separate engine.
	MacWrite(MAC_KEY_VALID, 0);
	MacWrite(MAC_CRYPTO_CONTROL, 0x30000);
	for (slot = 0; slot < MAC_KEY_COUNT; slot++)
	{
		for (word = 0; word < MAC_KEY_STRIDE; word += 4)
		{
			MacWrite(MAC_KEY_TABLE + slot * MAC_KEY_STRIDE + word, 0);
		}
	}
	MacFence();
	s_KeyValid = 0;
}

bool WifiMacPacketKeysReady(void)
{
	return s_bActive && !s_bFault && !s_KeyPending && !s_bKeyClear &&
		(s_KeyValid & (1U << MAC_KEY_PAIRWISE));
}

bool WifiMacPacketKey(bool bPairwise, unsigned Index, const uint8_t *pKey, const uint8_t *pBssid)
{
	unsigned slot = bPairwise ? MAC_KEY_PAIRWISE : Index;
	MacKey_t *key;

	if (!s_bActive || s_bFault || !pKey || !pBssid || Index > 3 ||
		(bPairwise && Index) || (pBssid[0] & 1) ||
		MacRead(0x000) != MacWord(pBssid) ||
		(MacRead(0x004) & 0x8000FFFFU) !=
			(0x80000000U | pBssid[4] | ((uint32_t)pBssid[5] << 8)))
	{
		return false;
	}
	key = &s_KeyChange[slot];
	memcpy(key->Key, pKey, sizeof(key->Key));
	memcpy(key->Bssid, pBssid, sizeof(key->Bssid));
	key->Index = Index;
	s_KeyPending |= 1U << slot;
	return true;
}

void WifiMacPacketKeysClear(void)
{
	MacKeyWipe(s_KeyChange, sizeof(s_KeyChange));
	s_KeyPending = 0;
	s_KeyValid = 0;
	s_bKeyClear = s_bClocks;
	if (!s_bProcessing && s_bActive)
	{
		MacCryptoApply();
	}
}

uint32_t WifiMacPacketCycles(void)
{
	return IOsonataRiscvCycle32();
}

static uint32_t MacMie(void)
{
	uint32_t state;

	__asm__ volatile ("csrr %0, mstatus" : "=r" (state));
	return state & 8U;
}

static bool MacWait(unsigned Offset, uint32_t Mask, uint32_t Value)
{
	unsigned i;

	for (i = 0; i < 10000; i++)
	{
		if ((MacRead(Offset) & Mask) == Value)
		{
			return true;
		}
		usDelay(1);
	}
	return false;
}

static bool MacBlocksStop(void)
{
	MacModify(MAC_BLOCK_CONTROL, 0, MAC_BLOCK_STOP_MASK);
	usDelay(20);
	if (!MacWait(MAC_BLOCK_CONTROL, MAC_BLOCK_BUSY_MASK, 0))
	{
		return false;
	}
	usDelay(5);
	return true;
}

static void MacApply(const MacSetting_t *pSettings, unsigned Count)
{
	unsigned i;

	for (i = 0; i < Count; i++)
	{
		MacModify(pSettings[i].Offset, pSettings[i].Clear, pSettings[i].Set);
	}
}

static void MacCommonInit(void)
{
	// Common physical-chip timing, ACK rate map, watchdog and RX policy.
	// The C61 and C5 values of hal_he_set_mac_delay (+C58, +C54) and
	// hal_he_set_bbrxhung_time (+C1C) differ; the 0x0F8 block is 4 higher.
	// Their hal_he_set_mac_delay adds a random 0 to 10 to the two delays in
	// bits 9:0 of +C58 and 30:21 of +C54; the values here add zero.
	static const MacSetting_t settings[] = {
		{0xC8C, 0, 0x8080A000}, {0xC8C, 0, 0x00001000},
		{0xC8C, 0, 0x10000000}, {0xC98, 8, 0},
		{MAC_V2_V3(0x0F8, 0x0FC), 0xFFFF0000, 0}, {MAC_V2_V3(0x0FC, 0x100), 0xFFFF0000, 0},
		{MAC_V2_V3(0x100, 0x104), 0xFFFF0000, 0}, {MAC_V2_V3(0x104, 0x108), 0xFFFF0000, 0},
		{MAC_V2_V3(0x0F8, 0x0FC), 0, 0x01000000}, {MAC_V2_V3(0x0FC, 0x100), 0, 0x01000000},
		{MAC_V2_V3(0x0F8, 0x0FC), 0, 0x04000000}, {MAC_V2_V3(0x0FC, 0x100), 0, 0x04000000},
		{0xC8C, 0, 0x200}, {MAC_V2_V3(0x110, 0x114), 0, 1}, {MAC_V2_V3(0x110, 0x114), 0, 0x10},
		{MAC_V2_V3(0x114, 0x118), 0, 0x80000000}, {MAC_V2_V3(0x114, 0x118), 0x0FF00000, 0x01B00000},
		{0xC9C, 0, 3},
		{0xC58, 0x001FFC00, MAC_V2_V3(0x00123400, MAC_V3(0x000EE400, 0x000F0000))},
		{0xC58, 0x3FF, MAC_V2_V3(0xA0, MAC_V3(0xF5, 0x100))},
		{0xC58, 0x7FE00000, 0x0BC00000},
		{0xC54, 0x7FE00000, MAC_V2_V3(0x14000000, MAC_V3(0x1F400000, 0x20200000))},
		{0xC54, 0x001FFC00, 0x0009D800},
		{0xC1C, 0xFFF, MAC_V2_V3(0x11, 0x0F)}, {0xC1C, 0, 0x80000000},
		{0xC1C, 0, 0x40000000},
		{0xC20, 0xFFF, 0xF0}, {0xC24, 0xFFF, 0xF0},
		{0xCA4, 0xF0, 0x40},
		{0xC60, 0, 0x7FFF0000}, {0xC60, 0, 0x80000000},
		{0x308, 0, 2},
	};
	unsigned i;

	MacApply(settings, sizeof(settings) / sizeof(settings[0]));
	MacWrite(MAC_V2_V3(0x440, 0x44C), 0x00090A0B);
	MacWrite(MAC_V2_V3(0x44C, 0x458), 0x00090A0B);
	MacWrite(MAC_V2_V3(0x444, 0x450), 0x00050100);
	MacWrite(MAC_V2_V3(0x450, 0x45C), 0x00050100);
	for (i = 0; i < 4; i++)
	{
		MacModify(0x0D8 + i * 4, 0, 0x280);
		MacModify(0x0D8 + i * 4, 0x400, 0);
		MacModify(0x0D8 + i * 4, 0, 5);
		MacModify(0x0D8 + i * 4, 0x2040, 0);
	}
	for (i = 0; i < 3; i++)
	{
		MacModify(0x0D8 + i * 4, 0x410, 0);
		MacWrite(i * 8, 0);
		MacWrite(4 + i * 8, i == 1 ? 0x40000000 : 0);
		MacWrite(0x05C + i * 8, 0);
		MacWrite(0x060 + i * 8, 0);
	}
}

static void MacPowerInit(void)
{
	static const uint8_t rates[] = {0, 0, 5, 11, 10, 9, 16, 17, 18, 18};
	unsigned i;
	unsigned shift;
	uint32_t rate;

	for (i = 0; i < 43; i++)
	{
		phy_get_max_pwr(i, s_Power[i]);
	}
	// hal_init_tb_power. The C61 and C5 fill ten entries (+438 bytes 0 and
	// 1). The C5 takes the third byte of the rate (hal_get_tx_pwr with its
	// second argument set).
	for (i = 0; i < MAC_V2_V3(12U, 10U); i++)
	{
		shift = (i & 3U) * 8;
		MacModify(0x430 + (i / 4) * 4, 0x3FU << shift,
			((uint32_t)s_Power[16 + i][MAC_POWER_HE] & 0x3FU) << shift);
	}
	// hal_init_imrsp_power: the HT rates take the third byte on the C5
	for (i = 0; i < sizeof(rates); i++)
	{
		rate = i == 1 ? 1 : rates[i];
		MacModify(0x408 + i * 4, 0x00FF3F00,
			(i >= 6 ? 0x00800000U : 0U) | (rate << 16) |
			(((uint32_t)s_Power[rates[i]][i >= 6 ? MAC_POWER_HE : 0] & 0x3FU) << 8));
	}
}

static void MacHeInit(void)
{
	// The C6 HE-capable packet engine needs its common state initialized
	// even though this diagnostic transmits only legacy, non-aggregate frames.
	// The C61 and C5 order and values follow their hal_he_init, hal_init_bf
	// and hal_he_set_bf_report_rate. Their hal_init has no second interface
	// setup (C6 +0E0, +02C and +034). The C5 hal_init_bf also sets +C78 bit
	// 26 and clears bits 28:27.
	static const MacSetting_t settings[] = {
		{0xC80, 0x80000000, 0}, {0xC80, 0x40000000, 0},
		{0xC78, 0x00200000, 0}, {0xC78, 0x00800000, 0},
		{0xC78, 0, 0x00080000}, {0xC78, 0xFF00, 0x7100},
		{0xC78, 0xFE, 0x20}, {0xC78, 0x70000, 0x50000},
#if defined(MAC_VERSION_3)
		{0xC78, 0, 0x02000000},
#endif
		{MAC_V2_V3(0x474, 0x480), 0, 0x80000000}, {MAC_V2_V3(0x470, 0x47C), 0xFFF000, 0x801000},
#if defined(ESP32C5)
		{0xC78, 0, 0x04000000}, {0xC78, 0x18000000, 0},
#endif
		{0x09C, 4, 0}, {0x09C, 0, 8},
		{MAC_V2_V3(0x458, 0x464), MAC_V2_V3(0x0FFFFFFF, 0x07FFFFFF), MAC_V2_V3(0x04081020, 0x00804020)},
		{MAC_V2_V3(0x10C, 0x110), 0xC0000, 0x80000},
		{0x048, MAC_V2_V3(0xFC, 0x1F8), MAC_V2_V3(0xF0, 0x1E0)},
		{0xC2C, MAC_V2_V3(0x1000, 0), MAC_V2_V3(0, 0x1000)},
		{MAC_V2_V3(0xDF8, 0xE00), 0, 0x8000}, {MAC_V2_V3(0xDF8, 0xE00), 0x4000, 0},
		{0xC7C, 0, 0x400},
#if defined(MAC_VERSION_3)
		{0x404, 0xFFFFFFFF, 0x80808080},
#endif
		{0x400, 0x3F0, 0x350},
		{0xC80, 0xFF8, 0xBE0},
		{0xD60, 0x40000000, 0}, {0xD50, 0x40000000, 0},
		{0xD40, 0x40000000, 0}, {0xD30, 0x40000000, 0},
		{0xC98, 0, 4}, {0xCBC, 0, 0x80000000},
		{0xC88, 0, 2}, {0xC88, 0, 1}, {MAC_V2_V3(0x2D4, 0x2B8), 0xC0000000, 0x40000000},
		{0x038, 0, 0x400000}, {0x038, 0x3FF800, 0x3FE800},
		{0x03C, 0, 0x800}, {0x03C, 0x7FF, 0},
		{0x03C, 0, 0x800000}, {0x03C, 0x7FF000, 0},
		{0xC84, 0xFFFC0000, (7U << 25) | (31U << 18)},
		{0x400, 0, 0x20000},
#if defined(MAC_VERSION_3)
		{0x10C, 1, 0}, {0xC7C, 0x40000, 0},
#endif
		{0x020, 0x100, 0}, {0x020, 0x20000, 0},
#if !defined(MAC_VERSION_3)
		{0x0E0, 0x100, 0}, {0x0E0, 2, 0},
		{0x02C, 0x100, 0}, {0x02C, 0, 0x1FE00}, {0x02C, 0xFF, 0},
		{0x034, 0xFF0000, 0},
#endif
		{0x020, 0, 0x1FE00}, {0x020, 0xFF, 0}, {0x028, 0xFF0000, 0},
	};
#if !defined(MAC_VERSION_3)
	uint32_t delay;
#endif
	unsigned i;

	MacApply(settings, sizeof(settings) / sizeof(settings[0]));
#if defined(MAC_VERSION_3)
	// C61 and C5 hal_init_bf write a fixed value to bits 31:20 (0x016 on the
	// C61, 0x690 on the C5), with no PHY register write
	MacModify(0xDE0, 0xFFF00000, MAC_V3(0x01600000U, 0x69000000U));
#else
	delay = (((MacRead(0xDE0) >> 20) & 31U) + 1U) & 31U;
	MacModify(0xDE0, 0x01F00000, delay << 20);
	*(volatile uint32_t *)0x600A7128U =
		(*(volatile uint32_t *)0x600A7128U & 0x00FFFFFFU) | 0xD2000000U;
#endif
	for (i = 0x15F0; i <= 0x17CC; i += 4)
	{
		MacWrite(i, 0);
	}
	for (i = 0; i < 8; i++)
	{
		MacModify(0xD64 - i * 16, 4, 0);
	}
	MacPowerInit();
}

static void MacPacketInit(void)
{
	static const uint32_t filters[][3] = {
		{0x23006, 0x608, 0xFFFF}, {0x23006, 0x808, 0xFFFF},
		{0x23006, 0x8E88, 0xFFFF}, {0x2301C, 0x44004300, 0xFFFFFFFF},
		{0x2301C, 0x43004400, 0xFFFFFFFF}, {0x23011, 1, 0xFF},
	};
	unsigned i;
	uint8_t mac[6];

	MacCommonInit();
	MacHeInit();
	for (i = 0; i < 6; i++)
	{
		MacWrite(MAC_V2_V3(0x120, 0x124) + i * 4, filters[i][0]);
		MacWrite(MAC_V2_V3(0x13C, 0x140) + i * 4, filters[i][1]);
		MacWrite(MAC_V2_V3(0x158, 0x15C) + i * 4, filters[i][2]);
	}
	MacModify(MAC_V2_V3(0x11C, 0x120), 0, 0x3F00);
	MacModify(MAC_V2_V3(0x11C, 0x120), 0, 0x7E);
	// The C61 and C5 receive parser counts no channel estimate, so these
	// chips keep the CSI capture enable (bit 23, vendor hal_mac_set_csi) clear
	MacModify(0x098, MAC_V2_V3(0, 0x00800000), 0x08000000);
	phy_disable_low_rate();
	// Each channel starts without station keys. Scan/discovery is unprotected.
	MacCryptoErase();
	MacKeyWipe(s_KeyChange, sizeof(s_KeyChange));
	s_KeyPending = 0;
	s_bKeyClear = false;
	MacWrite(0x804, 0x30000);
	MacWrite(0x808, 0);
	MacWrite(0x80C, 0);
	MacWrite(0x810, 0);
	for (i = 0; i < 8; i++)
	{
		MacModify(MAC_TX_RTS - i * MAC_TX_SLOT_STRIDE, 7, 0);
		MacModify(MAC_TX_RTS - i * MAC_TX_SLOT_STRIDE, 8, 0);
		MacModify(MAC_TX_RTS - i * MAC_TX_SLOT_STRIDE, 0, 0x20);
		MacModify(MAC_TX_RTS - i * MAC_TX_SLOT_STRIDE, 0x10, 0);
	}
	MacModify(MAC_V2_V3(0x2CC, 0x2B0), 7, 0);
	MacModify(MAC_V2_V3(0x2CC, 0x2B0), 0, 0x20);
	MacModify(0x098, 0xFF, 1);
	MacModify(0x098, 0xFF00, 0x100);
	MacModify(MAC_RX_CONTROL, 0, 0x08000000);
	// Awake-only single-radio test: no RTC conversion or Bluetooth schedule.
	*(volatile uint32_t *)MAC_V2_V3(0x600AD030U, 0x600AD830U) &= ~0x08000000U;
	// The C61 and C5 hal_init also sets bit 4
	MacModify(0xDD8, 0, MAC_V2_V3(0x20, 0x30));
	MacModify(0x2FC, 0xFF, 0);
	MacModify(0xDD8, 0xF, 1);
	// Receive management/data through sniffer policy. Control promiscuity
	// remains disabled; beacon and probe-response frames need no extra mask.
	MacModify(0x0E4, 0, 0x20000);
	MacModify(0x0E4, 0x38F, 0);
	Esp32PhyMac(mac);
	MacWrite(0x05C, (uint32_t)mac[0] | ((uint32_t)mac[1] << 8) |
		((uint32_t)mac[2] << 16) | ((uint32_t)mac[3] << 24));
	MacWrite(0x060, (uint32_t)mac[4] | ((uint32_t)mac[5] << 8) | 0x10000);
}

static bool MacDescriptorValid(const MacDescriptor_t *pDesc)
{
	uintptr_t address;
	uintptr_t first;

	address = (uintptr_t)pDesc;
	first = (uintptr_t)s_Dma.RxDesc;
	return address >= first && address < first + sizeof(s_Dma.RxDesc) &&
		(address - first) % sizeof(MacDescriptor_t) == 0;
}

static bool MacGuards(void)
{
	unsigned i;

	for (i = 0; i < MAC_RX_COUNT; i++)
	{
		if (*(volatile uint32_t *)(s_Dma.RxMem[i] + MAC_RX_BYTES) != MAC_GUARD)
		{
			return false;
		}
	}
	return *(volatile uint32_t *)(s_Dma.TxMem + MAC_TX_BYTES) == MAC_GUARD;
}

static void MacRxPrepare(MacDescriptor_t *pDesc)
{
	unsigned index;

	index = pDesc - s_Dma.RxDesc;
	pDesc->Buffer = (uint32_t)(uintptr_t)s_Dma.RxMem[index];
	*(uint32_t *)s_Dma.RxMem[index] = MAC_GUARD;
	*(uint32_t *)(s_Dma.RxMem[index] + MAC_RX_BYTES) = MAC_GUARD;
	pDesc->Control = MAC_DMA_OWNER | (MAC_RX_BYTES << 14) | MAC_RX_BYTES;
}

static void MacBuffersInit(void)
{
	unsigned i;

	for (i = 0; i < MAC_RX_COUNT; i++)
	{
		MacRxPrepare(&s_Dma.RxDesc[i]);
		s_Dma.RxDesc[i].Next = i + 1 < MAC_RX_COUNT ?
			(uint32_t)(uintptr_t)&s_Dma.RxDesc[i + 1] : 0;
	}
	s_pRxHead = s_Dma.RxDesc;
	s_pRxTail = &s_Dma.RxDesc[MAC_RX_COUNT - 1];
	s_pLastRx = nullptr;
	for (i = 0; i < WIFI_MAC_AMPDU_COUNT; i++)
	{
		s_Dma.TxDesc[i].Control = 0;
		s_Dma.TxDesc[i].Buffer = (uint32_t)(uintptr_t)s_Dma.TxMem;
		s_Dma.TxDesc[i].Next = 0;
	}
	*(uint32_t *)(s_Dma.TxMem + MAC_TX_BYTES) = MAC_GUARD;
	MacFence();
	MacModify(0x07C, 0xFF, 0);
	MacWrite(MAC_RX_BASE, (uint32_t)(uintptr_t)s_pRxHead);
	s_bBuffers = true;
}

static void MacCryptoApply(void)
{
	uint32_t irqEnable;
	uint32_t rxEnable;
	uint32_t blockStops;
	uint32_t metadata;
	uint32_t offset;
	uint32_t value;
	uint32_t valid;
	unsigned slot;
	unsigned word;
	MacKey_t *key;
	bool verified = true;

	if ((!s_KeyPending && !s_bKeyClear) || s_bTx || !s_bActive || s_bFault)
	{
		return;
	}
	// A received EAPOL callback can request a key change while a completed
	// DMA batch is being delivered. Apply it only after that batch returns,
	// with TX idle. Stop this MAC's RX/DMA while replacing the key table and
	// discard queued old-key packets before publishing the new key state.
	// CPU interrupts and every other peripheral remain enabled.
	irqEnable = MacRead(MAC_IRQ_ENABLE);
	rxEnable = MacRead(MAC_RX_CONTROL) & MAC_RX_ENABLE;
	blockStops = MacRead(MAC_BLOCK_CONTROL) & MAC_BLOCK_STOP_MASK;
	MacWrite(MAC_IRQ_ENABLE, 0);
	MacModify(MAC_RX_CONTROL, MAC_RX_ENABLE, 0);
	if (!MacBlocksStop())
	{
		MacFail("MAC idle timeout during key installation");
		return;
	}
	MacFence();
	if (s_bKeyClear)
	{
		MacCryptoErase();
	}
	valid = s_KeyValid;
	for (slot = 0; slot < MAC_KEY_COUNT; slot++)
	{
		if (!(s_KeyPending & (1U << slot)))
		{
			continue;
		}
		key = &s_KeyChange[slot];
		offset = MAC_KEY_TABLE + slot * MAC_KEY_STRIDE;
		MacModify(MAC_KEY_VALID, 1U << slot, 0);
		// C6 hal_crypto_set_key_entry: CCMP=3, interface=0, group slots
		// 0..3, pairwise slot4. Key ID belongs to the entry, not its slot.
		// Bits23:21 are the entry type: 3 for a pairwise entry (slot 4 and
		// up), 6 for a group entry. The reference writes 7 only for a WEP
		// key, which serves both unicast and group frames.
		metadata = ((uint32_t)key->Index << 30) | (3U << 18) |
			((slot == MAC_KEY_PAIRWISE ? 3U : 6U) << 21) |
			(key->Index != 3 ? 1U << 27 : 0U) |
			key->Bssid[4] | ((uint32_t)key->Bssid[5] << 8);
		MacWrite(offset, MacWord(key->Bssid));
		MacWrite(offset + 4, metadata);
		for (word = 0; word < 8; word++)
		{
			value = word < 4 ? MacWord(key->Key + word * 4) : 0;
			MacWrite(offset + 8 + word * 4, value);
			verified &= MacRead(offset + 8 + word * 4) == value;
		}
		verified &= MacRead(offset) == MacWord(key->Bssid);
		verified &= MacRead(offset + 4) == metadata;
		MacFence();
		valid |= 1U << slot;
	}
	if (verified)
	{
		MacWrite(MAC_KEY_VALID, valid);
		MacModify(0x810, 0x003FFFC0U, 0);
		// C6 hal_crypto_enable(CCMP, interface0, SPP=false). Bit17 enables
		// protected-management RX on C6; retain BIP verification in software.
		MacWrite(MAC_CRYPTO_CONTROL, valid ? MAC_CRYPTO_CCMP : 0x30000);
		MacFence();
		verified = MacRead(MAC_KEY_VALID) == valid &&
			MacRead(MAC_CRYPTO_CONTROL) == (valid ? MAC_CRYPTO_CCMP : 0x30000);
	}
	MacKeyWipe(s_KeyChange, sizeof(s_KeyChange));
	s_KeyPending = 0;
	s_bKeyClear = false;
	if (!verified)
	{
		MacFail("CCMP key table readback failed");
		return;
	}
	s_KeyValid = valid;
	MacBuffersInit();
	MacWrite(MAC_IRQ_CLEAR, MAC_IRQ_RX);
	s_PendingEvents &= ~MAC_IRQ_RX;
	MacFence();
	MacModify(MAC_BLOCK_CONTROL, MAC_BLOCK_STOP_MASK, blockStops);
	MacModify(MAC_RX_CONTROL, MAC_RX_ENABLE, rxEnable);
	MacWrite(MAC_IRQ_ENABLE, irqEnable);
}

static bool MacRxCcmp(const WifiMacRxView_t *pView)
{
	const uint8_t *frame = pView->pFrame;
	size_t header = 24;
	unsigned slot;
	unsigned keyid;

	if (pView->Length < 32 || pView->State || pView->EndState ||
		!(pView->Match & 1U) || s_KeyPending || s_bKeyClear ||
		MacRead(MAC_CRYPTO_CONTROL) != MAC_CRYPTO_CCMP)
	{
		return false;
	}
	if ((frame[0] & 0x8CU) == 0x88U)
	{
		header = 26;
	}
	if (pView->Length < header + 8 || frame[header + 2] ||
		(frame[header + 3] & 0x3FU) != 0x20)
	{
		return false;
	}
	keyid = frame[header + 3] >> 6;
	slot = (frame[4] & 1U) ? keyid : MAC_KEY_PAIRWISE;
	return ((frame[4] & 1U) || keyid == 0) &&
		(s_KeyValid & MacRead(MAC_KEY_VALID) & (1U << slot));
}

static void MacCapture(void)
{
	unsigned i;

	for (i = 0; i < sizeof(s_DumpRegisters) / sizeof(s_DumpRegisters[0]); i++)
	{
		s_DumpValues[i] = MacRead(s_DumpRegisters[i]);
	}
	for (i = 0; i < MAC_RX_COUNT; i++)
	{
		s_DumpDescriptors[i][0] = s_Dma.RxDesc[i].Control;
		s_DumpDescriptors[i][1] = s_Dma.RxDesc[i].Next;
		s_DumpDescriptors[i][2] = *(volatile uint32_t *)(s_Dma.RxMem[i] + MAC_RX_BYTES);
	}
	for (i = 0; i < sizeof(s_RamAddress) / sizeof(s_RamAddress[0]); i++)
	{
		s_DumpRamValues[i] = *(volatile uint32_t *)s_RamAddress[i];
	}
	for (i = 0; i < sizeof(s_RadioAddress) / sizeof(s_RadioAddress[0]); i++)
	{
		s_DumpRadioValues[i] = *(volatile uint32_t *)s_RadioAddress[i];
	}
	for (i = 0; i < sizeof(s_RxCounterRegisters) / sizeof(s_RxCounterRegisters[0]); i++)
	{
		s_DumpRxCounters[i] = MacRead(s_RxCounterRegisters[i]);
	}
}

static void MacPrintRxCounters(void)
{
	// Widths and meanings come from the pinned dbg_read_rx_count and
	// esp_test_get_hw_rx_statistics. Reads do not clear these counters.
	SysLogPrintf(SysLogGet(), "RX HW ch=%u MPDU=%lu end=%lu ok=%lu FCS=%lu abort=%lu\r\n",
		s_Channel, (unsigned long)(s_DumpRxCounters[0] & 0xFFFFU),
		(unsigned long)(s_DumpRxCounters[1] & 0xFFFFU),
		(unsigned long)(s_DumpRxCounters[2] & 0xFFFFU),
		(unsigned long)(s_DumpRxCounters[3] & 0xFFFFU),
		(unsigned long)(s_DumpRxCounters[4] & 0xFFFFU));
	msDelay(1);
	SysLogPrintf(SysLogGet(), "RX DROP ch=%u buffers=%lu FIFO=%lu BT-block=%lu freq-hop=%lu\r\n",
		s_Channel, (unsigned long)(s_DumpRxCounters[5] & 0xFFFFU),
		(unsigned long)(s_DumpRxCounters[6] & 0xFFFFU),
		(unsigned long)(s_DumpRxCounters[7] & 0xFFFFU),
		(unsigned long)(s_DumpRxCounters[8] & 0xFFFFU));
	msDelay(1);
	SysLogPrintf(SysLogGet(), "RX BB ch=%u CCK-AGC=%lu OFDM=%lu AGC-exit=%lu BB-off=%lu\r\n",
		s_Channel, (unsigned long)(s_DumpRxCounters[9] & 0x3FFU),
		(unsigned long)(s_DumpRxCounters[10] & 0x3FFU),
		(unsigned long)(s_DumpRxCounters[11] & 0x3FFU),
		(unsigned long)(s_DumpRxCounters[12] & 0x3FFU));
	msDelay(1);
}

static void MacPrintCapture(const char *pStage)
{
	unsigned i;

	for (i = 0; i < sizeof(s_DumpRegisters) / sizeof(s_DumpRegisters[0]); i++)
	{
		SysLogPrintf(SysLogGet(), "%s [%08lx]=%08lx\r\n", pStage,
			(unsigned long)(MAC_BASE + s_DumpRegisters[i]), (unsigned long)s_DumpValues[i]);
		// At the bench's 1 Mbaud, one millisecond drains this complete line.
		// Pace the snapshot instead of overrunning the bounded log storage.
		msDelay(1);
	}
	for (i = 0; i < MAC_RX_COUNT; i++)
	{
		SysLogPrintf(SysLogGet(), "%s RX%u desc=%08lx ctl=%08lx next=%08lx guard=%08lx\r\n",
			pStage, i, (unsigned long)(uintptr_t)&s_Dma.RxDesc[i],
			(unsigned long)s_DumpDescriptors[i][0], (unsigned long)s_DumpDescriptors[i][1],
			(unsigned long)s_DumpDescriptors[i][2]);
		msDelay(1);
	}
	for (i = 0; i < sizeof(s_RamAddress) / sizeof(s_RamAddress[0]); i++)
	{
		SysLogPrintf(SysLogGet(), "%s SRAM [%08lx]=%08lx\r\n", pStage,
			(unsigned long)s_RamAddress[i], (unsigned long)s_DumpRamValues[i]);
		msDelay(1);
	}
	for (i = 0; i < sizeof(s_RadioAddress) / sizeof(s_RadioAddress[0]); i++)
	{
		SysLogPrintf(SysLogGet(), "%s RADIO [%08lx]=%08lx\r\n", pStage,
			(unsigned long)s_RadioAddress[i], (unsigned long)s_DumpRadioValues[i]);
		msDelay(1);
	}
	MacPrintRxCounters();
}

void WifiMacPacketDump(const char *pStage)
{
	if (s_bClocks)
	{
		MacCapture();
		MacPrintCapture(pStage);
	}
}

static void MacFail(const char *pReason)
{
	if (s_bFault)
	{
		return;
	}
	s_bFault = true;
	s_bActive = false;
	MacWrite(MAC_IRQ_ENABLE, 0);
	MacModify(MAC_RX_CONTROL, MAC_RX_ENABLE, 0);
	MacModify(MAC_CONTROL, 0, 0xF0);
	MacCapture();
	// Disable is not used as a DMA drain guarantee. Reset terminates DMA.
	Esp32C6WifiReset();
	MacCryptoErase();
	MacKeyWipe(s_KeyChange, sizeof(s_KeyChange));
	s_KeyPending = 0;
	s_bKeyClear = false;
	s_bTx = false;
	SysLogPrintf(SysLogGet(), "FAIL packet engine: %s\r\n", pReason);
	MacPrintCapture("FAULT");
	if (s_Cfg.Fault != nullptr)
	{
		s_Cfg.Fault(pReason);
	}
}

static MacDescriptor_t *MacRxLast(void)
{
	uint32_t address;

	address = MacRead(MAC_RX_LAST) & 0xFFFFFU;
	if (address == 0)
	{
		return nullptr;
	}
	address |= MacRead(MAC_ADDRESS_HIGH) & 0xFFF00000U;
	return (MacDescriptor_t *)(uintptr_t)address;
}

static bool MacRxRestart(MacDescriptor_t *pFirst, MacDescriptor_t *pLast)
{
	uint32_t rxEnable;
	uint32_t blockStops;
	uint32_t next;
	unsigned i;

	// The whole completed list has been detached and prepared. A plain
	// RX_BASE write with RX still active left NEXT zero on the C6 after
	// the deliberate eight-buffer hold. Bind while idle, as at startup.
	rxEnable = MacRead(MAC_RX_CONTROL) & MAC_RX_ENABLE;
	blockStops = MacRead(MAC_BLOCK_CONTROL) & MAC_BLOCK_STOP_MASK;
	MacModify(MAC_RX_CONTROL, MAC_RX_ENABLE, 0);
	if (!MacBlocksStop())
	{
		MacFail("MAC idle timeout during exhausted RX restart");
		return false;
	}
	MacFence();
	MacWrite(MAC_RX_BASE, (uint32_t)(uintptr_t)pFirst);
	MacFence();
	// Preserve pending TX queues and events. Do not reset or retune MAC/PHY.
	MacModify(MAC_BLOCK_CONTROL, MAC_BLOCK_STOP_MASK, blockStops);
	MacModify(MAC_RX_CONTROL, MAC_RX_ENABLE, rxEnable);
	for (i = 0; i < 10000; i++)
	{
		next = MacRead(MAC_RX_NEXT) & 0xFFFFFU;
		MacFence();
		// RX may already have consumed the entire returned list. Its tail
		// EOF was cleared by MacRxPrepare, so a new EOF also proves progress.
		if (next != 0 || (pLast->Control & MAC_DMA_EOF))
		{
			s_Stats.RxRestarts++;
			return true;
		}
		usDelay(1);
	}
	MacFail("RX list not accepted after exhausted RX restart");
	return false;
}

static bool MacRxRecycle(MacDescriptor_t *pFirst, MacDescriptor_t *pLast)
{
	MacDescriptor_t *p;
	MacDescriptor_t *next;
	MacDescriptor_t *hwLast;

	p = pFirst;
	while (p != nullptr)
	{
		next = (MacDescriptor_t *)(uintptr_t)p->Next;
		MacRxPrepare(p);
		s_Stats.RxRecycled++;
		p = next;
	}
	MacFence();
	if (s_pRxHead == nullptr)
	{
		s_pRxHead = pFirst;
		if (!MacRxRestart(pFirst, pLast))
		{
			return false;
		}
	}
	else
	{
		s_pRxTail->Next = (uint32_t)(uintptr_t)pFirst;
		MacFence();
		MacModify(MAC_RX_CONTROL, 0, MAC_RX_RELOAD);
		s_Stats.RxReloads++;
		if (!MacWait(MAC_RX_CONTROL, MAC_RX_RELOAD, 0))
		{
			MacFail("RX descriptor reload timeout");
			return false;
		}
		if (MacRead(MAC_RX_NEXT) == 0)
		{
			hwLast = MacRxLast();
			if (!MacDescriptorValid(hwLast))
			{
				MacFail("RX reload last pointer outside static descriptors");
				return false;
			}
			if (hwLast != pLast && hwLast->Next != 0)
			{
				MacWrite(MAC_RX_BASE, hwLast->Next);
			}
		}
	}
	s_pRxTail = pLast;
	return true;
}

static void MacRxProcess(void)
{
	MacDescriptor_t *last;
	MacDescriptor_t *p;
	MacDescriptor_t *next;
	MacDescriptor_t *complete;
	MacDescriptor_t *first;
	WifiMacRxView_t view;
	const uint8_t *data;
	unsigned count;
	unsigned index;
	size_t length;
	size_t used;
	bool oversize;
	bool exhausted;

	last = MacRxLast();
	if (last == nullptr)
	{
		return;
	}
	if (!MacDescriptorValid(last))
	{
		MacFail("RX last pointer outside static descriptors");
		return;
	}
	MacFence();
	if (last == s_pLastRx && !(last->Control & MAC_DMA_EOF))
	{
		return;
	}
	p = s_pRxHead;
	first = p;
	complete = nullptr;
	used = 0;
	oversize = false;
	exhausted = last == s_pRxTail && MacRead(MAC_RX_NEXT) == 0;
	if (exhausted)
	{
		s_Stats.RxExhaustions++;
	}
	for (count = 0; p != nullptr && count < MAC_RX_COUNT; count++)
	{
		if (!MacDescriptorValid(p))
		{
			MacFail("RX link outside static descriptors");
			return;
		}
		index = p - s_Dma.RxDesc;
		length = (p->Control >> 14) & MAC_DMA_SIZE_MASK;
		next = (MacDescriptor_t *)(uintptr_t)p->Next;
		if (p->Buffer != (uint32_t)(uintptr_t)s_Dma.RxMem[index] ||
			(p->Control & MAC_DMA_SIZE_MASK) != MAC_RX_BYTES ||
			length > MAC_RX_BYTES || (next != nullptr && !MacDescriptorValid(next)))
		{
			MacFail("RX descriptor bounds or buffer changed");
			return;
		}
		data = s_Frame;
		if (used == 0 && (p->Control & MAC_DMA_EOF))
		{
			// The frame is in this one buffer: read it there. The buffer is
			// not given back to the MAC before the receive handler returns.
			data = s_Dma.RxMem[index];
			used = length;
		}
		else
		{
			if (length > sizeof(s_Frame) - used)
			{
				oversize = true;
			}
			if (!oversize)
			{
				memcpy(s_Frame + used, s_Dma.RxMem[index], length);
				used += length;
			}
		}
		if (p->Control & MAC_DMA_EOF)
		{
			complete = p;
			s_Stats.RxFrames++;
			if (oversize)
			{
				s_Stats.RxOversize++;
			}
			else if (!WifiMacRxView(data, used, &view,
				MacRead(MAC_CRYPTO_CONTROL) == MAC_CRYPTO_CCMP))
			{
				s_Stats.RxBadHeader++;
			}
			else if (view.State != 0 || view.EndState != 0)
			{
				// A frame the MAC marks bad is normal on a busy channel: count it
				// and drop it.
				s_Stats.RxBadState++;
			}
			else if (s_Cfg.Rx != nullptr)
			{
				if (view.Length >= 2 && (view.pFrame[1] & 0x40U))
				{
					view.bCcmp = MacRxCcmp(&view);
				}
				s_Cfg.Rx(&view);
				if (s_KeyPending || s_bKeyClear)
				{
					return; // MacCryptoApply discards this old-key DMA list.
				}
			}
			used = 0;
			oversize = false;
		}
		if (p == last)
		{
			break;
		}
		p = next;
	}
	if (p != last)
	{
		MacFail("RX last not reachable in bounded descriptor list");
		return;
	}
	if (!MacGuards())
	{
		MacFail("DMA guard overwritten");
		return;
	}
	if (complete != nullptr)
	{
		s_pRxHead = (MacDescriptor_t *)(uintptr_t)complete->Next;
		complete->Next = 0;
		s_pLastRx = complete;
		(void)MacRxRecycle(first, complete);
	}
	else if (exhausted)
	{
		MacFail("RX list exhausted without a complete frame");
	}
}

static void MacQueue(void)
{
	if (!s_bQueued)
	{
		s_bQueued = true;
		if (!WifiEvtQue(0, nullptr, MacDispatch))
		{
			s_bQueued = false;
		}
	}
}

static bool MacTxExpire(void)
{
	uint32_t cca;
	bool pending;

	// Pinned lmacDisableTransmit: prevent a new medium-access grant while
	// withdrawing the expired queue. A queue already granted to the radio
	// has cleared valid bit30; retain its DMA until the normal completion.
	cca = MacRead(0xC5C);
	MacModify(0xC5C, 0xC0000000U, 0xC0000000U);
	usDelay(16);
	pending = (MacRead(MAC_TX_QUEUE) & 0x40000000U) != 0;
	MacModify(MAC_TX_QUEUE, 0x40000000U, 0);
	MacModify(0xC5C, 0xC0000000U, cca & 0xC0000000U);
	return pending;
}

// Transmit completion, in the MAC interrupt with the TX events cleared. The
// callback may submit the next frame from here.
static void MacTxComplete(void)
{
	uint32_t result;
	uint32_t errors;
	bool done;

	MacFence();
	errors = MacRead(MAC_TX_ERROR) & 0x00010001U;
	done = s_bTx && (MacRead(MAC_TX_DONE) & 1U);
	result = done ? MacRead(MAC_TX_RESULT) : 0;
	if (s_bTx && !done && errors)
	{
		if (errors & 1U)
		{
			result = WIFI_MAC_TX_COLLISION;
			done = true;
		}
		else if (MacTxExpire())
		{
			result = WIFI_MAC_TX_LIFETIME;
			done = true;
		}
	}
	// Clear status before invoking the transfer callback. It may submit the
	// next frame. Stale outcomes without an owned TX do not stop RX or keys.
	if (s_bTx && done)
	{
		MacModify(MAC_TX_QUEUE, 0xC0000000, 0);
		MacModify(MAC_TX_DONE_CLEAR, 0, 1);
	}
	if (errors)
	{
		MacWrite(MAC_TX_ERROR_CLEAR, errors);
	}
	if (!s_bTx || !done)
	{
		return;
	}
	s_bTx = false;
	if (s_bBlockAck && ((result >> 12) & 15U) == 0)
	{
		// C6 lmacEndFrameExchangeSequence reads it with
		// hal_mac_tx_get_blockack after a successful exchange
		s_BlockAckSsn = (uint16_t)((MacRead(MAC_TX_BA_SEQUENCE) >> 4) & 0xFFFU);
		s_BlockAckBitmap = MacRead(MAC_TX_BA_LOW) |
			((uint64_t)MacRead(MAC_TX_BA_HIGH) << 32);
		s_bBlockAckValid = true;
	}
	s_Stats.TxCompleted++;
	if ((result >> 12) & 15U)
	{
		s_Stats.TxFailed++;
	}
	if (result == WIFI_MAC_TX_LIFETIME || result == WIFI_MAC_TX_COLLISION)
	{
		s_TxNotice = result;
	}
	if (s_Cfg.Tx != nullptr)
	{
		s_Cfg.Tx(result, s_bAck);
	}
}

static void MacInterrupt(void)
{
	uint32_t events;

	events = MacRead(MAC_IRQ_EVENT) & MAC_IRQ_MASK;
	if (events & MAC_IRQ_TX_MASK)
	{
		// The transmitter goes on from here: completion and the next frame
		MacWrite(MAC_IRQ_CLEAR, events & MAC_IRQ_TX_MASK);
		s_Stats.TxIrqs = s_Stats.TxIrqs + 1;
		MacTxComplete();
	}
	if (events & MAC_IRQ_RX)
	{
		// RX is processed by the foreground: mask only its source until that
		// batch is done. The TX sources and all other IRQs remain enabled.
		// INT_ST is masked by INT_ENA, so the cause is kept for the dispatch.
		MacWrite(MAC_IRQ_ENABLE, MAC_IRQ_TX_MASK);
		s_PendingEvents = MAC_IRQ_RX;
		s_Stats.RxIrqs = s_Stats.RxIrqs + 1;
		s_bPending = true;
		MacQueue();
	}
}

static void MacDispatch(uint32_t, void *)
{
	s_bQueued = false;
	WifiMacPacketProcess();
}

void WifiMacPacketProcess(void)
{
	uint32_t events;

	if (s_bProcessing || !s_bActive || s_bHoldRx)
	{
		return;
	}
	s_bProcessing = true;
	if (!s_bPending)
	{
		MacCryptoApply();
		s_bProcessing = false;
		return;
	}
	events = s_PendingEvents;
	MacWrite(MAC_IRQ_CLEAR, events & MAC_IRQ_RX);
	s_PendingEvents = 0;
	s_bPending = false;
	MacFence();
	if ((events & MAC_IRQ_RX) && !s_KeyPending && !s_bKeyClear)
	{
		MacRxProcess();
	}
	MacCryptoApply();
	if (s_bActive)
	{
		// Rearm in the status hook after this bounded batch. Even saturated
		// RX must let the bench check channel and TX completion deadlines.
		s_bRearm = true;
	}
	s_bProcessing = false;
}

// Modem SRAM window of System Core (system_esp32_pcr.c)
#define MAC_SRAM_START       MAC_V2_V3(0x40810000U, 0x40808000U)
#define MAC_SRAM_END         MAC_V2_V3(0x40880000U, MAC_V3(0x40850000U, 0x40860000U))

static bool MacStorageValid(const void *pMemory, size_t Size)
{
	uintptr_t address;

	address = (uintptr_t)pMemory;
	return !(address & 3U) && address >= MAC_SRAM_START &&
		address < MAC_SRAM_END && Size <= MAC_SRAM_END - address;
}

bool WifiMacPacketInit(const WifiMacPacketCfg_t *pCfg)
{
	unsigned i;
	int status;
	uint32_t lpClock;
	uint32_t lpMap;

	if (pCfg == nullptr || s_bClocks)
	{
		return false;
	}
	s_bFault = false;
	s_bHoldRx = false;
	s_bBuffers = false;
	s_bRearm = false;
	s_bProtect = false;
	s_Stats = {};
	s_Cfg = *pCfg;
	s_Cpu = SystemCoreClockGet();
	s_Mie = MacMie();
	// The bench enables UART IRQs first; preserve that running CPU state.
	if (s_Mie == 0 || s_Cpu == 0)
	{
		SysLogPrintf(SysLogGet(), "FAIL packet engine requires enabled interrupts\r\n");
		return false;
	}
	if (!MacStorageValid(&s_Dma, sizeof(s_Dma)))
	{
		SysLogPrintf(SysLogGet(), "FAIL descriptors must reside in " MAC_CHIP " internal SRAM\r\n");
		return false;
	}
	for (i = 0; i < sizeof(s_ClockAddress) / sizeof(s_ClockAddress[0]); i++)
	{
		s_ClockBefore[i] = *(volatile uint32_t *)s_ClockAddress[i];
	}
	for (i = 0; i < sizeof(s_RamAddress) / sizeof(s_RamAddress[0]); i++)
	{
		s_RamBefore[i] = *(volatile uint32_t *)s_RamAddress[i];
	}
	// Guards are valid even if PHY initialization fails before RX is bound.
	for (i = 0; i < MAC_RX_COUNT; i++)
	{
		*(uint32_t *)(s_Dma.RxMem[i] + MAC_RX_BYTES) = MAC_GUARD;
	}
	*(uint32_t *)(s_Dma.TxMem + MAC_TX_BYTES) = MAC_GUARD;
	if (!SystemHighFreqClockEnable())
	{
		return false;
	}
	if (!MAC_XTAL_OK(rtc_clk_xtal_freq_get()))
	{
		SystemHighFreqClockDisable();
		return false;
	}
	Esp32C6WifiClockEnable();
	s_bClocks = true;
	Esp32C6WifiReset();
	lpClock = *(volatile uint32_t *)0x600AF018U;
	lpMap = *(volatile uint32_t *)0x600AF020U;
	if (!(lpClock & 1U) || !(lpMap & (1U << 18)))
	{
		MacFail("Wi-Fi power clock disabled");
		return false;
	}
	// Leave the MAC/RX stop controls at their reset values for calibration.
	// The ready request also requires them clear. No DMA list is bound yet.
	MacWrite(MAC_IRQ_ENABLE, 0);
	if (!Esp32C6ModemRamEnable((uintptr_t)&s_Dma, sizeof(s_Dma)))
	{
		MacFail("modem SRAM access request failed");
		return false;
	}
	s_bRam = true;
	Esp32C6WifiPhyClockEnable();
	Esp32PhyEnable();
	s_bPhy = true;
	msDelay(5);
	status = Esp32PhyCalibrate();
	Esp32C6WifiPhyCalibrationEnd();
	if (status != 0)
	{
		SysLogPrintf(SysLogGet(), "FAIL PHY calibration status=%d\r\n", status);
		return false;
	}
	// The C6 MAC owns CPU1; UART0 uses CPU2. The router checks ownership.
	if (!Esp32EnableSourceIrq(MAC_IRQ_SOURCE, MAC_IRQ_CPU, 1, MacInterrupt))
	{
		SysLogPrintf(SysLogGet(), "FAIL MAC interrupt route\r\n");
		return false;
	}
	s_bIrq = true;
	return true;
}

bool WifiMacPacketChannel(uint8_t Channel)
{
	uint32_t blocksAfter;

	if (!s_bClocks || !s_bPhy || s_bFault || s_bTx || Channel < 1 || Channel > 11)
	{
		return false;
	}
	s_Channel = Channel;
	s_bActive = false;
	MacWrite(MAC_IRQ_ENABLE, 0);
	if (s_bBuffers)
	{
		MacWrite(0xC44, 0);
		MacWrite(0xC30, 0);
		MacModify(MAC_RX_CONTROL, MAC_RX_ENABLE, 0);
		MacModify(MAC_CONTROL, 0, 0xF0);
		// Reset terminates old DMA before replacing descriptors. The first
		// channel has no old list and keeps the calibrated startup state.
		Esp32C6WifiReset();
		if (!MacGuards())
		{
			MacFail("DMA guard overwritten before channel change");
			return false;
		}
	}
	MacWrite(MAC_IRQ_ENABLE, 0);
	// wifi_hw_start selects the channel through chm_init before hal_init
	// requests ready. Channel tuning disables AGC and forces TX/RX off;
	// finish that PHY operation before establishing MAC-ready for this run.
	phy_wifi_enable_set(1);
#if defined(MAC_VERSION_3)
	phy_chip_set_chan(Channel, 0);
#else
	chip_v7_set_chan(Channel, 0);
#endif
	// hal_init requests ready with the reset MAC/RX controls. Applying the
	// MAC stop bits here, before the handshake, failed on the C6 board.
	MacModify(MAC_READY, 0, 2);
	if (!MacWait(MAC_READY, 1, 1))
	{
		MacFail("MAC ready timeout");
		return false;
	}
	// A ready MAC can already be receiving when RX is disabled. Disabling
	// RX alone does not wait for that frame to finish. The failed channels
	// reported +CA8 bit14 active and no attached RX list. Use the pinned
	// hal_mac_deinit block-stop/idle handshake before programming RX_BASE.
	// This follows ready; it does not assert the whole-MAC +C00 halt bits.
	MacModify(MAC_RX_CONTROL, MAC_RX_ENABLE, 0);
	if (!MacBlocksStop())
	{
		MacFail("MAC blocks did not become idle before RX setup");
		return false;
	}
	MacPacketInit();
	MacBuffersInit();
	// hal_mac_init clears the RX stop bit and all non-retained TX block
	// stop bits. This awake test retains no sleeping TX blocks.
	MacModify(MAC_BLOCK_CONTROL, MAC_BLOCK_STOP_MASK, 0);
	MacFence();
	blocksAfter = MacRead(MAC_BLOCK_CONTROL);
	if (blocksAfter & MAC_BLOCK_STOP_MASK)
	{
		MacFail("MAC RX/TX blocks remain stopped");
		return false;
	}
	s_PendingEvents = 0;
	s_bPending = false;
	s_bHoldRx = false;
	s_bRearm = false;
	MacWrite(MAC_IRQ_CLEAR, 0xFFFFFFFF);
	MacWrite(MAC_TX_ERROR_CLEAR, 0x00010001);
	MacModify(MAC_TX_DONE_CLEAR, 0, 1);
	s_bActive = true;
	MacFence();
	MacModify(MAC_RX_CONTROL, 0, MAC_RX_ENABLE);
	MacWrite(MAC_IRQ_ENABLE, MAC_IRQ_MASK);
	return true;
}

// Frame the MAC encrypts with the pairwise key: CCMP header of key ID 0 in
// place, to the BSSID of the station
static bool MacCcmpFrame(const uint8_t *pFrame, size_t Length)
{
	// QoS data has the two-byte QoS control field before the CCMP header
	size_t header = (pFrame[0] & 0x8CU) == 0x88U ? 26U : 24U;

	return WifiMacPacketKeysReady() && (pFrame[1] & 0x40U) && Length >= header + 8 &&
		!pFrame[header + 2] && pFrame[header + 3] == 0x20 &&
		MacRead(MAC_CRYPTO_CONTROL) == MAC_CRYPTO_CCMP &&
		(MacRead(MAC_KEY_VALID) & (1U << MAC_KEY_PAIRWISE)) &&
		MacWord(pFrame + 4) == MacRead(0x000) &&
		((uint32_t)pFrame[8] | ((uint32_t)pFrame[9] << 8)) == (MacRead(0x004) & 0xFFFFU);
}

// A frame sent in place: in the transmit memory, on a 4-byte boundary, with
// WIFI_MAC_TX_HEAD bytes before it and WIFI_MAC_TX_TAIL after it
static bool MacTxInPlace(const uint8_t *pFrame, size_t Length)
{
	uintptr_t start = (uintptr_t)s_Dma.TxQueue;
	uintptr_t address = (uintptr_t)pFrame;

	return !(address & 3U) && address >= start + WIFI_MAC_TX_HEAD &&
		Length <= sizeof(s_Dma.TxQueue) &&
		address + Length + WIFI_MAC_TX_TAIL <= start + sizeof(s_Dma.TxQueue);
}

// Points Desc at a frame after its eight-byte DMA header at pBuffer. The frame
// is copied there unless it is already in place at pBuffer + 8. Header word 0
// has the length on the air in bits 13:0 and, as C6 ppProcTxSecFrame, the low
// byte of the sequence number in bits 23:16; word 1 has the number of empty
// delimiters after the MPDU in bytes 0 and 1. The hardware fills the MIC
// (CCMP only) and FCS reserved after the frame, cleared here with the padding
// to four bytes; the DMA header is not sent. Returns the memory taken.
static size_t MacTxPrepare(MacDescriptor_t *pDesc, uint8_t *pBuffer, const uint8_t *pFrame,
	size_t Length, size_t WireLength, uint32_t Header0, uint32_t Empty)
{
	size_t dmaLen = WireLength + 8;
	size_t size = (dmaLen + 3) & ~(size_t)3;

	*(uint32_t *)pBuffer = (uint32_t)WireLength | Header0;
	*(uint32_t *)(pBuffer + 4) = Empty | (Empty << 8);
	if (pFrame != pBuffer + 8)
	{
		memcpy(pBuffer + 8, pFrame, Length);
	}
	memset(pBuffer + 8 + Length, 0, size - 8 - Length);
	pDesc->Control = MAC_DMA_OWNER | ((uint32_t)dmaLen << 14) | (uint32_t)size;
	pDesc->Buffer = (uint32_t)(uintptr_t)pBuffer;
	pDesc->Next = 0;

	return size;
}

// Queue 0 setup of C6 hal_mac_tx_set_ppdu for one PPDU from TxDesc[0], then
// its start. Length: the frame or A-MPDU on the air. Count: MPDUs of an
// A-MPDU, zero for a frame outside one. Response, as C6 mac_tx_set_plcp0 in
// bits 26:24 of the queue word: 0 none, 1 ACK, 2 block ack. Key: key selector
// of the PLCP word, bits 24:17.
static void MacTxStart(WIFI_MAC_RATE Rate, uint32_t Key, size_t Length, unsigned Count,
	unsigned Spacing, uint32_t Response, uint32_t Duration, unsigned Backoff, unsigned Aifsn)
{
	uint32_t plcp;
	uint32_t ppdu;
	uint32_t mcs;
	WIFI_MAC_RATE response;
	unsigned power;
	bool bHt = WifiMacRateHt(Rate);
	bool bSgi = WifiMacRateShortGi(Rate);
	bool bRts = s_bProtect && (unsigned)Rate > (unsigned)WIFI_MAC_RATE_11M_SHORT;

	mcs = bHt ? (uint32_t)Rate - (bSgi ? WIFI_MAC_RATE_MCS0_SGI : WIFI_MAC_RATE_MCS0) : 0;
	// C6 mac_tx_set_plcp1: rate code in bits 16:12, format in bits 26:25,
	// 0 legacy with the length in bits 11:0, 1 HT with the length in HT-SIG.
	// The vendor writes the code AND 31 there: MCS 6 and 7 with the short
	// guard interval (0x20, 0x21) read 0 and 1.
	plcp = bHt ? (1U << 25) | (((uint32_t)Rate & 31U) << 12) :
		(uint32_t)Length | ((uint32_t)Rate << 12);
	plcp |= Key << 17;
	// The vendor writes the response rate of the frame to the RTS rate field
	// (mac_tx_get_rts_rate); a protected frame takes the protection rate
	response = bRts ? (WIFI_MAC_RATE)s_ProtectRate : WifiMacResponseRate(Rate);
	// C6 hal_mac_tx_set_ppdu: power of the rate (both bytes for HT), then
	// both bytes of the response (RTS) rate. A short guard interval code
	// takes the entry of its long guard interval code, 10 below.
	power = bSgi ? (unsigned)Rate - (WIFI_MAC_RATE_MCS0_SGI - WIFI_MAC_RATE_MCS0) : (unsigned)Rate;
	ppdu = (uint32_t)(int32_t)s_Power[power][0] |
		((uint32_t)(int32_t)s_Power[response][0] << 16) |
		((uint32_t)(int32_t)s_Power[response][1] << 24);
	if (bHt)
	{
		ppdu |= (uint32_t)(int32_t)s_Power[power][1] << 8;
	}
	MacWrite(MAC_TX_ERROR_CLEAR, 0x00010001);
	MacModify(MAC_TX_DONE_CLEAR, 0, 1);
	// Bit 31 SW_RTS: an RTS first, as C6 hal_he_set_tx_protection and
	// mac_tx_set_txop_q for txinfo bit 8; bit 30 SW_CTS (CTS to self) is not
	// used. For HT, C6 mac_tx_set_htsig also writes the smallest A-MPDU
	// subframe of the receiver to bits 9:0, 19:10 and 29:20; zero for one
	// frame.
	MacModify(0xD60, bHt ? 0xBFFFFFFFU : 0x80000000U,
		(bRts ? 0x80000000U : 0U) | (Count ? Spacing | (Spacing << 10) | (Spacing << 20) : 0U));
	MacModify(0xD64, 0xC, 0);
	// Queue0, as C6 hal_mac_tx_config_edca and hal_mac_tx_config_timeout:
	// PTI 1 in bits 31:28, AIFSN in bits 27:24 (lmacSetAcParam keeps the
	// WMM value), backoff slots in bits 21:12, lifetime 100 TU in bits 11:0.
	MacWrite(0xD68, 0x10000064 | ((uint32_t)Aifsn << 24) | ((uint32_t)Backoff << 12));
	MacWrite(MAC_TX_PLCP, plcp);
	MacWrite(MAC_TX_PRIORITY, 0x00011110);    // Single-radio transmit priorities.
	MacWrite(MAC_TX_POWER, ppdu);
	if (bHt)
	{
		// C6 mac_tx_set_htsig: HT-SIG MCS in bits 6:0, 20 MHz (bit 7
		// clear), length in bits 23:8, smoothing, not sounding and reserved
		// bits 26:24 set, aggregation in bit 27, no STBC or LDPC, short
		// guard interval in bit 31.
		MacWrite(MAC_TX_HTSIG, mcs | ((uint32_t)Length << 8) | 0x07000000U | (Count ? 1U << 27 : 0U) |
			(bSgi ? 1U << 31 : 0U));
		// Bits 20:0: the MPDUs of an A-MPDU in bits 6:0, 13:7 and 20:14, as
		// C6 ppCalTxAMPDULength counts them; zero for one frame
		MacModify(MAC_TX_AMPDU, 0x1FFFFF, Count | (Count << 7) | (Count << 14));
	}
	// C6 mac_tx_set_len. +14B8, HT only (0 for legacy): MCS in bits 31:28,
	// 1 in bits 23:22, length in bits 15:0. +14BC: 1 in bits 23:22, RTS rate
	// in bits 13:6. For HT the vendor takes bits 23:22 from its A-MPDU
	// state: 1 once it has set up an A-MPDU on the queue, 0 before.
	MacWrite(MAC_TX_LENGTH, bHt ? (mcs << 28) | 0x00400000U | (uint32_t)Length : 0);
	MacWrite(MAC_TX_RTS, 0x00400004 | ((uint32_t)response << 6));
	MacWrite(MAC_TX_DURATION, Duration | (Duration << 16));
	// C6 mac_tx_set_plcp0 sets bits 22:21; for a legacy frame,
	// mac_tx_set_txop_q clears bit 22 again.
	MacWrite(MAC_TX_QUEUE, ((uint32_t)(uintptr_t)&s_Dma.TxDesc[0] & 0xFFFFFU) |
		(bHt ? 0x00600000U : 0x00200000U) | (Response << 24));
	s_bAck = Response != 0;
	s_bBlockAck = Response == 2;
	s_bBlockAckValid = false;
	s_bTx = true;
	s_TxStart = WifiMacPacketCycles();
	s_Stats.TxSubmitted++;
	MacFence();
	MacModify(MAC_TX_QUEUE, 0, 0xC0000000);
}

bool WifiMacPacketTx(uint8_t *pFrame, size_t Length, bool bAckRequested, bool bCcmp,
	WIFI_MAC_RATE Rate, unsigned Backoff, unsigned Aifsn)
{
	size_t wireLen;
	size_t size;
	uint32_t key = 0;
	uint32_t duration;
	bool bar;
	bool inPlace;

	if (!s_bActive || s_bFault || s_bTx || pFrame == nullptr || Length < 20 ||
		Length > MAC_TX_BYTES - (bCcmp ? 20U : 12U) ||
		bAckRequested == ((pFrame[4] & 1U) != 0) || !WifiMacRateValid(Rate) ||
		Backoff > 1023 || Aifsn < 1 || Aifsn > 15)
	{
		return false;
	}
	// Block ack request: control frame of 20 bytes, answered with a block ack
	bar = pFrame[0] == 0x84;
	if ((bar ? Length != 20 || bCcmp || !bAckRequested : Length < 24) ||
		(bCcmp && (!bAckRequested || !MacCcmpFrame(pFrame, Length))))
	{
		return false;
	}
	wireLen = Length + (bCcmp ? 12U : 4U);
	if (bCcmp)
	{
		// C6 dbg_read_key_entry: PLCP bits24:23 select the interface and
		// bits22:17 the key-table slot. Use interface0 / pairwise slot4.
		key = MAC_KEY_PAIRWISE;
	}
	else if (pFrame[1] & 0x40U)
	{
		// The caller already applied CCMP. The pinned C6 software-CCMP
		// path selects key byte 0xC0 (interface 3) in PLCP bits24:17.
		// Interface 0 selects the MAC key path instead of this raw frame.
		key = 0xC0U;
	}
	inPlace = MacTxInPlace(pFrame, Length);
	size = MacTxPrepare(&s_Dma.TxDesc[0], inPlace ? pFrame - WIFI_MAC_TX_HEAD : s_Dma.TxMem,
		pFrame, Length, wireLen, 0, 0);
	s_Dma.TxDesc[0].Control = MAC_DMA_OWNER | MAC_DMA_EOF |
		((uint32_t)(wireLen + 8) << 14) | (inPlace ? (uint32_t)size : MAC_TX_BYTES);
	duration = (uint32_t)pFrame[2] | ((uint32_t)pFrame[3] << 8);
	MacTxStart(Rate, key, wireLen, 0, 0, bar ? 2 : bAckRequested ? 1 : 0, duration, Backoff, Aifsn);

	return true;
}

bool WifiMacPacketTxAmpdu(const WifiMacMpdu_t *pMpdu, unsigned Count, bool bCcmp, WIFI_MAC_RATE Rate,
	unsigned Backoff, unsigned Aifsn, unsigned Spacing)
{
	uint8_t *frame;
	size_t length;
	size_t wire;
	uint32_t duration;
	unsigned i;

	if (!s_bActive || s_bFault || s_bTx || pMpdu == nullptr || Count < 2 ||
		Count > WIFI_MAC_AMPDU_COUNT || !WifiMacRateHt(Rate) || Backoff > 1023 ||
		Aifsn < 1 || Aifsn > 15 || Spacing > 1023 || (Spacing & 3))
	{
		return false;
	}
	for (i = 0; i < Count; i++)
	{
		frame = pMpdu[i].pFrame;
		length = pMpdu[i].Length;
		// QoS data in the transmit memory to one receiver, one TID, normal
		// ack policy (bits 6:5 of the QoS control), with or without CCMP by
		// the MAC
		if (frame == nullptr || length < 26 || length > MAC_TX_BYTES - 20 ||
			!MacTxInPlace(frame, length) || frame[0] != 0x88 ||
			(frame[4] & 1U) || memcmp(frame + 4, pMpdu[0].pFrame + 4, 6) ||
			(frame[24] & 0x6FU) != (pMpdu[0].pFrame[24] & 0x0FU) ||
			(bCcmp ? !MacCcmpFrame(frame, length) : (frame[1] & 0x40U) != 0))
		{
			return false;
		}
	}
	// No longer than the vendor sends at the rate, about 4 ms. Eight MPDUs
	// of MAC_TX_BYTES stay within the 16 bits of the HT-SIG length.
	length = WifiMacAmpduLength(pMpdu, Count, bCcmp, Spacing);
	if (length > WifiMacAmpduLimit(Rate))
	{
		return false;
	}
	// One DMA list: the descriptor of each MPDU leads to the next one, and
	// only the last has EOF, as C6 ppCalTxAMPDULength and ppAssembleAMPDU
	// chain them. Each MPDU is read in place.
	for (i = 0; i < Count; i++)
	{
		frame = pMpdu[i].pFrame;
		wire = pMpdu[i].Length + (bCcmp ? 12U : 4U);
		MacTxPrepare(&s_Dma.TxDesc[i], frame - WIFI_MAC_TX_HEAD, frame, pMpdu[i].Length, wire,
			((uint32_t)((frame[22] >> 4) | (frame[23] << 4)) << 16) & 0xFF0000U,
			i + 1 < Count ? WifiMacAmpduEmpty(wire, Spacing) : 0);
		if (i)
		{
			s_Dma.TxDesc[i - 1].Next = (uint32_t)(uintptr_t)&s_Dma.TxDesc[i];
		}
	}
	s_Dma.TxDesc[Count - 1].Control |= MAC_DMA_EOF;
	duration = (uint32_t)pMpdu[0].pFrame[2] | ((uint32_t)pMpdu[0].pFrame[3] << 8);
	MacTxStart(Rate, bCcmp ? MAC_KEY_PAIRWISE : 0, length, Count, Spacing, 2, duration, Backoff, Aifsn);

	return true;
}

uint8_t *WifiMacPacketTxMemory(size_t *pSize)
{
	if (pSize != nullptr)
	{
		*pSize = sizeof(s_Dma.TxQueue);
	}
	return s_Dma.TxQueue;
}

bool WifiMacPacketProtection(bool bOn, WIFI_MAC_RATE Rate)
{
	bool valid = WifiMacRateValid(Rate) && (unsigned)Rate <= (unsigned)WIFI_MAC_RATE_11M_SHORT;

	// Read by the transmit start, also in the MAC interrupt: the rate first
	s_ProtectRate = valid ? (uint8_t)Rate : (uint8_t)WIFI_MAC_RATE_1M;
	s_bProtect = bOn && valid;

	return valid;
}

bool WifiMacPacketBlockAck(uint16_t *pSsn, uint64_t *pBitmap)
{
	if (!s_bBlockAckValid || s_bTx || pSsn == nullptr || pBitmap == nullptr)
	{
		return false;
	}
	*pSsn = s_BlockAckSsn;
	*pBitmap = s_BlockAckBitmap;

	return true;
}

void WifiMacPacketCheckStatus(void)
{
	uint32_t start;

	if (!s_bActive)
	{
		return;
	}
	if (s_bPending && !s_bQueued && !s_bHoldRx)
	{
		s_Stats.QueueRetries++;
		MacQueue();
	}
	// The MAC interrupt may complete the frame and start the next one at any
	// point here. The start is read before the clock: it can only be an
	// earlier start, never one after the clock reading, which would count
	// as a full turn of the counter.
	start = s_TxStart;
	if (s_bTx && (uint32_t)(WifiMacPacketCycles() - start) >=
		(s_Cpu / 1000U) * MAC_TX_TIMEOUT_MS)
	{
		MacFail("TX completion deadline expired");
		return;
	}
	if (s_TxNotice)
	{
		if (s_Stats.TxFailed <= 8)
		{
			SysLogPrintf(SysLogGet(), "Wi-Fi TX %s; frame failed, MAC remains active\r\n",
				s_TxNotice == WIFI_MAC_TX_LIFETIME ? "lifetime expired" : "collision");
		}
		s_TxNotice = 0;
	}
	if (s_bRearm)
	{
		s_bRearm = false;
		MacFence();
		MacWrite(MAC_IRQ_ENABLE, MAC_IRQ_MASK);
	}
}

void WifiMacPacketHoldRx(bool bHold)
{
	s_bHoldRx = bHold;
}

const WifiMacPacketStats_t *WifiMacPacketStats(void)
{
	return &s_Stats;
}

static bool MacPoisonRetained(const void *pMemory, size_t Size)
{
	const volatile uint8_t *p;
	size_t i;

	p = (const volatile uint8_t *)pMemory;
	for (i = 0; i < Size; i++)
	{
		if (p[i] != 0xA5)
		{
			return false;
		}
	}
	return true;
}

bool WifiMacPacketPowerOff(void)
{
	bool guards;
	bool quiet;
	bool clocks;
	bool cpu;
	bool mie;
	bool ram;
	unsigned i;
	uint32_t value;

	if (!s_bClocks)
	{
		return false;
	}
	s_bActive = false;
	MacWrite(MAC_IRQ_ENABLE, 0);
	MacModify(MAC_RX_CONTROL, MAC_RX_ENABLE, 0);
	MacModify(MAC_CONTROL, 0, 0xF0);
	MacModify(MAC_TX_QUEUE, 0xC0000000, 0);
	if (s_bIrq)
	{
		Esp32DisableSourceIrq(MAC_IRQ_SOURCE, MAC_IRQ_CPU);
		s_bIrq = false;
	}
	Esp32C6WifiReset();
	MacFence();
	MacCryptoErase();
	MacKeyWipe(s_KeyChange, sizeof(s_KeyChange));
	s_KeyPending = 0;
	s_bKeyClear = false;
	guards = MacGuards();
	// After reset, poison the complete fixed DMA storage and observe a
	// quiet interval before releasing clocks. No live descriptor is reused.
	memset(s_Dma.RxMem, 0xA5, sizeof(s_Dma.RxMem));
	memset(s_Dma.TxMem, 0xA5, sizeof(s_Dma.TxMem));
	memset(s_Dma.RxDesc, 0xA5, sizeof(s_Dma.RxDesc));
	memset(s_Dma.TxDesc, 0xA5, sizeof(s_Dma.TxDesc));
	MacFence();
	msDelay(10);
	quiet = MacPoisonRetained(s_Dma.RxMem, sizeof(s_Dma.RxMem)) &&
		MacPoisonRetained(s_Dma.TxMem, sizeof(s_Dma.TxMem)) &&
		MacPoisonRetained(s_Dma.RxDesc, sizeof(s_Dma.RxDesc)) &&
		MacPoisonRetained(s_Dma.TxDesc, sizeof(s_Dma.TxDesc));
	// Revoke the modem's SRAM request only after reset and the quiet check.
	if (s_bRam)
	{
		Esp32C6ModemRamDisable();
		s_bRam = false;
	}
	ram = true;
	for (i = 0; i < sizeof(s_RamAddress) / sizeof(s_RamAddress[0]); i++)
	{
		value = *(volatile uint32_t *)s_RamAddress[i];
		if (value != s_RamBefore[i])
		{
			ram = false;
		}
	}
	if (s_bPhy)
	{
		phy_wifi_enable_set(0);
		Esp32PhyDisable();
		Esp32C6WifiPhyClockDisable();
		s_bPhy = false;
	}
	Esp32C6WifiClockDisable();
	SystemHighFreqClockDisable();
	s_bClocks = false;
	s_bTx = false;
	s_PendingEvents = 0;
	s_bPending = false;
	clocks = true;
	for (i = 0; i < sizeof(s_ClockAddress) / sizeof(s_ClockAddress[0]); i++)
	{
		value = *(volatile uint32_t *)s_ClockAddress[i];
		if (value != s_ClockBefore[i])
		{
			clocks = false;
		}
	}
	cpu = s_Cpu == SystemCoreClockGet();
	mie = s_Mie == MacMie();
	if (!(guards && quiet && clocks && cpu && mie && ram))
	{
		SysLogPrintf(SysLogGet(), "FAIL packet engine release: guards=%u quiet=%u clocks=%u CPU=%u interrupts=%u SRAM=%u\r\n",
			guards, quiet, clocks, cpu, mie, ram);
	}
	return guards && quiet && clocks && cpu && mie && ram;
}

// Station policy follows the pinned hal_mac_set_bssid / hal_mac_rx_set_policy
// and hal_sniffer_disable sequences. Hardware performs immediate ACKs; frame
// authentication and replay checks remain with the foreground station owner.
bool WifiMacPacketStation(const uint8_t *pBssid)
{
	uint32_t low;
	uint32_t high;

	if (!s_bActive || s_bTx || s_bProcessing)
	{
		return false;
	}
	if (!pBssid)
	{
		MacModify(0x004, 0x80000000U, 0);
		MacModify(0x0E4, 0x38F, 0x20000);
		return true;
	}
	low = (uint32_t)pBssid[0] | ((uint32_t)pBssid[1] << 8) |
		((uint32_t)pBssid[2] << 16) | ((uint32_t)pBssid[3] << 24);
	high = (uint32_t)pBssid[4] | ((uint32_t)pBssid[5] << 8);
	MacModify(0x004, 0x80000000U, 0);
	MacWrite(0x000, low);
	MacModify(0x004, 0x4000FFFFU, high | 0x80000000U);
	MacModify(0x0D8, 0x410, 2);
	MacModify(0x060, 0, 0x10000);
	MacModify(0x0E4, 0x20000, 0x38F);
	return true;
}

bool WifiMacPacketBusy(void)
{
	return s_bTx;
}

// C6 hal_agreement_add_rx_ba on interface 0 with the 64 frame window the
// vendor gives every agreement
bool WifiMacPacketBlockAckStart(unsigned Index, const uint8_t *pPeer, unsigned Tid, uint16_t Ssn)
{
	unsigned entry;

	if (!s_bActive || s_bFault || Index >= MAC_BA_COUNT || pPeer == nullptr || Tid > 15)
	{
		return false;
	}
	entry = Index * MAC_BA_STRIDE;
	MacWrite(MAC_BA_PEER_LOW - entry, MacWord(pPeer));
	MacWrite(MAC_BA_PEER_HIGH - entry, (uint32_t)pPeer[4] | ((uint32_t)pPeer[5] << 8) |
		(MAC_BA_WINDOW << 18));
	MacModify(MAC_BA_SSN - entry, 0xFFF, Ssn & 0xFFFU);
	MacModify(MAC_BA_CONFIG - entry, 0x80000000U, 0);
	MacWrite(MAC_BA_CLEAR0 - entry, 0);
	MacWrite(MAC_BA_CLEAR1 - entry, 0);
	MacModify(MAC_BA_USED, 0, 1U << Index);
	MacWrite(MAC_BA_CONFIG - entry, ((uint32_t)Tid << 12) | MAC_BA_ENABLE);
	MacFence();
	return true;
}

// C6 hal_agreement_del_rx_ba
void WifiMacPacketBlockAckEnd(unsigned Index)
{
	unsigned entry;

	if (!s_bActive || s_bFault || Index >= MAC_BA_COUNT)
	{
		return;
	}
	entry = Index * MAC_BA_STRIDE;
	MacModify(MAC_BA_CONFIG - entry, 0x80000000U, 0);
	MacWrite(MAC_BA_CLEAR0 - entry, 0);
	MacWrite(MAC_BA_CLEAR1 - entry, 0);
	MacModify(MAC_BA_CONFIG - entry, 0, 0x80000000U);
	MacWrite(MAC_BA_CONFIG - entry, 0);
	MacFence();
}

bool WifiMacPacketOwned(void)
{
	return s_bClocks;
}
