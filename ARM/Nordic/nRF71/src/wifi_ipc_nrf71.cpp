/**-------------------------------------------------------------------------
@file	wifi_ipc_nrf71.cpp

@brief	nRF7120 Wi-Fi power, clock and shared memory interface.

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
#include <string.h>
#include "nrf.h"
#include "lib/nrfx_coredep.h"
#include "radio_nrf71.h"
#include "crypto/crypto.h"
#include "net/wifi.h"
#include "wifi_ipc_nrf71.h"

// Wi-Fi system registers used by the nRF7120 ROM power sequence.
#define WIFI_SYSTEM_OFF_TOKEN		0x280002FCUL
#define WIFI_AUTOCG_SET				0x4809B014UL
#define WIFI_AUTOCG_CLR				0x4809B018UL
#define WIFI_RF_CLOCK_SET			0x4809B024UL
#define WIFI_RF_CLOCK_CLR			0x4809B028UL
#define WIFI_UPSCALE_REQ			0x4809B038UL
#define WIFI_RAM_SET				0x4809B044UL
#define WIFI_RAM_CLR				0x4809B048UL
#define WIFI_RESET_STATUS			0x4809B1A0UL
#define WIFI_RESET_ASSERT			0x4809B1C0UL
#define WIFI_RESET_DEASSERT			0x4809B1E0UL
#define WIFI_MEMCONF				((NRF_MEMCONF_Type *)0x400F0000UL)
#define WIFI_PLL_REQUEST			(NRF_OSCILLATORS_NS_BASE + 0x834UL)
#define WIFI_OSC_INDEX				((NRF_OSCILLATORS_S_BASE - NRF_SPU30_S_BASE) >> 12)
#define WIFI_LMAC_ROM				0x28080000UL
#define WIFI_UMAC_ROM				0x28180000UL
#define WIFI_LMAC_ENTRY				0x28080172UL
#define WIFI_UMAC_ENTRY				0x2818011CUL
#define WIFI_SHARED_BASE			0x200C0000UL
#define WIFI_SHARED_END				0x200D0000UL
#define WIFI_MBOX_DATA_SIZE			(WIFI_MBOX_SIZE - 8U)

// The cores exchange descriptors through ICMsg. For host commands the
// firmware acknowledges consumption by writing Addr to the word at Ack.
typedef struct {
	uint32_t Addr;
	uint32_t Size;
	uint32_t Ack;
	uint32_t Tail;
	uint32_t Base;
	uint32_t Length;
	uint32_t Padded;
} WifiIpcDesc_t;

typedef struct {
	uint32_t Osc;
	uint32_t Cc[2];
	uint32_t Int[2];
	uint32_t Counter;
} WifiAccess_t;

static_assert(sizeof(WifiIpcDesc_t) == 28);
static_assert(sizeof(WifiMailbox_t) == WIFI_MBOX_SIZE);
static_assert(sizeof(WifiShared_t) <= WIFI_SHARED_END - WIFI_SHARED_BASE);

WifiShared_t g_nRF71WifiMem __attribute__((section(".wifi"), aligned(4)));

static const uint8_t s_Bind[] = {
	0x45, 0x6d, 0x31, 0x6c, 0x31, 0x4b, 0x30, 0x72, 0x6e, 0x33, 0x6c, 0x69, 0x34
};
static WifiAccess_t s_Access;
static WifiIpcHandler_t s_Handler;
static bool s_Used[WIFI_CMD_COUNT];
static uint16_t s_KeyLen[WIFI_CMD_COUNT];
static bool s_AuthUsed;
static bool s_Processing;
static bool s_Powered;
static volatile bool s_Enabled;
static bool s_Queued;
static uint32_t s_Session;
static volatile NRF_MPC_OVERRIDE_Type *s_pRam[2];

static void Process(uint32_t Session, void *pContext);
static void AccessDisable(void);

static bool MramReady(void)
{
	unsigned int count;

	for (count = 0; count < 10000; count++)
	{
		if (NRF_MRAMC->READY & MRAMC_READY_READY_Msk)
		{
			return true;
		}
	}
	return false;
}

static bool WicrWord(uint32_t Offset, uint32_t Value)
{
	volatile uint32_t *pWord = (volatile uint32_t *)(NRF_WICR_NS_BASE + Offset);

	if (*pWord == Value)
	{
		return true;
	}
	*pWord = Value;
	__DSB();

	return MramReady() && *pWord == Value;
}

static bool RomEntry(uint32_t Offset, uint32_t Addr)
{
	uint32_t value = *(volatile uint32_t *)(NRF_WICR_NS_BASE + Offset);

	return value == UINT32_MAX || value == Addr;
}

static bool WicrInit(void)
{
	uint32_t page = NRF_MRAMC->CONFIGNVR.PAGE[0];
	uint32_t timeout = NRF_MRAMC->READYNEXTTIMEOUT;
	WifiShared_t *pMem = &g_nRF71WifiMem;
	bool ok;

	if ((page & MRAMC_CONFIGNVR_PAGE_LOCK_Msk) || !MramReady())
	{
		return false;
	}

	// Only page 0 contains the Wi-Fi configuration. Keep its permissions
	// and the MRAMC write mode as they were on entry.
	NRF_MRAMC->READYNEXTTIMEOUT = MRAMC_READYNEXTTIMEOUT_DW_Msk;
	NRF_MRAMC->CONFIGNVR.PAGE[0] =
		(MRAMC_CONFIGNVR_PAGE_WEN_EnableDirectWrite << MRAMC_CONFIGNVR_PAGE_WEN_Pos) |
		MRAMC_CONFIGNVR_PAGE_LREN_Msk | MRAMC_CONFIGNVR_PAGE_LWEN_Msk |
		MRAMC_CONFIGNVR_PAGE_LRSIZE_Msk | MRAMC_CONFIGNVR_PAGE_LWSIZE_Msk;
	__DSB();

	// Leave a board programmed for a different firmware image untouched.
	ok = RomEntry(0x000, WIFI_LMAC_ROM) && RomEntry(0x004, WIFI_UMAC_ROM) &&
		 RomEntry(0x008, WIFI_LMAC_ENTRY) && RomEntry(0x00C, WIFI_UMAC_ENTRY) &&
		 WicrWord(0x000, WIFI_LMAC_ROM) && WicrWord(0x004, WIFI_UMAC_ROM) &&
		 WicrWord(0x008, WIFI_LMAC_ENTRY) && WicrWord(0x00C, WIFI_UMAC_ENTRY) &&
		 WicrWord(0x080, (uint32_t)&pMem->Tx) && WicrWord(0x084, sizeof(pMem->Tx)) &&
		 WicrWord(0x088, (uint32_t)&pMem->Rx) && WicrWord(0x08C, sizeof(pMem->Rx)) &&
		 WicrWord(0x090, (uint32_t)pMem->Spare) && WicrWord(0x094, sizeof(pMem->Spare)) &&
		 WicrWord(0x100, (uint32_t)pMem->Vtf);

	NRF_MRAMC->CONFIGNVR.PAGE[0] = page;
	NRF_MRAMC->READYNEXTTIMEOUT = timeout;
	__DSB();

	return ok;
}

// Grant the Wi-Fi cores data access only to the reserved RAM2 window.
static volatile NRF_MPC_OVERRIDE_Type *RamEnable(NRF_MPC_Type *pMpc)
{
	volatile NRF_MPC_OVERRIDE_Type *pReg;
	unsigned int i;

	for (i = 0; i < MPC_OVERRIDE_MaxCount; i++)
	{
		pReg = &pMpc->OVERRIDE[i];
		// A disabled region can already belong to another peripheral.
		if (pReg->CONFIG || pReg->STARTADDR || pReg->ENDADDR ||
			pReg->OFFSET || pReg->PERM || pReg->PERMMASK)
		{
			continue;
		}
		pReg->STARTADDR = WIFI_SHARED_BASE;
		pReg->ENDADDR = WIFI_SHARED_END;
		pReg->PERM = MPC_OVERRIDE_PERM_READ_Msk | MPC_OVERRIDE_PERM_WRITE_Msk;
		pReg->PERMMASK = MPC_OVERRIDE_PERM_READ_Msk | MPC_OVERRIDE_PERM_WRITE_Msk |
			MPC_OVERRIDE_PERM_EXECUTE_Msk | MPC_OVERRIDE_PERM_SECATTR_Msk | MPC_OVERRIDE_PERM_PRIVL_Msk;
		pReg->CONFIG = MPC_OVERRIDE_CONFIG_ENABLE_Msk;
		if (pReg->CONFIG & MPC_OVERRIDE_CONFIG_ENABLE_Msk)
		{
			return pReg;
		}
	}
	return nullptr;
}

static void RamDisable(void)
{
	unsigned int i;

	for (i = 0; i < 2; i++)
	{
		if (s_pRam[i])
		{
			s_pRam[i]->CONFIG = 0;
			s_pRam[i]->STARTADDR = 0;
			s_pRam[i]->ENDADDR = 0;
			s_pRam[i]->PERM = 0;
			s_pRam[i]->PERMMASK = 0;
			s_pRam[i] = nullptr;
		}
	}
}

static bool AccessEnable(void)
{
	volatile NRF_SPU_FEATURE_GRTC_Type *pGrtc = &NRF_SPU20->FEATURE.GRTC;
	unsigned int i;

	s_Access.Osc = NRF_SPU30->PERIPH[WIFI_OSC_INDEX].PERM;
	if ((uint32_t)&g_nRF71WifiMem != WIFI_SHARED_BASE ||
		((s_Access.Osc & SPU_PERIPH_PERM_LOCK_Msk) && (s_Access.Osc & SPU_PERIPH_PERM_SECATTR_Msk)))
	{
		return false;
	}

	s_pRam[0] = RamEnable(NRF_MPC00);
	s_pRam[1] = RamEnable(NRF_MPC03);
	if (!s_pRam[0] || !s_pRam[1])
	{
		RamDisable();
		return false;
	}

	// LMAC uses GRTC compare 15 and IRQ 4, UMAC uses compare 14 and IRQ 5.
	if (!(s_Access.Osc & SPU_PERIPH_PERM_LOCK_Msk))
	{
		NRF_SPU30->PERIPH[WIFI_OSC_INDEX].PERM = s_Access.Osc & ~SPU_PERIPH_PERM_SECATTR_Msk;
	}
	for (i = 0; i < 2; i++)
	{
		s_Access.Cc[i] = pGrtc->CC[14 + i];
		s_Access.Int[i] = pGrtc->INTERRUPT[4 + i];
		pGrtc->CC[14 + i] = s_Access.Cc[i] & ~SPU_FEATURE_GRTC_CC_SECATTR_Msk;
		pGrtc->INTERRUPT[4 + i] = s_Access.Int[i] & ~SPU_FEATURE_GRTC_INTERRUPT_SECATTR_Msk;
	}
	s_Access.Counter = pGrtc->SYSCOUNTER;
	pGrtc->SYSCOUNTER = s_Access.Counter & ~SPU_FEATURE_GRTC_SYSCOUNTER_SECATTR_Msk;
	__DSB();
	if ((NRF_SPU30->PERIPH[WIFI_OSC_INDEX].PERM & SPU_PERIPH_PERM_SECATTR_Msk) ||
		(pGrtc->SYSCOUNTER & SPU_FEATURE_GRTC_SYSCOUNTER_SECATTR_Msk) ||
		((pGrtc->CC[14] | pGrtc->CC[15]) & SPU_FEATURE_GRTC_CC_SECATTR_Msk) ||
		((pGrtc->INTERRUPT[4] | pGrtc->INTERRUPT[5]) & SPU_FEATURE_GRTC_INTERRUPT_SECATTR_Msk))
	{
		AccessDisable();
		return false;
	}

	return true;
}

static void AccessDisable(void)
{
	volatile NRF_SPU_FEATURE_GRTC_Type *pGrtc = &NRF_SPU20->FEATURE.GRTC;
	unsigned int i;

	for (i = 0; i < 2; i++)
	{
		pGrtc->CC[14 + i] = s_Access.Cc[i];
		pGrtc->INTERRUPT[4 + i] = s_Access.Int[i];
	}
	pGrtc->SYSCOUNTER = s_Access.Counter;
	if (!(s_Access.Osc & SPU_PERIPH_PERM_LOCK_Msk))
	{
		NRF_SPU30->PERIPH[WIFI_OSC_INDEX].PERM = s_Access.Osc;
	}
	RamDisable();
	__DSB();
}

static void CoreReset(NRF_VPR_Type *pCore)
{
	pCore->CPURUN = 0;
	pCore->DEBUGIF.DMCONTROL = VPR_DEBUGIF_DMCONTROL_DMACTIVE_Msk |
		VPR_DEBUGIF_DMCONTROL_NDMRESET_Msk | VPR_DEBUGIF_DMCONTROL_ACKHAVERESET_Msk;
	pCore->DEBUGIF.DMCONTROL = VPR_DEBUGIF_DMCONTROL_ResetValue;
}

static bool PowerOff(void)
{
	unsigned int i;
	unsigned int count;

	// Stop LMAC first. It starts UMAC on a cold boot.
	CoreReset(NRF_WIFICORE_LMAC_VPR);
	CoreReset(NRF_WIFICORE_UMAC_VPR);
	NRF_GRTC_NS->INTENCLR4 = 1U << 15;
	NRF_GRTC_NS->INTENCLR5 = 1U << 14;
	for (i = 0; i < 2; i++)
	{
		NRF_GRTC_NS->CC[14 + i].CCEN = 0;
		NRF_GRTC_NS->EVENTS_COMPARE[14 + i] = 0;
		NRF_GRTC_NS->SYSCOUNTER[4 + i].ACTIVE = 0;
		WIFI_MEMCONF->POWER[i].RET = 0;
		WIFI_MEMCONF->POWER[i].RET2 = 0;
	}

	NRF_WIFICORE_BELLBOARD->EVENTS_TRIGGERED[2] = 0;
	*(volatile uint32_t *)WIFI_RF_CLOCK_CLR = 3;
	*(volatile uint32_t *)WIFI_UPSCALE_REQ = 0;
	*(volatile uint32_t *)WIFI_PLL_REQUEST = 0;
	*(volatile uint32_t *)WIFI_RESET_ASSERT = UINT32_MAX;
	__DSB();
	for (count = 0; count < 3000; count++)
	{
		if (*(volatile uint32_t *)WIFI_RESET_STATUS)
		{
			break;
		}
		nrfx_coredep_delay_us(1);
	}
	*(volatile uint32_t *)WIFI_RESET_DEASSERT = UINT32_MAX;
	if (count == 3000)
	{
		return false;
	}

	NRF_WIFICORE_BELLBOARD->EVENTS_TRIGGERED[2] = 0;
	*(volatile uint32_t *)WIFI_AUTOCG_CLR = 1;
	*(volatile uint32_t *)WIFI_RAM_CLR = 1;
	NRF_WIFICORE_LRCCONF_LRC0->RETAIN &= ~LRCCONF_RETAIN_ACTIVE0_Msk;
	NRF_WIFICORE_LRCCONF_LRC0->POWERON &= ~(LRCCONF_POWERON_MAIN_Msk | LRCCONF_POWERON_ACTIVE0_Msk);
	__DSB();
	nrfx_coredep_delay_us(1000);

	return true;
}

static void PowerOn(void)
{
	nRF71RadioAntennaInit();
	NRF_WIFICORE_LRCCONF_LRC0->POWERON |= LRCCONF_POWERON_MAIN_Msk;
	*(volatile uint32_t *)WIFI_SYSTEM_OFF_TOKEN = 0;
	*(volatile uint32_t *)WIFI_AUTOCG_SET = 1;
	*(volatile uint32_t *)WIFI_RAM_SET = 1;
	*(volatile uint32_t *)WIFI_RF_CLOCK_SET = 3;
	__DSB();
	NRF_WIFICORE_LMAC_VPR->INITPC = WIFI_LMAC_ROM;
	NRF_WIFICORE_LMAC_VPR->CPURUN = VPR_CPURUN_EN_Running;
}

static bool IndexValid(uint32_t Idx)
{
	return Idx < WIFI_MBOX_DATA_SIZE && (Idx & 3U) == 0;
}

static bool MailboxWrite(const void *pData, uint32_t Len)
{
	WifiMailbox_t *pBox = &g_nRF71WifiMem.Tx;
	uint32_t pos = pBox->Write;
	uint32_t end = pBox->Read;
	uint32_t size = (Len + 3U) & ~3U;
	uint32_t first;
	uint32_t room;

	if (!IndexValid(pos) || !IndexValid(end))
	{
		return false;
	}
	__DMB();
	room = end > pos ? end - pos : WIFI_MBOX_DATA_SIZE - pos + end;
	if (size + 8U > room)
	{
		return false;
	}

	// ICMsg has a big endian 16-bit length and two reserved bytes.
	pBox->Data[pos] = Len >> 8;
	pBox->Data[pos + 1] = Len;
	pBox->Data[pos + 2] = 0;
	pBox->Data[pos + 3] = 0;
	pos = (pos + 4U) % WIFI_MBOX_DATA_SIZE;
	first = WIFI_MBOX_DATA_SIZE - pos;
	if (first > Len)
	{
		first = Len;
	}
	memcpy(pBox->Data + pos, pData, first);
	memcpy(pBox->Data, (const uint8_t *)pData + first, Len - first);
	__DMB();
	pBox->Write = (pos + size) % WIFI_MBOX_DATA_SIZE;
	__DSB();
	NRF_WIFICORE_BELLBOARD->TASKS_TRIGGER[2] = 1;

	return true;
}

static int MailboxRead(void *pData, uint32_t Expected)
{
	WifiMailbox_t *pBox = &g_nRF71WifiMem.Rx;
	uint32_t pos = pBox->Read;
	uint32_t end = pBox->Write;
	uint32_t size = (Expected + 3U) & ~3U;
	uint32_t len;
	uint32_t first;
	uint32_t used;

	if (!IndexValid(pos) || !IndexValid(end))
	{
		return -1;
	}
	if (pos == end)
	{
		return 0;
	}
	__DMB();
	used = end > pos ? end - pos : WIFI_MBOX_DATA_SIZE - pos + end;
	len = (pBox->Data[pos] << 8) | pBox->Data[pos + 1];
	if (len != Expected || used < size + 4U)
	{
		return -1;
	}
	pos = (pos + 4U) % WIFI_MBOX_DATA_SIZE;
	first = WIFI_MBOX_DATA_SIZE - pos;
	if (first > len)
	{
		first = len;
	}
	memcpy(pData, pBox->Data + pos, first);
	memcpy((uint8_t *)pData + first, pBox->Data, len - first);
	__DMB();
	pBox->Read = (pos + size) % WIFI_MBOX_DATA_SIZE;

	return 1;
}

static bool Bind(void)
{
	uint8_t reply[sizeof(s_Bind)];
	unsigned int count;
	int ret;

	if (!MailboxWrite(s_Bind, sizeof(s_Bind)))
	{
		return false;
	}
	for (count = 0; count < 10000; count++)
	{
		ret = MailboxRead(reply, sizeof(reply));
		if (ret)
		{
			return ret > 0 && memcmp(reply, s_Bind, sizeof(reply)) == 0;
		}
		nrfx_coredep_delay_us(100);
		if ((count % 100) == 99)
		{
			// The first trigger can precede UMAC interrupt setup.
			NRF_WIFICORE_BELLBOARD->TASKS_TRIGGER[2] = 1;
		}
	}

	return false;
}

// UMAC owns the command buffer until it writes the address back.
static void ClearKey(unsigned int Id)
{
	WifiCmdBuffer_t *pCmd = &g_nRF71WifiMem.Cmd[Id];

	if (s_KeyLen[Id] && (!s_Used[Id] || pCmd->Ack == (uint32_t)pCmd->Data))
	{
		__DMB();
		CryptoSecureWipe(pCmd->Data, s_KeyLen[Id]);
		s_KeyLen[Id] = 0;
	}
}

bool nRF71WifiIpcSend(const void *pData, uint32_t Len, bool bKey)
{
	WifiIpcDesc_t desc = {};
	WifiCmdBuffer_t *pCmd;
	unsigned int i;

	if (!s_Handler || !pData || Len == 0 || Len > (bKey ? WIFI_CMD_SIZE : WIFI_AUTH_SIZE))
	{
		return false;
	}

	// AUTHENTICATE includes the AP information elements and is larger
	// than the other commands. Its buffer stays with UMAC until the ACK.
	if (Len > WIFI_CMD_SIZE)
	{
		desc.Addr = (uint32_t)g_nRF71WifiMem.Auth;
		if (s_AuthUsed && g_nRF71WifiMem.AuthAck != desc.Addr)
		{
			return false;
		}
		__DMB();
		g_nRF71WifiMem.AuthAck = 0;
		memcpy(g_nRF71WifiMem.Auth, pData, Len);
		desc.Size = Len;
		desc.Ack = (uint32_t)&g_nRF71WifiMem.AuthAck;
		s_AuthUsed = MailboxWrite(&desc, sizeof(desc));

		return s_AuthUsed;
	}

	for (i = 0; i < WIFI_CMD_COUNT; i++)
	{
		pCmd = &g_nRF71WifiMem.Cmd[i];
		if (s_Used[i] && pCmd->Ack != (uint32_t)pCmd->Data)
		{
			continue;
		}
		__DMB();
		ClearKey(i);
		pCmd->Ack = 0;
		memcpy(pCmd->Data, pData, Len);
		desc.Addr = (uint32_t)pCmd->Data;
		desc.Size = Len;
		desc.Ack = (uint32_t)&pCmd->Ack;
		s_Used[i] = MailboxWrite(&desc, sizeof(desc));
		if (bKey)
		{
			s_KeyLen[i] = Len;
			ClearKey(i);
		}

		return s_Used[i];
	}

	return false;
}

static bool EventRange(uint32_t Addr, uint32_t Length)
{
	// The firmware allocates event rings in LMAC or UMAC data RAM.
	if (Length && Length <= 0x50000UL)
	{
		return (Addr >= 0x28100000UL && Addr <= 0x28150000UL - Length) ||
			   (Addr >= 0x28000000UL && Addr <= 0x28020000UL - Length);
	}
	return false;
}

bool nRF71WifiIpcProcess(void)
{
	WifiIpcDesc_t desc;
	volatile uint32_t *pTail;
	uint32_t tail;
	int ret;

	ret = MailboxRead(&desc, sizeof(desc));
	if (ret <= 0)
	{
		return ret == 0;
	}

	// Only the low byte of Padded is part of the firmware descriptor.
	if (!EventRange(desc.Tail, sizeof(uint32_t)) || (desc.Tail & 3U) ||
		!EventRange(desc.Base, desc.Length) || !desc.Size || desc.Size > desc.Length ||
		desc.Addr < desc.Base || desc.Addr - desc.Base > desc.Length - desc.Size)
	{
		return false;
	}
	pTail = (volatile uint32_t *)desc.Tail;
	tail = *pTail;
	if (tail >= desc.Length)
	{
		return false;
	}
	if (desc.Padded & 0xFFU)
	{
		tail = 0;
	}
	if (desc.Addr != desc.Base + tail)
	{
		return false;
	}

	s_Handler((const uint8_t *)desc.Addr, desc.Size);
	__DMB();
	*pTail = (tail + desc.Size) % desc.Length;

	return true;
}

void WifiCheckStatus(void)
{
	if (s_Enabled && g_nRF71WifiMem.Rx.Read != g_nRF71WifiMem.Rx.Write &&
		!__atomic_exchange_n(&s_Queued, true, __ATOMIC_ACQ_REL))
	{
		if (!WifiEvtQue(s_Session, nullptr, Process))
		{
			__atomic_store_n(&s_Queued, false, __ATOMIC_RELEASE);
		}
	}
}

// A synchronous socket operation on the same owner can service incoming
// frames without dispatching unrelated application events.
void nRF71WifiIpcService(void)
{
	unsigned int i;

	if (!s_Enabled || s_Processing)
	{
		return;
	}
	s_Processing = true;
	for (i = 0; i < 8 && g_nRF71WifiMem.Rx.Read != g_nRF71WifiMem.Rx.Write; i++)
	{
		if (!nRF71WifiIpcProcess())
		{
			s_Enabled = false;
			s_Handler(nullptr, 0);
			break;
		}
	}
	for (i = 0; i < WIFI_CMD_COUNT; i++)
	{
		ClearKey(i);
	}
	s_Processing = false;
}

static void Process(uint32_t Session, void *pContext)
{
	if (Session != s_Session)
	{
		return;
	}
	nRF71WifiIpcService();
	__atomic_store_n(&s_Queued, false, __ATOMIC_RELEASE);
	WifiCheckStatus();
}

extern "C" void BELLBOARD_0_IRQHandler(void)
{
	if (NRF_BELLBOARD->EVENTS_TRIGGERED[0])
	{
		NRF_BELLBOARD->EVENTS_TRIGGERED[0] = 0;
		__DSB();
		WifiCheckStatus();
	}
}

void nRF71WifiIpcEnable(void)
{
	s_Enabled = true;
	NVIC_ClearPendingIRQ(BELLBOARD_0_IRQn);
	NVIC_SetPriority(BELLBOARD_0_IRQn, 5);
	NRF_BELLBOARD->INTENSET0 = BELLBOARD_INTENSET0_TRIGGERED0_Msk;
	NVIC_EnableIRQ(BELLBOARD_0_IRQn);
	WifiCheckStatus();
}

bool nRF71WifiIpcClose(void)
{
	if (!s_Powered)
	{
		return true;
	}
	s_Enabled = false;
	NRF_BELLBOARD->INTENCLR0 = BELLBOARD_INTENCLR0_TRIGGERED0_Msk;
	NVIC_DisableIRQ(BELLBOARD_0_IRQn);
	NVIC_ClearPendingIRQ(BELLBOARD_0_IRQn);
	s_Handler = nullptr;
	s_Session++;
	__atomic_store_n(&s_Queued, false, __ATOMIC_RELEASE);
	if (!PowerOff())
	{
		return false;
	}
	// Do not recycle data or remove RAM access until both cores are stopped.
	memset(&g_nRF71WifiMem, 0, sizeof(g_nRF71WifiMem));
	AccessDisable();
	s_Powered = false;

	return true;
}

int nRF71WifiIpcInit(WifiIpcHandler_t Handler)
{
	if (!Handler || s_Powered || !AccessEnable())
	{
		return WIFI_ERROR_ACCESS;
	}

	// A debugger reset can leave the Wi-Fi cores running.
	if (NRF_WIFICORE_LMAC_VPR->CPURUN || NRF_WIFICORE_UMAC_VPR->CPURUN)
	{
		if (!PowerOff())
		{
			s_Powered = true;
			return WIFI_ERROR_RESET;
		}
	}
	if (!WicrInit())
	{
		AccessDisable();
		return WIFI_ERROR_WICR;
	}

	memset(&g_nRF71WifiMem, 0, sizeof(g_nRF71WifiMem));
	memset(s_Used, 0, sizeof(s_Used));
	memset(s_KeyLen, 0, sizeof(s_KeyLen));
	s_AuthUsed = false;
	// ROM defaults at startup, in tenths of a volt and degrees Celsius.
	g_nRF71WifiMem.Vtf[1] = 35;
	g_nRF71WifiMem.Vtf[2] = 25;
	g_nRF71WifiMem.Vtf[0] = 0xAA;
	NRF_BELLBOARD->EVENTS_TRIGGERED[0] = 0;
	s_Powered = true;
	PowerOn();
	if (!Bind())
	{
		return WIFI_ERROR_BIND;
	}
	s_Handler = Handler;

	return 0;
}
