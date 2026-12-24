/**-------------------------------------------------------------------------
@file	c6_ble_archive_test.cpp

@brief	ESP32-C6, ESP32-C61 and ESP32-C5 controller archive test with simulated registers and radio hardware.

@author	Hoang Nguyen Hoan
@date	Dec. 14, 2026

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
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define IRQ_PRIO_LOW 2
#define DisableInterrupt() 0
#define EnableInterrupt(State) ((void)(State))
#define Esp32DisableSourceIrq(Source, Cpu) (s_IrqMask &= ~(1U << (Source)))

volatile uint8_t g_Registers[0x100000] __attribute__((section(".mmio")));

// Register blocks the archive moves on the C61 and C5 (controller 898f73c,
// esp32c61/libble_app.a, esp32c5-bt-lib): BLE RTC timer 0x600AD000 and AES
// 0x600A9800.
#if defined(ESP32C61) || defined(ESP32C5)
#define BLE_RTC_BASE	0x600AD000U
#define BLE_AES_BASE	0x600A9800U
#else
#define BLE_RTC_BASE	0x600AE000U
#define BLE_AES_BASE	0x600A9400U
#endif

static uint32_t s_IrqMask;
static void (*s_MacHandler)(void);
static void (*s_RtcHandler)(void);
static bool s_Full;
static uint32_t s_Id;
static void *s_Ctx;
static void (*s_Handler)(uint32_t, void *);

// Model the RNG byte source, leaving the production random callback in
// place. A raw word read would never vary the upper access address bits.
static bool s_Frozen = true;

static bool s_HfAvailable;
static unsigned s_HfUsers;
static int s_CalStatus;
static bool s_RfOpen;

static unsigned s_Received;
static unsigned s_Runs;
static uint8_t s_Reply[12];

static bool Esp32EnableSourceIrq(int Source, int Cpu, int Priority, void (*Handler)(void))
{
	if (Source == 4)
	{
		s_MacHandler = Handler;
	}
	if (Source == 7)
	{
		s_RtcHandler = Handler;
	}
	s_IrqMask |= 1U << Source;
	return true;
}

static bool BtEvtQue(uint32_t Id, void *pCtx, void (*Handler)(uint32_t, void *))
{
	if (s_Full)
	{
		return false;
	}
	s_Id = Id;
	s_Ctx = pCtx;
	s_Handler = Handler;
	return true;
}

static void usDelay(uint32_t Us);

#define RISCV_CYCLE_CSR "0x7E2"
#define IOsonataRiscvDelaySet(Hz) ((void)(Hz))
#include "../../RISCV/Espressif/src/system_esp32_pcr.c"
#include "../../RISCV/Espressif/src/phy_esp32.cpp"
#include "../../RISCV/Espressif/src/bt_phy_esp32.cpp"

#define REG32(Addr)		(*(volatile uint32_t *)(Addr))
// CPU 160 MHz from the PLL: C6 source 1, divider 3; C61 and C5 source 2.
// The C5 also reports the detected 40 MHz crystal in bits 30:24.
#if defined(ESP32C61)
#define TEST_SYSCLK_160M	(2U << 16)
#elif defined(ESP32C5)
#define TEST_SYSCLK_160M	((2U << 16) | (40U << 24))
#else
#define TEST_SYSCLK_160M	((1U << 16) | (2U << 8))
#endif

bool SystemHighFreqClockEnable(void)
{
	if (!s_HfAvailable)
	{
		return false;
	}
	s_HfUsers++;
	return true;
}

void SystemHighFreqClockDisable(void)
{
	s_HfUsers--;
}

void phy_init_param_set(uint8_t Mode)
{
}

void phy_bbpll_en_usb(bool Enable)
{
}

extern "C" void bt_bb_v2_init_cmplx(int Print)
{
}

// The C6 opens its calibration clocks for the calibration only; the C61
// and C5 hold them with the front end.
#if defined(ESP32C61) || defined(ESP32C5)
#define TEST_CAL_CLOCKS MODEM_SHARED_FE_CLOCKS
#else
#define TEST_CAL_CLOCKS MODEM_CAL_CLOCKS
#endif

int register_chipv7_phy(const uint8_t *pInit, Esp32PhyCalibration_t *pCal, int Mode)
{
	if ((MODEM_CLK_CONF1 & TEST_CAL_CLOCKS) != TEST_CAL_CLOCKS)
	{
		return -1;
	}
	s_RfOpen = s_CalStatus == 0 || s_CalStatus == 1;
	return s_CalStatus;
}

void phy_close_rf(void)
{
	s_RfOpen = false;
}

#include "../../RISCV/Espressif/src/bt_osi_esp32c6.cpp"

// libble_app.a host side transport, used here in place of the controller port
extern "C" {
void r_ble_hci_trans_cfg_hs(int (*evt)(uint8_t *, void *), void *evt_arg,
							int (*acl)(struct os_mbuf *, void *), void *acl_arg);
uint8_t *r_ble_hci_trans_buf_alloc(int type);
void r_ble_hci_trans_buf_free(uint8_t *buf);
int r_ble_hci_trans_hs_cmd_tx(uint8_t *cmd);
}

static BtHciCtlrError_t s_CtlrError;
static int32_t s_CtlrErrorValue;

void BtHciCtlrErrorSet(BtHciCtlrError_t Error, int32_t Value)
{
	s_CtlrError = Error;
	s_CtlrErrorValue = Value;
}

static void usDelay(uint32_t Us)
{
	static uint8_t sample;

	if (!s_Frozen && Us >= 16 && (g_Registers[ESP32_LPPERI_BASE - 0x60000000U + 3] & 1))
	{
		g_Registers[RNG_DATA - 0x60000000U] = ++sample;
		REG32(0x600A1924U) += Us;
	}
}

extern "C" int bt_bb_set_corr_thresh_le(void)
{
	return 0;
}

extern "C" int bt_bb_corr_thresh_aa_lc_en(void)
{
	return 0;
}

#if defined(ESP32C5)
// The C5 controller takes its constant tone extension baseband entries from
// libbtbb.a, which the C61 archive holds as empty functions. This test sends
// no CTE command.
extern "C" void ble_bb_cte_set_cte_en(void)
{
}

extern "C" void ble_bb_cte_set_cte_ant_delay_rx_aoa_1us(void)
{
}

extern "C" void ble_bb_cte_set_cte_ant_delay_rx_aoa_2us(void)
{
}

extern "C" void ble_bb_cte_set_cte_ant_delay_tx_aod_1us(void)
{
}

extern "C" void ble_bb_cte_set_cte_ant_delay_tx_aod_2us(void)
{
}

extern "C" void ble_bb_cte_set_cte_ant_switch_delay_rx_aoa_1us(void)
{
}

extern "C" void ble_bb_cte_set_cte_ant_switch_delay_rx_aoa_1us_2m(void)
{
}

extern "C" void ble_bb_cte_set_cte_ant_switch_delay_rx_aoa_2us(void)
{
}

extern "C" void ble_bb_cte_set_cte_ant_switch_delay_rx_aoa_2us_2m(void)
{
}

extern "C" void ble_bb_cte_set_cte_ant_switch_delay_rx_aod_1us(void)
{
}

extern "C" void ble_bb_cte_set_cte_ant_switch_delay_rx_aod_1us_2m(void)
{
}

extern "C" void ble_bb_cte_set_cte_ant_switch_delay_rx_aod_2us(void)
{
}

extern "C" void ble_bb_cte_set_cte_ant_switch_delay_rx_aod_2us_2m(void)
{
}

extern "C" void ble_bb_cte_set_cte_samp_limit_ref(void)
{
}

extern "C" void ble_bb_cte_set_cte_samp_limit_samp(void)
{
}

extern "C" void ble_bb_cte_set_cte_samp_limit_switch(void)
{
}

extern "C" int ble_bb_cte_get_cte_samp_limit_ref(void)
{
	return 0;
}

extern "C" int ble_bb_cte_get_cte_samp_limit_samp(void)
{
	return 0;
}

extern "C" int ble_bb_cte_get_cte_samp_limit_switch(void)
{
	return 0;
}
#endif

extern "C" int bt_bb_set_le_tx_on_delay(void)
{
	return 0;
}

extern "C" int bt_bb_set_max_gain(void)
{
	return 0;
}

extern "C" int bt_bb_set_rx_sense(void)
{
	return 0;
}

extern "C" int bt_bb_tx_cca_fifo_count(void)
{
	return 0;
}

extern "C" int bt_bb_tx_cca_fifo_empty(void)
{
	return 0;
}

extern "C" int bt_bb_tx_cca_fifo_read(void)
{
	return 0;
}

extern "C" int bt_bb_tx_cca_fifo_reset(void)
{
	return 0;
}

extern "C" int bt_bb_tx_cca_period(void)
{
	return 0;
}

extern "C" int bt_bb_tx_cca_set(void)
{
	return 0;
}

static int Receive(uint8_t *pEvt, void *pArg)
{
	unsigned len = pEvt[1] + 2;
	if (pArg != s_Reply)
	{
		r_ble_hci_trans_buf_free(pEvt);
		return -1;
	}

	memcpy(s_Reply, pEvt, len < sizeof(s_Reply) ? len : sizeof(s_Reply));
	s_Received++;
	r_ble_hci_trans_buf_free(pEvt);
	return 0;
}

static bool Command(const uint8_t *pCmd, uint8_t Expected)
{
	uint8_t *p = r_ble_hci_trans_buf_alloc(3);

	if (!p)
	{
		return false;
	}
	s_Received = 0;
	memcpy(p, pCmd, 3 + pCmd[2]);
	return !r_ble_hci_trans_hs_cmd_tx(p) && s_Received == 1 && !s_Status &&
		   s_Reply[0] == 0x0E && s_Reply[1] >= 4 && s_Reply[2] == 1 &&
		   s_Reply[3] == pCmd[0] && s_Reply[4] == pCmd[1] && s_Reply[5] == Expected;
}

// Model AES completion only. The archive must program both DMA addresses
// inside the controller pool even though LE Encrypt uses a stack buffer.
static bool TestEncryptDma(void)
{
	uint8_t cmd[35] = { 0x17, 0x20, 32 };
	uint8_t *block = g_BtHciCtlrMemPool.pMem + offsetof(BtRadioMem_t, AesBlock);
	unsigned i;

	memset(cmd + 3, 0x5a, 32);
	REG32(BLE_AES_BASE + 0xC4U) = 1;
	if (!Command(cmd, 0) || s_Reply[1] != 20 ||
		REG32(BLE_AES_BASE + 0x20U) != (uintptr_t)(block + 16) ||
		REG32(BLE_AES_BASE + 0x24U) != (uintptr_t)(block + 32))
	{
		return false;
	}
	for (i = 0; i < sizeof(BtRadioMem_t::AesBlock); i++)
	{
		if (block[i])
		{
			return false;
		}
	}
	return true;
}

static void Count(Event_t *pEvt)
{
	s_Runs++;
}

// Simulate the MAC consuming the three primary advertising descriptors
// before the schedule-end IRQ. Controller 898f73c asserts at line 1683
// if a descriptor still belongs to hardware when that IRQ arrives.
static bool CompleteSchedule(void)
{
	uint32_t offset = REG32(0x600A18FCU) & 0xFFFFFU;
	uint32_t *entry;
	unsigned i;

	for (i = 0; i < 3; i++)
	{
		if (!offset || (offset & 3U))
		{
			return false;
		}
		entry = (uint32_t *)(0x40800000U | offset);
		// Check the entire descriptor before touching simulated DMA data.
		if ((uintptr_t)entry < REG32(0x60099010U) ||
			(uintptr_t)entry + 55U > REG32(0x60099014U) ||
			!(entry[10] & 0x2000U))
		{
			return false;
		}
		entry[10] &= ~0x2000U;
		REG32(0x600A1924U) = entry[12] + 20U;
		offset = entry[0] & 0xFFFFFU;
	}
	REG32(0x600A131CU) = 8U;
	s_MacHandler();
	REG32(0x600A131CU) = 0;
	return true;
}

// Deliver the timer interrupt through the archive. Only foreground
// dispatch may run the callback. A stopped or rearmed event must be stale.
static bool TestCallout(void)
{
	Callout_t call = { 0 };
	Queue_t queue = { 0 };
	uint32_t old;
	unsigned i;

	QueueInit(&queue);
	for (i = 0; i < 20; i++)
	{
		REG32(BLE_RTC_BASE + 0x44U) = 0;
		if (!s_RtcHandler || CalloutInit(&call, &queue, Count, NULL) ||
			CalloutStart(&call, 40) || CalloutStart(&call, 10) ||
			!CalloutActive(&call) || REG32(BLE_RTC_BASE + 0x60U) != 1000)
		{
			return false;
		}
		old = s_Id;
		REG32(BLE_RTC_BASE + 0x44U) = 1000;
		REG32(BLE_RTC_BASE + 0x34U) = 1;
		REG32(BLE_RTC_BASE + 0x24U) = 1;
		s_RtcHandler();
		if (s_Id == old || s_Runs != i / 2 || CalloutActive(&call))
		{
			return false;
		}
		if (!(i & 1U))
		{
			CalloutStop(&call);
		}
		s_Handler(s_Id, s_Ctx);
		CalloutDelete(&call);
		if (call.co || s_Runs != (i + 1) / 2)
		{
			return false;
		}
	}
	s_Runs = 0;
	return true;
}

extern "C" void *r_ble_ll_conn_sm_fetch_new(void);
extern "C" void r_ble_ll_conn_sm_retrieve(void *pConn);
extern "C" int r_ble_ll_conn_sm_find_available(void);

static int Test(void)
{
	static const uint8_t reset[] = { 3, 12, 0 };
	static const uint8_t buffers[] = { 2, 32, 0 };
	static const uint8_t vendor[] = { 0xF3, 0xFF, 0 };
	static const uint8_t address[] = { 9, 16, 0 };
	static const uint8_t expected[] = { 0x46, 0x33, 0x22, 0x11, 0xAB, 0x02 };
	static uint8_t params[] = {
		0x36, 0x20, 25, 0, 16, 0, 80, 0, 0, 160, 0, 0, 7,
		0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 1, 0, 0
	};
	static const uint8_t data[] = { 0x37, 0x20, 7, 0, 3, 1, 3, 2, 1, 6 };
	static uint8_t enable[] = { 0x39, 0x20, 6, 1, 1, 0, 100, 0, 0 };
	static const uint8_t disable[] = { 0x39, 0x20, 6, 0, 1, 0, 0, 0, 0 };
	Event_t evt = { 0 };
	Callout_t active = { 0 };
	void *retained = NULL;
	void *closing;
	uint32_t old;
	uint32_t used[sizeof(s_Pool) / sizeof(s_Pool[0])];
	unsigned j;
	int i;

	// Direct boot. M1 filters non-CPU accesses to HP SRAM.
	REG32(0x60098010U) = 3;
	REG32(0x60099000U) = 1;
	REG32(0x60099008U) = UINT32_MAX;
	REG32(0x60099014U) = UINT32_MAX;
	REG32(0x600990C4U) = 15;
	REG32(ESP32_EFUSE_BASE + 0x44) = 0x11223344;
	REG32(ESP32_EFUSE_BASE + 0x48) = 0x02AB;
#if defined(ESP32C61) || defined(ESP32C5)
	// The C61 and C5 search the resolving list in hardware and poll bit 2 of
	// 0x600A98BC. Done with no match: the list of this test is empty.
	REG32(0x600A98BCU) = 1U << 2;
#endif
	PCR_SYSCLK_CONF_REG = TEST_SYSCLK_160M;
	if (BtHciCtlrMemPoolSizeNeeded() != 0)
	{
		return 22;
	}
	if (g_BtHciCtlrMemPool.Size < sizeof(BtRadioMem_t) || ((uintptr_t)g_BtHciCtlrMemPool.pMem & 7U))
	{
		if (Esp32C6OsiInit(TEST_LINKS, 10, 251, 0) != -18 ||
			s_CtlrError != BT_HCI_CTLR_ERROR_MEM_POOL || s_CtlrErrorValue != (int32_t)sizeof(BtRadioMem_t) ||
			BtHciCtlrMemPoolSizeNeeded() != sizeof(BtRadioMem_t) || s_IrqMask || s_HfUsers)
		{
			return 23;
		}
		return 0;
	}
	if (Esp32C6OsiInit(TEST_LINKS, 10, 251, 0) != -8 || s_HfUsers || MODEM_LP_CLOCK)
	{
		return 14;
	}
	s_Status = 0;
	s_HfAvailable = true;
	g_McuOsc.CoreOsc.Type = OSC_TYPE_RC;
	g_McuOsc.CoreOsc.Freq = 20000000U;
	if (Esp32C6OsiInit(TEST_LINKS, 10, 251, 0) != -8 || s_HfUsers || MODEM_LP_CLOCK)
	{
		return 60;
	}
	s_Status = 0;
	g_McuOsc.CoreOsc.Type = OSC_TYPE_XTAL;
	// Synthetic reference to check descriptor conversion without running RF.
	g_McuOsc.CoreOsc.Freq = 32000000U;
#if defined(ESP32C5)
	// The C5 radio takes only the crystal the chip detected at reset.
	if (rtc_clk_xtal_freq_get() != 0)
	{
		return 61;
	}
	PCR_SYSCLK_CONF_REG = (PCR_SYSCLK_CONF_REG & ~(0x7FU << 24)) | (32U << 24);
#endif
	if (rtc_clk_xtal_freq_get() != 32)
	{
		return 61;
	}
	g_McuOsc.CoreOsc.Freq = 40000000U;
#if defined(ESP32C5)
	// A 48 MHz crystal behind a 40 MHz board descriptor stops the start
	// before any radio clock is enabled.
	PCR_SYSCLK_CONF_REG = (PCR_SYSCLK_CONF_REG & ~(0x7FU << 24)) | (48U << 24);
	if (Esp32C6OsiInit(TEST_LINKS, 10, 251, 0) != -8 || s_HfUsers || MODEM_CLK_CONF1 ||
		MODEM_LP_CLOCK || s_RfOpen || s_IrqMask)
	{
		return 62;
	}
	s_Status = 0;
	PCR_SYSCLK_CONF_REG = TEST_SYSCLK_160M;
#endif
	s_CalStatus = 3;
	if (Esp32C6OsiInit(TEST_LINKS, 10, 251, 0) != 3 || s_HfUsers || MODEM_CLK_CONF1 ||
		MODEM_LP_CLOCK || s_RfOpen)
	{
		return 12;
	}
	s_Status = 0;
	s_CalStatus = 1;
	// A failed controller start must preserve a pre-existing PHY request.
	if (!Esp32BtPhyEnable() || Esp32BtPhyCalibrate() ||
		Esp32C6OsiInit(TEST_LINKS, 10, 251, 0) != -7 || s_IrqMask || s_HfUsers != 1 ||
		!MODEM_LP_CLOCK || !s_RfOpen || (MODEM_CLK_CONF1 & MODEM_CAL_CLOCKS))
	{
		return 24;
	}
	Esp32BtPhyDisable();
	if (s_HfUsers || MODEM_LP_CLOCK || s_RfOpen)
	{
		return 10;
	}
	s_Status = 0;
	s_Frozen = false;
#if defined(ESP32C5)
	// All four C5 sources run; a divider of 256 leaves no whole MHz.
	PCR_CPU_FREQ_CONF_REG = 0xFFU;
#else
	PCR_SYSCLK_CONF_REG = 3U << 16;
#endif
	if (Esp32C6OsiInit(TEST_LINKS, 10, 251, 0) != -9 || s_IrqMask || s_HfUsers || MODEM_LP_TIMER || MODEM_LP_CLOCK)
	{
		return 15;
	}
	s_Status = 0;
#if defined(ESP32C5)
	PCR_CPU_FREQ_CONF_REG = 0;
#endif
	PCR_SYSCLK_CONF_REG = TEST_SYSCLK_160M;
	// An existing region must survive a rejected cold start.
	REG32(0x60099000U) = 3;
	if (Esp32C6OsiInit(TEST_LINKS, 10, 251, 0) != -16 || s_HfUsers || s_IrqMask ||
		REG32(0x60099000U) != 3 || REG32(0x60098010U) != 3)
	{
		return 16;
	}
	s_Status = 0;
	REG32(0x60099000U) = 1;
	if (Esp32C6OsiInit(TEST_LINKS, 10, 251, 0) || Esp32C6OsiInit(TEST_LINKS, 10, 251, 0) || s_IrqMask != 0x90 ||
		s_HfUsers != 1 || s_Cfg.rtc_freq != 100000U || s_Cfg.cpu_freq_mhz != 160 ||
		s_Cfg.ble_chan_ass_en != 0 || s_Cfg.conn_rsv_cnt != TEST_LINKS ||
		s_Cfg.nimble_max_connections != TEST_LINKS || s_Cfg.ble_acl_buf_count != 10 ||
		s_Cfg.ble_acl_buf_size != 255 || s_Cfg.main_xtal_freq != 40 || (MODEM_CLK_CONF1 & MODEM_CAL_CLOCKS) ||
		(MODEM_CLK_CONF1 & MODEM_SHARED_FE_CLOCKS) != MODEM_SHARED_FE_CLOCKS)
	{
		return 1;
	}
	if (REG32(0x600990C4U) != 15 || REG32(0x60099000U) != 3 ||
		REG32(0x60098010U) != 1 || REG32(0x60099018U) != 6 ||
		REG32(0x60099010U) != (uintptr_t)g_BtHciCtlrMemPool.pMem ||
		REG32(0x60099014U) != (uintptr_t)g_BtHciCtlrMemPool.pMem + sizeof(BtRadioMem_t) - 1U)
	{
		return 17;
	}
	r_ble_hci_trans_cfg_hs(Receive, s_Reply, NULL, NULL);
	if (!Command(reset, 0) || !Command(buffers, 0) || !s_Reply[8] ||
		(!s_Reply[6] && !s_Reply[7]) || !Command(vendor, 1))
	{
		return 2;
	}
	if (!TestEncryptDma())
	{
		return 26;
	}
	if (!Command(address, 0) || s_Reply[1] != 10 ||
		memcmp(s_Reply + 6, expected, sizeof(expected)))
	{
		return 9;
	}
	if (!Command(params, 0) || !Command(data, 0) || !Command(disable, 0))
	{
		return 3;
	}
	for (i = 0; i < 10; i++)
	{
		if (i == 5)
		{
			// Switch from broadcaster to connectable legacy advertising.
			params[4] = 0x13;
			enable[6] = 0;
			if (!Command(params, 0) || !Command(data, 0))
			{
				return 18;
			}
		}
		if (i >= 5)
		{
			// Keep the first link occupied on a two-link controller.
			if (i == 5 && TEST_LINKS == 2)
			{
				retained = r_ble_ll_conn_sm_fetch_new();
				if (!retained)
				{
					return 27;
				}
			}
			closing = TEST_LINKS ? r_ble_ll_conn_sm_fetch_new() : NULL;
			if (TEST_LINKS && (!closing || closing == retained))
			{
				return 28;
			}
			// A broadcaster and a full controller have no available slot.
			if (r_ble_ll_conn_sm_find_available() || !Command(enable, 0x07))
			{
				return 29;
			}
			if (!closing)
			{
				continue;
			}
			// Enable immediately, before any queued release event can run.
			r_ble_ll_conn_sm_retrieve(closing);
		}
		if (!Command(enable, 0) || !s_MacHandler)
		{
			return 4;
		}
		if (!CompleteSchedule())
		{
			return 13;
		}
		// Drive one MAC interrupt through the installed source handler.
		// RAM has no write-one-to-clear behavior. Check the acknowledge
		// write, then clear the simulated status ourselves.
		REG32(0x600A1308U) = 0;
		REG32(0x600A130CU) = 1U << 21;
		s_MacHandler();
		if (!(REG32(0x600A1308U) & (1U << 21)))
		{
			return 11;
		}
		REG32(0x600A130CU) = 0;
		if (!Command(disable, 0))
		{
			return 4;
		}
		for (j = 0; j < sizeof(s_Pool) / sizeof(s_Pool[0]); j++)
		{
			if (i && i != 5 && used[j] != __builtin_popcount(s_Pool[j].Busy))
			{
				return 8;
			}
			used[j] = __builtin_popcount(s_Pool[j].Busy);
		}
	}
	if (retained)
	{
		r_ble_ll_conn_sm_retrieve(retained);
	}
	if (!TestCallout())
	{
		return 19;
	}
	EventInit(&evt, Count, NULL);
	s_Full = true;
	old = s_Id;
	EventPut(NULL, &evt);
	Esp32C6OsiCheckStatus();
	if (!EventQueued(&evt) || old != s_Id || s_Status)
	{
		return 20;
	}
	s_Full = false;
	Esp32C6OsiCheckStatus();
	if (s_Id == old || !EventQueued(&evt))
	{
		return 21;
	}
	EventPut(NULL, &evt);
	old = s_Id;
	EventPut(NULL, &evt);
	if (!old || old != s_Id || s_Runs)
	{
		return 5;
	}
	EventRemove(NULL, &evt);
	EventPut(NULL, &evt);
	s_Handler(old, s_Ctx);
	if (s_Runs)
	{
		return 6;
	}
	s_Handler(s_Id, s_Ctx);
	if (s_Runs != 1 || EventQueued(&evt))
	{
		return 7;
	}
	EventPut(NULL, &evt);
	if (CalloutInit(&active, NULL, Count, NULL) || CalloutStart(&active, 20) ||
		!CalloutActive(&active))
	{
		return 63;
	}
	Esp32C6OsiAbort();
	s_Handler(s_Id, s_Ctx);
	if (s_Runs != 1 || s_HfUsers || s_IrqMask || s_RamEnabled || s_Started ||
		REG32(0x60099000U) != 1 || REG32(0x60098010U) != 3 ||
		r_ble_ll_ctrl_is_inited_check() || s_ControllerInitialized || s_ControllerEnabled ||
		s_BaseEnabled || s_MsysInitialized || s_StackCount || CalloutActive(&active))
	{
		return 25;
	}
	Esp32C6OsiAbort();
	if (s_HfUsers || s_IrqMask || s_RamEnabled)
	{
		return 64;
	}
	return 0;
}

#if defined(ESP32C61) || defined(ESP32C5)
// The C61 and C5 archives latch the BLE timer by setting bit 27 of
// 0x600A1928 and wait for the hardware to clear it. A second thread of the
// emulator plays that part: it clears the bit whenever it is set.
static uint8_t s_LatchStack[4096] __attribute__((aligned(16)));

extern "C" __attribute__((noreturn, used)) void LatchLoop(void)
{
	volatile uint32_t *latch = (volatile uint32_t *)0x600A1928U;
	uint32_t value;

	// The archive writes the bit, then only reads until it clears: no other
	// write of this register can fall between the read and the store here.
	for (;;)
	{
		value = *latch;
		if (value & (1U << 27))
		{
			*latch = value & ~(1U << 27);
		}
	}
}

static void LatchStart(void)
{
	// CLONE_VM, FS, FILES, SIGHAND, THREAD, SYSVSEM
	register long flags __asm__("a0") = 0x00000100 | 0x00000200 | 0x00000400 | 0x00000800 |
		0x00010000 | 0x00040000;
	register long stack __asm__("a1") = (long)(s_LatchStack + sizeof(s_LatchStack));
	register long ptid __asm__("a2") = 0;
	register long tls __asm__("a3") = 0;
	register long ctid __asm__("a4") = 0;
	register long call __asm__("a7") = 220;

	__asm__ volatile("ecall\n\tbnez a0, 1f\n\tcall LatchLoop\n1:"
		: "+r"(flags) : "r"(stack), "r"(ptid), "r"(tls), "r"(ctid), "r"(call) : "memory");
}
#endif

extern "C" void _start(void)
{
#if defined(ESP32C61) || defined(ESP32C5)
	LatchStart();
#endif
	register long result __asm__("a0") = Test();
	// exit_group, which also ends the latch thread
	register long exitCall __asm__("a7") = 94;

	__asm__ volatile("ecall" : "+r"(result) : "r"(exitCall) : "memory");
}
