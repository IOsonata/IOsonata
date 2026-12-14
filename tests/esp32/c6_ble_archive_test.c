/* SPDX-License-Identifier: MIT */
/* Run the pinned RV32 controller with RAM in place of C6 registers.
 * Only the board interfaces and analog baseband functions are simulated. */
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define ESP32_EFUSE_BASE 0x600B0800U
#define ESP32_LPPERI_BASE 0x600B2800U
#define DisableInterrupt() 0
#define EnableInterrupt(State) ((void)(State))
#define Esp32BtPhyInit() 0
#define Esp32DisableSourceIrq(Source, Cpu) ((void)0)

volatile uint8_t g_Registers[0x100000] __attribute__((section(".mmio")));
static uint32_t s_IrqMask;
static void (*s_MacHandler)(void);
static uint32_t s_Id;
static void *s_Ctx;
static void (*s_Handler)(uint32_t, void *);

static bool Esp32EnableSourceIrq(int Source, int Cpu, int Priority, void (*Handler)(void))
{
	if (Source == 4)
	{
		s_MacHandler = Handler;
	}
	s_IrqMask |= 1U << Source;
	return true;
}

static bool BtEvtQue(uint32_t Id, void *pCtx, void (*Handler)(uint32_t, void *))
{
	s_Id = Id;
	s_Ctx = pCtx;
	s_Handler = Handler;
	return true;
}

/* Model the C6 byte source, leaving the production random callback in
 * place. A raw word read would never vary the upper access address bits. */
static bool s_Frozen = true;

static void usDelay(uint32_t Us);

#include "../../RISCV/Espressif/src/bt_ll_esp32c6.c"

static void usDelay(uint32_t Us)
{
	static uint8_t sample;

	if (!s_Frozen && Us >= 16 && (g_Registers[ESP32_LPPERI_BASE - 0x60000000U + 3] & 1))
	{
		g_Registers[ESP32_LPPERI_BASE - 0x60000000U + 8] = ++sample;
		REG32(0x600A1924U) += Us;
	}
}

int bt_bb_set_corr_thresh_le(void) { return 0; }
int bt_bb_set_le_tx_on_delay(void) { return 0; }
int bt_bb_set_max_gain(void) { return 0; }
int bt_bb_set_rx_sense(void) { return 0; }
int bt_bb_tx_cca_fifo_count(void) { return 0; }
int bt_bb_tx_cca_fifo_empty(void) { return 0; }
int bt_bb_tx_cca_fifo_read(void) { return 0; }
int bt_bb_tx_cca_fifo_reset(void) { return 0; }
int bt_bb_tx_cca_period(void) { return 0; }
int bt_bb_tx_cca_set(void) { return 0; }

extern void r_ble_hci_trans_cfg_hs(int (*)(uint8_t *, void *), void *,
								  int (*)(struct os_mbuf *, void *), void *);
extern uint8_t *r_ble_hci_trans_buf_alloc(int);
extern void r_ble_hci_trans_buf_free(uint8_t *);
extern int r_ble_hci_trans_hs_cmd_tx(uint8_t *);

static unsigned s_Received;
static unsigned s_Runs;
static uint8_t s_Reply[12];

static int Receive(uint8_t *pEvt, void *pArg)
{
	unsigned len = pEvt[1] + 2;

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

static void Count(Event_t *pEvt)
{
	s_Runs++;
}

static int Test(void)
{
	static const uint8_t reset[] = { 3, 12, 0 };
	static const uint8_t vendor[] = { 0xF3, 0xFF, 0 };
	static const uint8_t address[] = { 9, 16, 0 };
	static const uint8_t expected[] = { 0x46, 0x33, 0x22, 0x11, 0xAB, 0x02 };
	static const uint8_t params[] = {
		0x36, 0x20, 25, 0, 16, 0, 160, 0, 0, 240, 0, 0, 7,
		0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 1, 0, 0
	};
	static const uint8_t data[] = { 0x37, 0x20, 7, 0, 3, 1, 3, 2, 1, 6 };
	static const uint8_t enable[] = { 0x39, 0x20, 6, 1, 1, 0, 0, 0, 0 };
	static const uint8_t disable[] = { 0x39, 0x20, 6, 0, 1, 0, 0, 0, 0 };
	Event_t evt = { 0 };
	uint32_t old;
	uint32_t used[sizeof(s_Pool) / sizeof(s_Pool[0])];
	unsigned j;
	int i;

	REG32(ESP32_EFUSE_BASE + 0x44) = 0x11223344;
	REG32(ESP32_EFUSE_BASE + 0x48) = 0x02AB;
	if (ControllerInit() != -7 || s_IrqMask)
	{
		return 10;
	}
	s_Frozen = false;
	if (Esp32BtLlInit() || Esp32BtLlInit() || s_IrqMask != 0x90)
	{
		return 1;
	}
	r_ble_hci_trans_cfg_hs(Receive, NULL, NULL, NULL);
	if (!Command(reset, 0) || !Command(vendor, 1))
	{
		return 2;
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
		if (!Command(enable, 0) || !s_MacHandler)
		{
			return 4;
		}
		/* Drive one MAC interrupt through the installed source handler.
		 * RAM has no write-one-to-clear behavior. Check the acknowledge
		 * write, then clear the simulated status ourselves. */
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
			if (i && used[j] != __builtin_popcount(s_Pool[j].Busy))
			{
				return 8;
			}
			used[j] = __builtin_popcount(s_Pool[j].Busy);
		}
	}
	EventInit(&evt, Count, NULL);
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
	return s_Runs == 1 && !EventQueued(&evt) ? 0 : 7;
}

void _start(void)
{
	register long result __asm__("a0") = Test();
	register long exitCall __asm__("a7") = 93;

	__asm__ volatile("ecall" : "+r"(result) : "r"(exitCall) : "memory");
}
