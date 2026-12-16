/**-------------------------------------------------------------------------
@file	c3_controller_test.cpp

@brief	ESP32-C3 controller startup with simulated radio and ROM callbacks.

@author	Hoang Nguyen Hoan
@date	Dec. 16, 2026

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
#include <cassert>
#include "esp32xx.h"

static uint32_t s_Registers[256];
#undef ESP32_SYSCON_BASE
#undef ESP32_LP_MGNT_BASE
#undef ESP32_EFUSE_BASE
#undef ESP32_SYSTEM_BASE
#define ESP32_SYSCON_BASE ((uintptr_t)&s_Registers[0])
#define ESP32_LP_MGNT_BASE ((uintptr_t)&s_Registers[64])
#define ESP32_EFUSE_BASE ((uintptr_t)&s_Registers[128])
#define ESP32_SYSTEM_BASE ((uintptr_t)&s_Registers[192])
#define IRQ_PRIO_LOW 2
#include "../../RISCV/Espressif/src/bt_phy_esp32.cpp"
#include "../../RISCV/Espressif/src/bt_osi_esp32c3.cpp"

static BtPlatform_t s_Platform;
static BtIp_t s_Ip;
BtPlatform_t *r_plf_funcs_p = &s_Platform;
BtIp_t *r_ip_funcs_p = &s_Ip;
static BtOsi_t *s_Api;
static Esp32IrqHandler s_Irq;
static void *s_Ack;
static void *s_Work;
static void *s_Queue;
static void *s_Handle;
static bool s_Enabled;
static bool s_Calibrated;
static int s_Hf;
static unsigned s_Schedules;
static unsigned s_BeforeIrq;
static int s_Failure = 1;

bool SystemHighFreqClockEnable(void)
{
	assert(!s_Hf);
	s_Hf++;
	return true;
}

void SystemHighFreqClockDisable(void)
{
	assert(s_Hf == 1 && !s_Enabled && !s_Irq && !s_Calibrated);
	s_Hf--;
}

uint32_t SystemCoreClockGet(void)
{
	return 160000000;
}

uint32_t IOsonataRiscvCycle32(void)
{
	return 0;
}

void esp_rom_delay_us(uint32_t) {}
void phy_init_param_set(uint8_t) {}
void phy_bbpll_en_usb(bool) {}
void ble_base_funcs_reset(void) {}
void ble_42_adv_funcs_reset(void) {}
void ble_ext_adv_funcs_reset(void) {}
void ble_txpwr_set_inter(uint8_t, uint8_t, uint8_t) {}

int register_chipv7_phy(const uint8_t *, Esp32PhyCalibration_t *pCal, int Mode)
{
	assert(s_Hf && s_Initialized && !s_Enabled && Mode == 2);
	assert(pCal->Mac[0] == 0x12 && pCal->Mac[5] == 0x10);
	if (s_Failure == 2)
	{
		return 42;
	}
	s_Calibrated = true;
	return 1;
}

void phy_close_rf(void)
{
	assert(s_Calibrated);
	s_Calibrated = false;
}

bool Esp32EnableSourceIrq(uint32_t Source, uint32_t Cpu, uint32_t, Esp32IrqHandler Handler)
{
	assert(Source == 8 && Cpu == 16 && !s_Irq);
	s_Irq = Handler;
	return true;
}

void Esp32DisableSourceIrq(uint32_t Source, uint32_t Cpu)
{
	assert(Source == 8 && Cpu == 16 && s_Irq);
	s_Irq = nullptr;
}

void btdm_controller_rom_data_init(void)
{
	assert(s_Hf && !s_Enabled && !s_Calibrated);
	assert((MODEM_RESET & BT_RESET_MASK) == 0);
	assert((MODEM_CLOCK & BT_CLOCK_MASK) == BT_CLOCK_MASK);
}

int btdm_osi_funcs_register(void *pApi)
{
	s_Api = (BtOsi_t *)pApi;
	assert(s_Api->_magic == 0xFADEBEAD && s_Api->_version == 0x1000A);
	return 0;
}

bool btdm_lpclk_select_src(uint32_t Source)
{
	BT_LP_SOURCE = 1U << 24;
	return Source == 0;
}

bool btdm_lpclk_set_div(uint32_t Div)
{
	BT_LP_DIV = Div;
	return Div == 40;
}

static void Interrupt(void *)
{
	assert(s_Api->_is_in_isr());
	s_Api->_semphr_give_from_isr(s_Work, nullptr);
}

static void Transition(uint32_t Signal)
{
	BtMsg_t msg = { Signal, nullptr };

	assert(s_Api->_queue_send(s_Queue, &msg, 0));
	s_Api->_semphr_give(s_Work);
	assert(s_Api->_semphr_take(s_Ack, UINT32_MAX));
}

void btdm_controller_task(void *)
{
	BtMsg_t msg;

	assert(s_Api->_semphr_take(s_Work, UINT32_MAX));
	assert(s_Api->_queue_recv(s_Queue, &msg, 0));
	if (msg.Signal == 7)
	{
		assert(s_Api->_semphr_create(1, 1));
		assert(!s_Api->_interrupt_alloc(0, 8, Interrupt, nullptr, &s_Handle));
	}
	else if (msg.Signal == 9)
	{
		assert(s_Calibrated);
		s_Enabled = true;
	}
	else
	{
		assert(msg.Signal == 8);
		s_Enabled = false;
	}
	assert(s_Api->_semphr_give(s_Ack));
	assert(!s_Api->_semphr_take(s_Work, UINT32_MAX));
}

int btdm_controller_init(BtConfig_t *pCfg)
{
	void *handle = nullptr;
	uint8_t mac[6];

	assert(pCfg->adv_en && !pCfg->connect_en && !pCfg->sleep_mode);
	assert(pCfg->ble_50_feat_supp && pCfg->hci_tl_type == 1);
	if (s_Failure == 3)
	{
		return -33;
	}
	EFUSE_MAC_LOW = 0x34567810;
	EFUSE_MAC_HIGH = 0x1234;
	assert(!s_Api->_read_efuse_mac(mac) && mac[0] == 0x12 && mac[5] == 0x12);
	s_Ack = s_Api->_semphr_create(1, 0);
	s_Queue = s_Api->_queue_create(5, sizeof(BtMsg_t));
	s_Work = s_Api->_semphr_create(1, 0);
	assert(s_Api->_semphr_create(1, 1));
	assert(s_Api->_task_create((void *)btdm_controller_task, nullptr, 0, nullptr, 0, &handle, 0));
	Transition(7);
	return 0;
}

void btdm_controller_deinit(void)
{
	Transition(8);
	assert(!s_Api->_interrupt_free(s_Handle));
}

void sdk_config_extend_set_pll_track(bool Enable)
{
	assert(!Enable);
}

int btdm_controller_enable(int Mode)
{
	assert(s_Calibrated && Mode == 1);
	if (s_Failure == 1)
	{
		return -11;
	}
	Transition(9);
	return 0;
}

bool btdm_controller_is_enabled(void)
{
	return s_Enabled;
}

void rw_schedule(void)
{
	assert(s_Enabled && !s_Isr);
	s_Schedules++;
}

void TestC3ColdStart(void)
{
	unsigned i;

	assert(!s_Hf && !s_Irq && !s_Enabled);
	MODEM_CLOCK = 0x80000001;
	MODEM_RESET = 0x3E09;
	RTC_MODEM_POWER = BT_POWER_MASK;
	RTC_MODEM_ISO = BT_ISO_MASK;
	BT_LP_DIV = 255;
	BT_LP_SOURCE = 1U << 25;
	for (i = 2; i <= 3; i++)
	{
		s_Failure = i;
		assert(!Esp32C3ControllerStart());
		assert(BtHciCtlrErrorValueGet() == (i == 2 ? 42 : -33));
		assert(!s_Hf && !s_Irq && !s_Enabled);
		assert(MODEM_CLOCK == 0x80000001 && MODEM_RESET == 0x3E09);
		assert(RTC_MODEM_POWER == BT_POWER_MASK && RTC_MODEM_ISO == BT_ISO_MASK);
		assert(BT_LP_DIV == 255 && BT_LP_SOURCE == (1U << 25));
	}
	s_Enabled = true;
	assert(Esp32C3ControllerStart());
	Esp32C3ControllerStop();
	assert(!s_Hf && s_Enabled);
	s_Enabled = false;
	s_Failure = 0;
}

void TestC3Command(void (*Handler)(void))
{
	BtMsg_t msg = { 2, nullptr };

	s_Ip.HciPacket = Handler;
	s_Platform.Recycle = [](BtMsg_t *p) { assert(p->Signal == 2); };
	assert(s_Api->_queue_send(s_Queue, &msg, 0));
	assert(s_Api->_semphr_give(s_Work));
}

void TestC3Irq(bool Run)
{
	if (Run)
	{
		assert(s_Irq && s_Schedules);
		s_BeforeIrq = s_Schedules;
		s_Irq();
		s_Irq();
		assert(s_Schedules == s_BeforeIrq);
	}
	else
	{
		assert(s_Schedules == s_BeforeIrq + 1);
	}
}

void TestC3Stopped(void)
{
	assert(!s_Hf && !s_Enabled && !s_Irq && !s_Calibrated);
}
