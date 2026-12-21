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

static uint32_t s_Registers[64];
#undef ESP32_EFUSE_BASE
#define ESP32_EFUSE_BASE ((uintptr_t)&s_Registers[0])
#define IRQ_PRIO_LOW 2
#include "../../RISCV/Espressif/src/phy_esp32.cpp"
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
static bool s_RfOpen;
static bool s_Modem;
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
	assert(s_Hf == 1 && !s_Enabled && !s_Irq && !s_RfOpen && !s_Modem);
	s_Hf--;
}

McuOsc_t g_McuOsc = {
	.CoreOsc = { .Type = OSC_TYPE_XTAL, .Freq = 40000000, .Accuracy = 30, .LoadCap = 0 },
	.LowPwrOsc = { .Type = OSC_TYPE_RC, .Freq = 136000, .Accuracy = 5000, .LoadCap = 0 },
	.bUSBClk = false,
	.DcDc = 0,
	.CoreFreq = 0,
};

// The System Core keeps the radio domain registers, checked by the host
// startup clock test. Here only the order of the calls is checked.
void Esp32ModemClockEnable(void)
{
	assert(s_Hf == 1 && !s_Modem);
	s_Modem = true;
}

void Esp32ModemClockDisable(void)
{
	assert(s_Modem && !s_Enabled && !s_Irq && !s_RfOpen);
	s_Modem = false;
}

// SYSTIMER unit 0 model, 16 counts per microsecond
static uint64_t s_SysTimer;

uint64_t Esp32SysTimerCount(void)
{
	return s_SysTimer;
}

void esp_rom_delay_us(uint32_t) {}
void phy_init_param_set(uint8_t) {}
void phy_bbpll_en_usb(bool) {}
void ble_base_funcs_reset(void) {}
void ble_42_adv_funcs_reset(void) {}
void ble_ext_adv_funcs_reset(void) {}
static unsigned s_ScanTables;
static unsigned s_LinkTables;
void ble_scan_funcs_reset(void) { s_ScanTables++; }
void ble_ext_scan_funcs_reset(void) { s_ScanTables++; }
void ble_enc_funcs_reset(void) { s_LinkTables++; }
void ble_init_funcs_reset(void) { s_LinkTables++; }
void ble_con_funcs_reset(void) { s_LinkTables++; }
void ble_txpwr_set_inter(uint8_t, uint8_t, uint8_t) {}

int register_chipv7_phy(const uint8_t *, Esp32PhyCalibration_t *pCal, int Mode)
{
	assert(s_Hf && s_Initialized && !s_Enabled && Mode == 2);
	assert(pCal->Mac[0] == 0x12 && pCal->Mac[5] == 0x10);
	if (s_Failure == 2)
	{
		return 42;
	}
	s_RfOpen = true;
	return 1;
}

void phy_close_rf(void)
{
	assert(s_RfOpen);
	s_RfOpen = false;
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
	assert(s_Hf && s_Modem && !s_Enabled && !s_RfOpen);
}

int btdm_osi_funcs_register(void *pApi)
{
	s_Api = (BtOsi_t *)pApi;
	assert(s_Api->_magic == 0xFADEBEAD && s_Api->_version == 0x1000A);
	return 0;
}

bool btdm_lpclk_select_src(uint32_t Source)
{
	assert(s_Modem);
	return Source == 0;
}

bool btdm_lpclk_set_div(uint32_t Div)
{
	assert(s_Modem);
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
		assert(s_RfOpen);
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

	assert(pCfg->adv_en && !pCfg->sleep_mode);
	// Links bring the connection and encryption features together; the
	// activity count covers advertising, scanning and every link.
	assert(pCfg->connect_en == s_Link && pCfg->enc_en == s_Link && pCfg->scan_en == s_Scan);
	assert(pCfg->ble_max_act == s_Activities && pCfg->ble_max_act >= 1U + s_Scan + s_Link);
	s_Api->_btdm_rom_table_ready();
	assert(s_ScanTables == (s_Scan ? 2U : 0U) && s_LinkTables == (s_Link ? 3U : 0U));
	s_ScanTables = 0;
	s_LinkTables = 0;
	assert(pCfg->ble_50_feat_supp && pCfg->hci_tl_type == 1);
	if (s_Failure == 3)
	{
		return -33;
	}
	PHY_MAC_LOW = 0x34567810;
	PHY_MAC_HIGH = 0x1234;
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
	assert(s_RfOpen && Mode == 1);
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

	assert(!s_Hf && !s_Irq && !s_Enabled && !s_Modem);
	for (i = 2; i <= 3; i++)
	{
		s_Failure = i;
		assert(!Esp32C3ControllerStart(1, false, false));
		assert(BtHciCtlrErrorValueGet() == (i == 2 ? 42 : -33));
		assert(!s_Hf && !s_Irq && !s_Enabled && !s_Modem);
	}
	// The time keeps its rate across gaps longer than a 32-bit cycle count.
	s_SysTimer = 16ULL * 30000000U;
	assert(s_Api->_get_time_us() == 30000000);
	s_SysTimer = 16ULL * 3600000000ULL + 15U;
	assert(s_Api->_get_time_us() == 3600000000LL);
	s_Failure = 0;
	// No activity and more than the controller's limit are refused before
	// any resource is taken.
	assert(!Esp32C3ControllerStart(0, false, false));
	assert(BtHciCtlrErrorGet() == BT_HCI_CTLR_ERROR_CFG_SET);
	assert(!Esp32C3ControllerStart(11, true, true));
	assert(BtHciCtlrErrorGet() == BT_HCI_CTLR_ERROR_CFG_SET && BtHciCtlrErrorValueGet() == 11);
	assert(!s_Hf && !s_Irq && !s_Enabled && !s_Modem);
	// A peripheral with two links and a central that also scans: the
	// feature tables and the configuration follow the request, and stop
	// releases everything.
	assert(Esp32C3ControllerStart(3, true, false));
	assert(s_Enabled && s_Hf == 1 && s_Modem && s_RfOpen);
	Esp32C3ControllerStop();
	assert(!s_Hf && !s_Irq && !s_Enabled && !s_Modem && !s_RfOpen);
	assert(Esp32C3ControllerStart(4, true, true));
	Esp32C3ControllerStop();
	assert(!s_Hf && !s_Irq && !s_Enabled && !s_Modem && !s_RfOpen);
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
	assert(!s_Hf && !s_Enabled && !s_Irq && !s_RfOpen && !s_Modem);
}

void TestC3DispatchOrder(void)
{
	uint8_t data[1] = { 0 };
	BtMsg_t msg = { 13, data };
	auto recycle = s_Platform.Recycle;
	auto offload = s_Platform.Offload;
	unsigned before = s_Schedules;

	s_Platform.Recycle = [](BtMsg_t *p) { assert(p->Signal == 13); };
	s_Platform.Offload = [](uint8_t, void *p) {
		uint8_t *step = (uint8_t *)p;
		assert(s_Schedules == s_BeforeIrq + *step);
		(*step)++;
	};
	s_BeforeIrq = before;
	assert(s_Api->_queue_send(s_Queue, &msg, 0));
	assert(s_Api->_queue_send(s_Queue, &msg, 0));
	s_Api->_semphr_give(s_Work);
	Esp32C3ControllerProcess();
	assert(data[0] == 2 && s_Schedules == before + 2);
	s_Platform.Recycle = recycle;
	s_Platform.Offload = offload;
}
