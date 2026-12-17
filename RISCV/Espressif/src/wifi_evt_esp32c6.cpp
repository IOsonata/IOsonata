/**-------------------------------------------------------------------------
@file	wifi_evt_esp32c6.cpp

@brief	ESP32-C6 Wi-Fi archive callbacks and foreground event processing.

@author	Hoang Nguyen Hoan
@date	Dec. 17, 2026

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

#include "wifi_osi_esp32c6.h"

// libpp.a c1f74dcf9151ae21b7a3850b90952796a2806358. These symbols
// and message IDs are private to this pinned archive, not a generic Wi-Fi API.
extern "C" {
extern Esp32WifiOsi_t *g_osi_funcs_p;
extern void *xphyQueue;
extern void *s_wifi_queue;
extern void *pp_task_hdl;
extern void *s_pp_task_create_sem;
extern void *s_pp_task_del_sem;
extern void *g_intr_lock_mux;
extern volatile uint8_t pp_sig_cnt[36];
extern void (*g_net80211_tx_func)(void);
extern void (*g_config_func)(void *);
extern void (*g_timer_func)(void *);
void ppTask(void *);
void ppProcessTxQ(uint8_t Queue);
void ppProcTxDone(bool bSuccess);
void ppRxPkt(void);
void ppResortTxAMPDU(uint8_t Queue);
void ppProcessRxPktHdr(void *pHeader);
void pp_timer_do_process(void *pTimer);
void lmacProcessTxTimeout(void);
void lmacProcessTxComplete(void);
void lmacProcessCollisions_task(void);
void wdevProcessRxSucDataAll(void);
void pm_on_beacon_rx(int A, int B, int C, int D);
void pm_on_tbtt(uint32_t Arg);
void pm_on_tsf_timer(uint32_t Arg);
void pm_on_mac_modem_beacon_miss(uint32_t Arg);
void wdevProcessModemStateRxBeacon(uint32_t Arg);
void wifi_process_bsscolor_collision(void);
void bss_color_clear_collision_detection(void);
void wifi_gpio_debug(int Id, int Value);
void wifi_log(int Level, int Mask, int Count, const char *pFormat, ...);
void pp_default_event_handler(uint32_t Event, uint32_t Arg);
}

typedef struct {
	uint32_t Id;
	uint32_t Arg;
} WifiMessage_t;

// pp_create_task requests 200 entries, each containing two RV32 words.
#define WIFI_MESSAGE_COUNT 200

static_assert(sizeof(WifiMessage_t) == 8, "C6 Wi-Fi message ABI");
static_assert(offsetof(Esp32WifiOsi_t, _wifi_int_disable) == 40, "C6 Wi-Fi lock ABI");
static_assert(offsetof(Esp32WifiOsi_t, _queue_recv) == 116, "C6 Wi-Fi queue ABI");
static_assert(offsetof(Esp32WifiOsi_t, _wifi_delete_queue) == 380, "C6 Wi-Fi queue ABI");

static bool s_Active;
static bool s_Stop;

int Esp32WifiTaskCreate(void *pEntry, const char *, uint32_t,
					   void *, uint32_t, void *pHandle, uint32_t)
{
	void **handle = (void **)pHandle;

	if (pEntry != (void *)ppTask || !handle || s_Active)
	{
		return 0;
	}

	// ppTask has no one-time radio setup. Its only action before receiving
	// messages is to acknowledge creation to pp_create_task.
	s_Stop = false;
	s_Active = true;
	*handle = &s_Active;
	g_osi_funcs_p->_semphr_give(s_pp_task_create_sem);

	return 1;
}

void Esp32WifiTaskDelete(void *pHandle)
{
	if (!pHandle || pHandle == &s_Active)
	{
		s_Active = false;
		s_Stop = false;
	}
}

static void WifiDispatch(const WifiMessage_t *pMsg)
{
	uint32_t state;

	// pp_post updates these same counters from the MAC ISR and foreground.
	// Preserve the archive's lock around this single read/modify/write;
	// the handler itself runs after that lock has been released.
	// Message 13 carries an RX header and is never counted by pp_post.
	if (pMsg->Id < sizeof(pp_sig_cnt) && pMsg->Id != 13)
	{
		state = g_osi_funcs_p->_wifi_int_disable(g_intr_lock_mux);
		pp_sig_cnt[pMsg->Id] = pp_sig_cnt[pMsg->Id] - 1;
		g_osi_funcs_p->_wifi_int_restore(g_intr_lock_mux, state);
	}

	switch (pMsg->Id)
	{
		case 0:
		case 1:
		case 2:
		case 3:
		case 4:
			ppProcessTxQ(pMsg->Id);
			break;
		case 5:
			g_net80211_tx_func();
			break;
		case 6:
			if (g_config_func)
			{
				g_config_func((void *)pMsg->Arg);
			}
			break;
		case 7:
			if (g_timer_func)
			{
				g_timer_func((void *)pMsg->Arg);
			}
			break;
		case 8:
			pp_timer_do_process((void *)pMsg->Arg);
			break;
		case 13:
			ppProcessRxPktHdr((void *)pMsg->Arg);
			break;
		case 14:
			wifi_log(6, 2048, 1, "wifi assert: %d", pMsg->Arg);
			while (1)
			{
			}
			break;
		case 15:
			s_Stop = true;
			break;
		case 16:
			ppProcTxDone(true);
			break;
		case 17:
			ppRxPkt();
			break;
		case 18:
			ppResortTxAMPDU(pMsg->Arg);
			break;
		case 19:
		case 20:
		case 21:
			break;
		case 22:
			lmacProcessTxTimeout();
			wifi_gpio_debug(10, 4);
			break;
		case 23:
			lmacProcessTxComplete();
			break;
		case 24:
			lmacProcessCollisions_task();
			wifi_gpio_debug(10, 4);
			break;
		case 25:
			wdevProcessRxSucDataAll();
			break;
		case 26:
			pm_on_tbtt(pMsg->Arg);
			break;
		case 27:
			pm_on_tsf_timer(pMsg->Arg);
			break;
		case 29:
			pm_on_beacon_rx(0, 0, 0, 1);
			break;
		case 30:
			wifi_process_bsscolor_collision();
			bss_color_clear_collision_detection();
			break;
		case 31:
			pm_on_mac_modem_beacon_miss(pMsg->Arg);
			break;
		case 32:
			wdevProcessModemStateRxBeacon(pMsg->Arg);
			break;
		default:
			pp_default_event_handler(pMsg->Id, pMsg->Arg);
			break;
	}
}

bool Esp32WifiProcess(void)
{
	WifiMessage_t msg;
	uint32_t count;
	uint32_t i;

	if (!s_Active)
	{
		return false;
	}
	count = g_osi_funcs_p->_queue_msg_waiting(xphyQueue);
	if (count > WIFI_MESSAGE_COUNT)
	{
		count = WIFI_MESSAGE_COUNT;
	}
	for (i = 0; i < count; i++)
	{
		if (g_osi_funcs_p->_queue_recv(xphyQueue, &msg, 0) != 1)
		{
			break;
		}
		WifiDispatch(&msg);
	}

	if (g_osi_funcs_p->_queue_msg_waiting(xphyQueue))
	{
		return true;
	}
	if (s_Stop)
	{
		// ppTask drains messages already queued after the stop request before
		// releasing the queue and acknowledging pp_delete_task.
		if (s_pp_task_del_sem)
		{
			g_osi_funcs_p->_semphr_give(s_pp_task_del_sem);
		}
		g_osi_funcs_p->_wifi_delete_queue(s_wifi_queue);
		pp_task_hdl = nullptr;
		s_wifi_queue = nullptr;
		g_osi_funcs_p->_task_delete(nullptr);
	}

	return false;
}
