/**-------------------------------------------------------------------------
@file	wifi_station_esp32c6.cpp

@brief	ESP32-C6 station startup and resource ownership.

@author	Hoang Nguyen Hoan
@date	Dec. 19, 2026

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

#include "coredev/system_core_clock.h"
#include "syslog.h"
#include "wifi_station_esp32c6.h"
#include "wifi_wpa_esp32c6.h"

// Resolved C6 wifi_init_config_t ABI from ESP-IDF v5.5.1 esp_wifi.h.
// Copyright 2015-2025 Espressif Systems (Shanghai) CO LTD, Apache-2.0;
// see RISCV/Espressif/LICENSE-wifi-osi.txt.
typedef struct {
	Esp32WifiOsi_t *pOsi;
	Esp32WifiCrypto_t Crypto;
	int StaticRx;
	int DynamicRx;
	int TxType;
	int StaticTx;
	int DynamicTx;
	int RxMgmtType;
	int RxMgmtCount;
	int CacheTx;
	int Csi;
	int AmpduRx;
	int AmpduTx;
	int AmsduTx;
	int Nvs;
	int Nano;
	int RxBaWindow;
	int TaskCore;
	int BeaconMax;
	int MgmtShort;
	uint64_t Features;
	bool DisconnectedPowerSave;
	int EspnowKeys;
	int HetbQueues;
	bool DumpHesigb;
	int Magic;
} WifiVendorConfig_t;

extern "C" {
extern Esp32WifiOsi_t *g_osi_funcs_p;
int esp_wifi_init_internal(const WifiVendorConfig_t *pCfg);
int esp_wifi_set_storage(int Storage);
int esp_wifi_set_mode(int Mode);
int esp_wifi_set_country_code(const char *pCountry, bool Ieee80211d);
int esp_wifi_set_ps(int PowerSave);
int esp_wifi_start(void);
int esp_wifi_stop(void);
int esp_wifi_deinit_internal(void);
}

static_assert(sizeof(Esp32WifiCrypto_t) == 44, "C6 Wi-Fi crypto ABI");
static_assert(sizeof(Esp32WifiOsi_t) == 488, "C6 Wi-Fi OS ABI");
static_assert(sizeof(WifiVendorConfig_t) == 152, "C6 Wi-Fi init ABI");
static_assert(offsetof(WifiVendorConfig_t, StaticRx) == 48, "C6 Wi-Fi init buffers ABI");
static_assert(offsetof(WifiVendorConfig_t, Features) == 120, "C6 Wi-Fi features ABI");
static_assert(offsetof(WifiVendorConfig_t, Magic) == 144, "C6 Wi-Fi init magic ABI");

static Esp32WifiOsi_t s_Osi;
static WifiVendorConfig_t s_Config;
static NetIntrfDev_t *s_pDev;
static Esp32WifiNotifyHandler_t s_Notify;
static void *s_pContext;
static Esp32WifiStationStatus_t s_Status;
static uint32_t s_MemoryBytes;
static bool s_Memory;
static bool s_Interrupt;
static bool s_Clock;
static bool s_Timer;
static bool s_Radio;
static bool s_Notification;
static bool s_Vendor;
static bool s_Crypto;
static bool s_Wpa;
static bool s_Start;
static bool s_Attached;
static bool s_Busy;
static bool s_InNotify;
static bool s_Scanning;
static bool s_Connecting;
static bool s_Disconnecting;
static int32_t s_Unsupported;

static bool Cleanup(void);

static bool InvalidContext(void)
{
	return s_Busy || s_InNotify || (s_Osi._is_from_isr && s_Osi._is_from_isr());
}

static void Unsupported(void)
{
	s_Unsupported = -600;
}

static void *UnsupportedQueue(uint32_t, uint32_t)
{
	Unsupported();
	return nullptr;
}

static void UnsupportedDelete(void *)
{
	Unsupported();
}

static int32_t UnsupportedFront(void *, void *, uint32_t)
{
	Unsupported();
	return 0;
}

static void *UnsupportedGroup(void)
{
	Unsupported();
	return nullptr;
}

static uint32_t UnsupportedBits(void *, uint32_t)
{
	Unsupported();
	return 0;
}

static uint32_t UnsupportedWait(void *, uint32_t, int, int, uint32_t)
{
	Unsupported();
	return 0;
}

static void UnsupportedRetention(void *, uint32_t, uint32_t)
{
	Unsupported();
}

static void *NoRetention(int)
{
	// wdev_mac_sleep_init checks for an installed sleep-retention link.
	// This station profile has no modem sleep or REGDMA retention list.
	return nullptr;
}

static int32_t CreateTask(void *pEntry, const char *pName, uint32_t Stack,
						  void *pArg, uint32_t Priority, void *pHandle)
{
	return Esp32WifiTaskCreate(pEntry, pName, Stack, pArg, Priority, pHandle, 0);
}

static void CompleteTable(void)
{
	s_Osi._version = 8;
	s_Osi._magic = (int32_t)0xDEADBEAFU;
	s_Osi._queue_create = UnsupportedQueue;
	s_Osi._queue_delete = UnsupportedDelete;
	s_Osi._queue_send_to_front = UnsupportedFront;
	s_Osi._event_group_create = UnsupportedGroup;
	s_Osi._event_group_delete = UnsupportedDelete;
	s_Osi._event_group_set_bits = UnsupportedBits;
	s_Osi._event_group_clear_bits = UnsupportedBits;
	s_Osi._event_group_wait_bits = UnsupportedWait;
	s_Osi._task_create = CreateTask;
	s_Osi._regdma_link_set_write_wait_content = UnsupportedRetention;
	s_Osi._sleep_retention_find_link_by_id = NoRetention;
}

static int32_t AdapterError(void)
{
	int32_t error;

	if (s_Unsupported)
	{
		return s_Unsupported;
	}
	error = Esp32WifiInterruptStatus();
	if (error)
	{
		return -100 + error;
	}
	error = Esp32WifiControlStatus();
	if (error)
	{
		return -200 + error;
	}
	error = Esp32WifiTimerStatus();
	if (error)
	{
		return -300 + error;
	}
	error = Esp32WifiRadioStatus();
	if (error)
	{
		return -400 + error;
	}
	error = Esp32WifiNotifyStatus();
	if (error)
	{
		return -500 + error;
	}
	if (s_Wpa && Esp32WifiWpaStatus())
	{
		return -700 + Esp32WifiWpaStatus();
	}

	return 0;
}

static bool Result(ESP32_WIFI_START_STAGE Stage, int32_t Error)
{
	s_Status.Stage = Stage;
	if (!Error)
	{
		Error = AdapterError();
	}
	if (Error)
	{
		s_Status.Error = Error;
		SysLogPrintf(SysLogGet(), "Wi-Fi startup stage=%u error=%ld\r\n",
					 (unsigned)Stage, (long)Error);
		return false;
	}
	return true;
}

static bool SetupFailure(ESP32_WIFI_START_STAGE Stage, int32_t Error)
{
	Result(Stage, Error);
	Cleanup();
	s_Busy = false;
	return false;
}

static bool CleanupFailure(int32_t Error)
{
	s_Status.CleanupError = Error;
	SysLogPrintf(SysLogGet(), "Wi-Fi cleanup error=%ld; resources retained\r\n", (long)Error);
	return false;
}

static void Notify(int32_t Event, const void *pData, size_t Size, void *)
{
	if (!s_Status.bReady || !s_Attached)
	{
		return;
	}
	s_InNotify = true;
	if (Event == ESP32_WIFI_EVT_CONNECTED)
	{
		s_Connecting = false;
		Esp32WifiLink(s_pDev, true);
	}
	else if (Event == ESP32_WIFI_EVT_DISCONNECTED || Event == ESP32_WIFI_EVT_STA_STOP)
	{
		s_Connecting = false;
		s_Disconnecting = false;
		Esp32WifiLink(s_pDev, false);
	}
	else if (Event == ESP32_WIFI_EVT_SCAN_DONE)
	{
		s_Scanning = false;
	}
	if (s_Notify)
	{
		s_Notify(Event, pData, Size, s_pContext);
	}
	s_InNotify = false;
}

static bool Cleanup(void)
{
	int result;

	s_Status.bReady = false;
	s_Status.CleanupError = 0;
	if (s_Attached)
	{
		Esp32WifiLink(s_pDev, false);
	}
	if (s_Start)
	{
		result = esp_wifi_stop();
		if (result && result != 0x3002)
		{
			return CleanupFailure(result);
		}
		s_Start = false;
		s_Scanning = false;
		s_Connecting = false;
		s_Disconnecting = false;
	}
	if (s_Attached)
	{
		if (!Esp32WifiDetach(s_pDev))
		{
			return CleanupFailure(-4);
		}
		s_Attached = false;
	}
	if (s_Vendor)
	{
		if (s_Wpa)
		{
			result = Esp32WifiWpaShutdown();
			if (result)
			{
				return CleanupFailure(result);
			}
			s_Wpa = false;
		}
		result = esp_wifi_deinit_internal();
		if (result && result != 0x3001)
		{
			return CleanupFailure(result);
		}
		s_Vendor = false;
	}
	if (s_Crypto)
	{
		Esp32WifiCryptoShutdown();
		s_Crypto = false;
	}
	if (s_Notification)
	{
		if (!Esp32WifiNotifyShutdown())
		{
			return CleanupFailure(-6);
		}
		s_Notification = false;
	}
	if (s_Timer)
	{
		if (!Esp32WifiTimerShutdown())
		{
			return CleanupFailure(-5);
		}
		s_Timer = false;
	}
	if (s_Radio)
	{
		Esp32WifiRadioShutdown();
		s_Radio = false;
	}
	if (s_Interrupt)
	{
		Esp32WifiInterruptShutdown();
		s_Interrupt = false;
	}
	if (s_Clock)
	{
		SystemLowFreqClockDisable();
		s_Clock = false;
	}
	if (s_Memory && s_Osi._get_free_heap_size() != s_MemoryBytes)
	{
		return CleanupFailure(-7);
	}
	s_Memory = false;
	s_pDev = nullptr;
	s_Notify = nullptr;
	s_pContext = nullptr;
	s_Status.bOwned = false;

	return true;
}

static void PowerOff(DevIntrf_t *pDev)
{
	if (s_pDev && pDev == &s_pDev->DevIntrf)
	{
		Esp32WifiStationShutdown(s_pDev);
	}
}

bool Esp32WifiStationShutdown(NetIntrfDev_t *pDev)
{
	bool result;

	if (!pDev || pDev != s_pDev || InvalidContext())
	{
		return false;
	}
	s_Busy = true;
	result = Cleanup();
	s_Busy = false;

	return result;
}

bool Esp32WifiStationInit(NetIntrfDev_t *pDev, const Esp32WifiStationCfg_t *pCfg)
{
	const Esp32WifiCrypto_t *crypto;
	uint32_t i;

	if (s_pDev || InvalidContext())
	{
		return false;
	}
	s_Status = { ESP32_WIFI_START_CONFIG, 0, 0, false, false };
	crypto = pCfg ? pCfg->pCrypto : nullptr;
	if (!pDev || pDev->DevIntrf.pDevData || !pCfg || !pCfg->pTimerCfg ||
		(crypto && (crypto->Size != sizeof(*crypto) || crypto->Version != 1 ||
		!crypto->HmacSha256 || !crypto->Pbkdf2Sha1 || !crypto->AesEncrypt ||
		!crypto->AesDecrypt || !crypto->Omac || !crypto->CcmpDecrypt ||
		!crypto->CcmpEncrypt || !crypto->Gmac || !crypto->Sha256)) ||
		!pCfg->Country[0] || !pCfg->Country[1] || pCfg->Country[2] ||
		(g_osi_funcs_p && g_osi_funcs_p != &s_Osi))
	{
		Result(ESP32_WIFI_START_CONFIG, 0x102);
		return false;
	}
	s_Busy = true;
	s_Unsupported = 0;
	s_pDev = pDev;
	s_Status.bOwned = true;
	s_Notify = pCfg->Notify;
	s_pContext = pCfg->pContext;
	if (!Esp32WifiMemoryInit(&s_Osi, pCfg->pPools, pCfg->PoolCount))
	{
		return SetupFailure(ESP32_WIFI_START_MEMORY, -1);
	}
	s_Memory = true;
	s_MemoryBytes = 0;
	for (i = 0; i < pCfg->PoolCount; i++)
	{
		s_MemoryBytes += pCfg->pPools[i].BlockSize * pCfg->pPools[i].Count;
	}
	if (!Esp32WifiInterruptInit(&s_Osi))
	{
		return SetupFailure(ESP32_WIFI_START_INTERRUPT, -1);
	}
	s_Interrupt = true;
	if (!Esp32WifiSystemInit(&s_Osi) || !Esp32WifiLogInit(&s_Osi))
	{
		return SetupFailure(ESP32_WIFI_START_SYSTEM, -1);
	}
	if (!s_Osi._slowclk_cal_get() || !SystemLowFreqClockEnable())
	{
		return SetupFailure(ESP32_WIFI_START_CLOCK, -2);
	}
	s_Clock = true;
	if (!Esp32WifiEventInit(&s_Osi))
	{
		return SetupFailure(ESP32_WIFI_START_EVENT, -1);
	}
	if (!Esp32WifiControlInit(&s_Osi))
	{
		return SetupFailure(ESP32_WIFI_START_CONTROL, -1);
	}
	if (!Esp32WifiTimerInit(&s_Osi, pCfg->pTimerCfg))
	{
		return SetupFailure(ESP32_WIFI_START_TIMER, -1);
	}
	s_Timer = true;
	if (!Esp32WifiRadioInit(&s_Osi))
	{
		return SetupFailure(ESP32_WIFI_START_RADIO, -1);
	}
	s_Radio = true;
	if (!Esp32WifiNotifyInit(&s_Osi, Notify, nullptr))
	{
		return SetupFailure(ESP32_WIFI_START_NOTIFY, -1);
	}
	s_Notification = true;
	CompleteTable();
	// Initial bounded station profile: static RX/TX buffers and finite dynamic
	// RX allocations from the caller's pools. Disable aggregation, optional
	// features, vendor NVS and disconnected power save. No hidden heap budget.
	s_Config = {};
	s_Config.pOsi = &s_Osi;
	if (crypto)
	{
		s_Config.Crypto = *crypto;
	}
	else
	{
		if (!Esp32WifiCryptoInit(&s_Config.Crypto, &s_Osi))
		{
			return SetupFailure(ESP32_WIFI_START_CRYPTO, -8);
		}
		s_Crypto = true;
	}
	s_Config.StaticRx = 4;
	s_Config.DynamicRx = 8;
	s_Config.StaticTx = 4;
	s_Config.RxMgmtCount = 5;
	s_Config.RxBaWindow = 6;
	s_Config.BeaconMax = 752;
	s_Config.MgmtShort = 8;
	s_Config.HetbQueues = 1;
	s_Config.Magic = 0x1F2F3F4F;
	s_Vendor = true;
	if (!Result(ESP32_WIFI_START_VENDOR, esp_wifi_init_internal(&s_Config)))
	{
		Cleanup();
		s_Busy = false;
		return false;
	}
	s_Wpa = true;
	if (!Result(ESP32_WIFI_START_SUPPLICANT, Esp32WifiWpaInit(&s_Osi, &s_Config.Crypto)) ||
		!Result(ESP32_WIFI_START_STORAGE, esp_wifi_set_storage(1)) ||
		!Result(ESP32_WIFI_START_MODE, esp_wifi_set_mode(1)) ||
		!Result(ESP32_WIFI_START_COUNTRY, esp_wifi_set_country_code(pCfg->Country, true)) ||
		!Result(ESP32_WIFI_START_POWER, esp_wifi_set_ps(0)))
	{
		Cleanup();
		s_Busy = false;
		return false;
	}
	s_Start = true;
	if (!Result(ESP32_WIFI_START_RADIO_START, esp_wifi_start()))
	{
		Cleanup();
		s_Busy = false;
		return false;
	}
	if (!Esp32WifiAttach(pDev, pCfg->EvtCB))
	{
		return SetupFailure(ESP32_WIFI_START_ATTACH, -3);
	}
	s_Attached = true;
	pDev->DevIntrf.PowerOff = PowerOff;
	if (!Result(ESP32_WIFI_START_ATTACH, 0))
	{
		Cleanup();
		s_Busy = false;
		return false;
	}
	s_Status.Stage = ESP32_WIFI_START_READY;
	s_Status.bReady = true;
	s_Busy = false;

	return true;
}

Esp32WifiStationStatus_t Esp32WifiStationStatus(void)
{
	int32_t error;

	if (s_Status.bReady && !InvalidContext())
	{
		error = AdapterError();
		if (error && !s_Status.Error)
		{
			Result(ESP32_WIFI_START_READY, error);
		}
	}
	return s_Status;
}

static bool CommandReady(NetIntrfDev_t *pDev)
{
	return pDev && pDev == s_pDev && s_Status.bReady && !InvalidContext() && !AdapterError();
}

static int CommandResult(const char *pName, int Error)
{
	s_Busy = false;
	if (!Error)
	{
		Error = AdapterError();
	}
	if (Error)
	{
		SysLogPrintf(SysLogGet(), "Wi-Fi %s error=%d\r\n", pName, Error);
	}
	return Error;
}

int Esp32WifiStationConnect(NetIntrfDev_t *pDev, const Esp32WifiNetworkCfg_t *pCfg)
{
	int result;

	if (!CommandReady(pDev) || s_Scanning || s_Connecting || s_Disconnecting || NetIntrfLinkUp(pDev))
	{
		return -1;
	}
	s_Busy = true;
	result = Esp32WifiRequestConnect(pCfg);
	s_Connecting = result == 0;
	return CommandResult("connect", result);
}

int Esp32WifiStationDisconnect(NetIntrfDev_t *pDev)
{
	int result;

	if (!CommandReady(pDev) || s_Disconnecting)
	{
		return -1;
	}
	if (!s_Connecting && !NetIntrfLinkUp(pDev))
	{
		return 0;
	}
	s_Busy = true;
	result = Esp32WifiRequestDisconnect();
	s_Disconnecting = result == 0;
	return CommandResult("disconnect", result);
}

int Esp32WifiStationScan(NetIntrfDev_t *pDev)
{
	int result;

	if (!CommandReady(pDev) || s_Scanning || s_Connecting || s_Disconnecting)
	{
		return -1;
	}
	s_Busy = true;
	result = Esp32WifiRequestScan();
	s_Scanning = result == 0;
	return CommandResult("scan", result);
}

int Esp32WifiStationScanResults(NetIntrfDev_t *pDev, Esp32WifiAccessPoint_t *pRecords, uint16_t *pCount)
{
	int result;

	if (!CommandReady(pDev) || s_Scanning)
	{
		return -1;
	}
	s_Busy = true;
	result = Esp32WifiRequestScanResults(pRecords, pCount);
	return CommandResult("scan results", result);
}
