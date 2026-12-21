/**-------------------------------------------------------------------------
@file	wifi_ctrl_esp32c6.cpp

@brief	ESP32-C6 Wi-Fi foreground control and standalone callbacks.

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

#include "wifi_osi_esp32c6.h"

// Vendor API/global/list locks are used by the single foreground owner.
// These are fixed records for the archive's lock callbacks, not RTOS locks.
// MAC interrupt synchronization remains in the separate interrupt adapter.
typedef struct {
	uint32_t Depth;
	bool Used;
} WifiControlLock_t;

static const unsigned WIFI_CONTROL_LOCK_COUNT = 16;
static const int WIFI_NOT_SUPPORTED = 0x106;
static WifiControlLock_t s_Locks[WIFI_CONTROL_LOCK_COUNT];
static bool (*s_IsFromIsr)(void);
static int32_t s_Status = -1;

static_assert(offsetof(Esp32WifiOsi_t, _mutex_create) == 72, "C6 Wi-Fi lock ABI");
static_assert(offsetof(Esp32WifiOsi_t, _nvs_open) == 292, "C6 Wi-Fi storage ABI");
static_assert(offsetof(Esp32WifiOsi_t, _coex_init) == 384, "C6 Wi-Fi coex ABI");
static_assert(offsetof(Esp32WifiOsi_t, _coex_schm_get_phase_by_idx) == 480,
			  "C6 Wi-Fi coex ABI");

static void WifiControlFault(int32_t Status)
{
	if (s_Status == 0)
	{
		s_Status = Status;
	}
}

static bool WifiControlForeground(void)
{
	if (s_IsFromIsr == nullptr || s_IsFromIsr())
	{
		WifiControlFault(-2);
		return false;
	}

	return true;
}

static WifiControlLock_t *WifiControlLock(void *pHandle)
{
	unsigned i;

	for (i = 0; i < WIFI_CONTROL_LOCK_COUNT; i++)
	{
		if (pHandle == &s_Locks[i] && s_Locks[i].Used)
		{
			return &s_Locks[i];
		}
	}
	WifiControlFault(-2);

	return nullptr;
}

static void *WifiMutexCreate(void)
{
	unsigned i;

	if (!WifiControlForeground())
	{
		return nullptr;
	}
	for (i = 0; i < WIFI_CONTROL_LOCK_COUNT; i++)
	{
		if (!s_Locks[i].Used)
		{
			s_Locks[i].Depth = 0;
			s_Locks[i].Used = true;
			return &s_Locks[i];
		}
	}
	WifiControlFault(-3);

	return nullptr;
}

static void WifiMutexDelete(void *pHandle)
{
	WifiControlLock_t *lock;

	if (!WifiControlForeground())
	{
		return;
	}
	lock = WifiControlLock(pHandle);
	if (lock == nullptr)
	{
		return;
	}
	if (lock->Depth)
	{
		WifiControlFault(-2);
		return;
	}
	lock->Used = false;
}

static int32_t WifiMutexLock(void *pHandle)
{
	WifiControlLock_t *lock;

	if (!WifiControlForeground())
	{
		return 0;
	}
	lock = WifiControlLock(pHandle);
	if (lock == nullptr)
	{
		return 0;
	}
	if (lock->Depth == UINT32_MAX)
	{
		// There is no second foreground owner to wait for. In particular,
		// do not run radio/application callbacks inside a lock acquisition.
		WifiControlFault(-2);
		return 0;
	}
	// The pinned adapter calls xSemaphoreTakeRecursive for handles from
	// BOTH create callbacks. Keep its nested foreground acquisition behavior.
	lock->Depth++;

	return 1;
}

static int32_t WifiMutexUnlock(void *pHandle)
{
	WifiControlLock_t *lock;

	if (!WifiControlForeground())
	{
		return 0;
	}
	lock = WifiControlLock(pHandle);
	if (lock == nullptr)
	{
		return 0;
	}
	if (lock->Depth == 0)
	{
		WifiControlFault(-2);
		return 0;
	}
	lock->Depth--;

	return 1;
}

// Station configuration uses nvs_enable = 0 and WIFI_STORAGE_RAM. These
// callbacks reject accidental vendor NVS access; they never emulate success
// or call an NVM driver. Application persistence belongs to NvmRecord.
static int WifiNvsSetI8(uint32_t, const char *, int8_t)
{
	WifiControlFault(-4);
	return WIFI_NOT_SUPPORTED;
}

static int WifiNvsGetI8(uint32_t, const char *, int8_t *)
{
	WifiControlFault(-4);
	return WIFI_NOT_SUPPORTED;
}

static int WifiNvsSetU8(uint32_t, const char *, uint8_t)
{
	WifiControlFault(-4);
	return WIFI_NOT_SUPPORTED;
}

static int WifiNvsGetU8(uint32_t, const char *, uint8_t *)
{
	WifiControlFault(-4);
	return WIFI_NOT_SUPPORTED;
}

static int WifiNvsSetU16(uint32_t, const char *, uint16_t)
{
	WifiControlFault(-4);
	return WIFI_NOT_SUPPORTED;
}

static int WifiNvsGetU16(uint32_t, const char *, uint16_t *)
{
	WifiControlFault(-4);
	return WIFI_NOT_SUPPORTED;
}

static int WifiNvsOpen(const char *, unsigned, uint32_t *pHandle)
{
	if (pHandle)
	{
		*pHandle = 0;
	}
	WifiControlFault(-4);
	return WIFI_NOT_SUPPORTED;
}

static void WifiNvsClose(uint32_t)
{
	WifiControlFault(-4);
}

static int WifiNvsCommit(uint32_t)
{
	WifiControlFault(-4);
	return WIFI_NOT_SUPPORTED;
}

static int WifiNvsSetBlob(uint32_t, const char *, const void *, size_t)
{
	WifiControlFault(-4);
	return WIFI_NOT_SUPPORTED;
}

static int WifiNvsGetBlob(uint32_t, const char *, void *, size_t *)
{
	WifiControlFault(-4);
	return WIFI_NOT_SUPPORTED;
}

static int WifiNvsErase(uint32_t, const char *)
{
	WifiControlFault(-4);
	return WIFI_NOT_SUPPORTED;
}

// Match ESP-IDF v5.5.1 esp32c6/esp_adapter.c with ESP_COEX_ENABLED off.
// These entries do not arbitrate Wi-Fi against another active radio.
static int WifiCoexSuccess(void)
{
	return 0;
}

static void WifiCoexNoOp(void)
{
}

static uint32_t WifiCoexStatus(void)
{
	return 0;
}

static int WifiCoexRequest(uint32_t, uint32_t, uint32_t)
{
	return 0;
}

static int WifiCoexEvent(uint32_t)
{
	return 0;
}

static int WifiCoexChannel(uint8_t, uint8_t)
{
	return 0;
}

static int WifiCoexDuration(uint32_t, uint32_t *)
{
	return 0;
}

static int WifiCoexPriority(uint32_t, uint8_t *)
{
	return 0;
}

static void WifiCoexBits(uint32_t, uint32_t)
{
}

static uint8_t WifiCoexPeriod(void)
{
	return 0;
}

static void *WifiCoexPhase(void)
{
	return nullptr;
}

static int WifiCoexRegister(int, int (*)(int))
{
	return 0;
}

static int WifiCoexRegisterStart(int (*)(void))
{
	return 0;
}

static int WifiCoexSetFlexible(uint8_t)
{
	return 0;
}

static uint8_t WifiCoexGetFlexible(void)
{
	return 1;
}

static void *WifiCoexPhaseAt(int)
{
	return nullptr;
}

bool Esp32WifiControlInit(Esp32WifiOsi_t *pOsi)
{
	unsigned i;

	if (pOsi == nullptr || pOsi->_is_from_isr == nullptr || pOsi->_is_from_isr())
	{
		return false;
	}
	for (i = 0; i < WIFI_CONTROL_LOCK_COUNT; i++)
	{
		if (s_Locks[i].Depth)
		{
			return false;
		}
	}

	// The pinned archive retains its API/global lock handles after stop and
	// deinit. Keep every allocated record until its explicit delete callback.
	// Rebinding an idle table must not invalidate those retained handles.
	s_IsFromIsr = pOsi->_is_from_isr;
	s_Status = 0;
	pOsi->_mutex_create = WifiMutexCreate;
	pOsi->_recursive_mutex_create = WifiMutexCreate;
	pOsi->_mutex_delete = WifiMutexDelete;
	pOsi->_mutex_lock = WifiMutexLock;
	pOsi->_mutex_unlock = WifiMutexUnlock;
	pOsi->_nvs_set_i8 = WifiNvsSetI8;
	pOsi->_nvs_get_i8 = WifiNvsGetI8;
	pOsi->_nvs_set_u8 = WifiNvsSetU8;
	pOsi->_nvs_get_u8 = WifiNvsGetU8;
	pOsi->_nvs_set_u16 = WifiNvsSetU16;
	pOsi->_nvs_get_u16 = WifiNvsGetU16;
	pOsi->_nvs_open = WifiNvsOpen;
	pOsi->_nvs_close = WifiNvsClose;
	pOsi->_nvs_commit = WifiNvsCommit;
	pOsi->_nvs_set_blob = WifiNvsSetBlob;
	pOsi->_nvs_get_blob = WifiNvsGetBlob;
	pOsi->_nvs_erase_key = WifiNvsErase;
	pOsi->_coex_init = WifiCoexSuccess;
	pOsi->_coex_deinit = WifiCoexNoOp;
	pOsi->_coex_enable = WifiCoexSuccess;
	pOsi->_coex_disable = WifiCoexNoOp;
	pOsi->_coex_status_get = WifiCoexStatus;
	pOsi->_coex_condition_set = nullptr;
	pOsi->_coex_wifi_request = WifiCoexRequest;
	pOsi->_coex_wifi_release = WifiCoexEvent;
	pOsi->_coex_wifi_channel_set = WifiCoexChannel;
	pOsi->_coex_event_duration_get = WifiCoexDuration;
	pOsi->_coex_pti_get = WifiCoexPriority;
	pOsi->_coex_schm_status_bit_clear = WifiCoexBits;
	pOsi->_coex_schm_status_bit_set = WifiCoexBits;
	pOsi->_coex_schm_interval_set = WifiCoexEvent;
	pOsi->_coex_schm_interval_get = WifiCoexStatus;
	pOsi->_coex_schm_curr_period_get = WifiCoexPeriod;
	pOsi->_coex_schm_curr_phase_get = WifiCoexPhase;
	pOsi->_coex_schm_process_restart = WifiCoexSuccess;
	pOsi->_coex_schm_register_cb = WifiCoexRegister;
	pOsi->_coex_register_start_cb = WifiCoexRegisterStart;
	pOsi->_coex_schm_flexible_period_set = WifiCoexSetFlexible;
	pOsi->_coex_schm_flexible_period_get = WifiCoexGetFlexible;
	pOsi->_coex_schm_get_phase_by_idx = WifiCoexPhaseAt;

	return true;
}

int32_t Esp32WifiControlStatus(void)
{
	return s_Status;
}
