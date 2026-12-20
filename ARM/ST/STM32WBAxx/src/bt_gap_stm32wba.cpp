/**-------------------------------------------------------------------------
@file	bt_gap_stm32wba.cpp

@brief	STM32WBAxx BLE port - Generic Access Profile (GAP) procedures.

        Overrides the weak generic implementations of BtGapParamInit,
        BtGapSetDevName, BtGapSetAppearance, BtGapSetPreferedConnParam,
        BtGapConnect and BtGapScanInit/Start/Stop/Next. The application port
        owns the one permitted aci_gap_init call; the WBA source hook captures
        its exact native service and characteristic handles here. This file
        owns native GAP value updates, scan, connection and per-link
        connection-parameter procedures.

        Core Bluetooth Vol.1, Part A, 6.2

@author	Hoang Nguyen Hoan
@date	May 25, 2026

@license

MIT License

Copyright (c) 2026, I-SYST inc. All rights reserved.

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is furnished
to do so, subject to the following conditions:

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
#include <stdint.h>
#include <string.h>

#include "stm32wbaxx.h"

#include "bt_wba_stack.h"

#include "istddef.h"
#include "syslog.h"
#include "bluetooth/bt_app.h"
#include "bluetooth/bt_gap.h"
#include "bluetooth/bt_peer.h"

#ifndef BLE_STATUS_SUCCESS
#define BLE_STATUS_SUCCESS				0x00
#endif

#ifndef CFG_BLE_NUM_LINK
#define CFG_BLE_NUM_LINK				2
#endif

#ifndef BT_GAP_WBA_CONN_PARAMS_FIRST_DELAY_MS
#define BT_GAP_WBA_CONN_PARAMS_FIRST_DELAY_MS	5000U
#endif
#ifndef BT_GAP_WBA_CONN_PARAMS_NEXT_DELAY_MS
#define BT_GAP_WBA_CONN_PARAMS_NEXT_DELAY_MS	30000U
#endif
#ifndef BT_GAP_WBA_CONN_PARAMS_MAX_ATTEMPTS
#define BT_GAP_WBA_CONN_PARAMS_MAX_ATTEMPTS		3U
#endif

// 1ms -> stack-unit conversions. HCI uses 0.625ms for adv/scan intervals
// and 1.25ms for connection intervals. Conn supervision timeout is 10ms.
#define BT_GAP_MSEC_TO_0_625(ms)		(((uint32_t)(ms) * 1600U) / 1000U)
#define BT_GAP_MSEC_TO_10MS(ms)			(((uint32_t)(ms) + 9U) / 10U)

// HCI scan-type values.
#define BT_GAP_HCI_SCAN_PASSIVE			0x00
#define BT_GAP_HCI_SCAN_ACTIVE			0x01
#define BT_GAP_HCI_SCAN_INTERVAL_MIN	0x0004U
#define BT_GAP_HCI_SCAN_INTERVAL_MAX	0x4000U

// --- Port-private GAP state ---

typedef struct __Bt_Gap_WbaConnParamLink {
	uint16_t	ConnHdl;			//!< Real controller connection handle
	uint32_t	DueTime;			//!< Next request or completion-watchdog time
	uint8_t		Role;				//!< Local BT_CONN_ROLE_* on this link
	uint8_t		Attempts;			//!< Requests issued for this link
	bool		bAwaitingComplete;	//!< Command accepted; wait for response/completion
} BtGapWbaConnParamLink_t;

typedef struct __Bt_Gap_WbaState {
	uint16_t	ScanInterval;		//!< Scan interval in 0.625ms units
	uint16_t	ScanWindow;			//!< Scan window in 0.625ms units
	uint8_t		ScanType;			//!< HCI scan type (active/passive)
	uint8_t		ScanFilterDup;		//!< Filter duplicate adv reports
	bool		bConnParamsValid;	//!< Preferred parameters passed spec-range checks
	uint16_t	ConnIntervalMin;	//!< Preferred minimum, 1.25ms units
	uint16_t	ConnIntervalMax;	//!< Preferred maximum, 1.25ms units
	uint16_t	ConnLatency;		//!< Preferred peripheral latency
	uint16_t	ConnSupTimeout;	//!< Preferred supervision timeout, 10ms units
	uint16_t	GapSrvcHdl;		//!< Native GAP service handle returned by aci_gap_init
	uint16_t	DevNameCharHdl;	//!< Native device-name characteristic handle
	uint16_t	AppearanceCharHdl;	//!< Native appearance characteristic handle
	uint16_t	PpcpCharHdl;		//!< Native peripheral preferred connection params handle
	uint8_t		DevNameMaxLen;		//!< Native device-name characteristic capacity
	bool		bLegacyNameUpdatePending;	//!< Old app helper already performed native update
} BtGapWbaState_t;

static uint8_t s_OwnAddrType;
static bool s_bRandomAddrSet;
extern void BtScanEnded(void);

static BtGapWbaState_t s_GapWba = {
	.ScanInterval  = (uint16_t)BT_GAP_MSEC_TO_0_625(BT_GAP_SCAN_INTERVAL),
	.ScanWindow    = (uint16_t)BT_GAP_MSEC_TO_0_625(BT_GAP_SCAN_WINDOW),
	.ScanType      = BT_GAP_HCI_SCAN_ACTIVE,
	.ScanFilterDup = 1,
	.bConnParamsValid = false,
	.GapSrvcHdl = BT_ATT_HANDLE_INVALID,
	.DevNameCharHdl = BT_ATT_HANDLE_INVALID,
	.AppearanceCharHdl = BT_ATT_HANDLE_INVALID,
	.PpcpCharHdl = BT_ATT_HANDLE_INVALID,
	.DevNameMaxLen = 0,
	.bLegacyNameUpdatePending = false,
};

static BtGapWbaConnParamLink_t s_ConnParamLink[CFG_BLE_NUM_LINK];

// ST v2.10.0 queues no-change PHY completion by reference to a connection
// event record also reused by DLE's LL timer. In Basic Plus V3_0,
// llcp_le_set_phy_cmd posts type 9 at context + 0x68; llcp_cntrl_pkt_init
// changes that same record to type 1, which the dispatcher treats as an LL
// response timeout. Keep it owned until PHY Update Complete is dispatched;
// command acceptance is not completion.
typedef struct {
	uint16_t ConnHdl;
	uint16_t TxOctets;
	uint16_t TxTime;
	bool bUsed;
	bool bPhyPending;
	bool bDlePending;
} BtGapWbaLinkProc_t;

static BtGapWbaLinkProc_t s_LinkProc[CFG_BLE_NUM_LINK];

static BtGapWbaLinkProc_t *BtGapWbaLinkProcFind(uint16_t ConnHdl, bool Allocate)
{
	BtGapWbaLinkProc_t *freeSlot = nullptr;
	size_t idx;

	for (idx = 0; idx < CFG_BLE_NUM_LINK; idx++)
	{
		if (s_LinkProc[idx].bUsed && s_LinkProc[idx].ConnHdl == ConnHdl)
		{
			return &s_LinkProc[idx];
		}
		if (!s_LinkProc[idx].bUsed && freeSlot == nullptr)
		{
			freeSlot = &s_LinkProc[idx];
		}
	}
	if (Allocate && freeSlot != nullptr)
	{
		memset(freeSlot, 0, sizeof(*freeSlot));
		freeSlot->ConnHdl = ConnHdl;
		freeSlot->bUsed = true;
		return freeSlot;
	}
	return nullptr;
}

static void BtGapWbaLinkProcClear(uint16_t ConnHdl)
{
	BtGapWbaLinkProc_t *link;

	link = BtGapWbaLinkProcFind(ConnHdl, false);
	if (link != nullptr)
	{
		memset(link, 0, sizeof(*link));
	}
}

static bool BtGapWbaLinkProcBusy(uint16_t ConnHdl)
{
	return BtGapWbaLinkProcFind(ConnHdl, false) != nullptr;
}

static void BtGapWbaLinkProcProcess(void)
{
	BtGapWbaLinkProc_t *link;
	size_t idx;

	for (idx = 0; idx < CFG_BLE_NUM_LINK; idx++)
	{
		link = &s_LinkProc[idx];
		if (link->bUsed && !link->bPhyPending && link->bDlePending &&
			BtGapSetDataLength(link->ConnHdl, link->TxOctets, link->TxTime))
		{
			memset(link, 0, sizeof(*link));
		}
	}
}

void BtGapWbaPhyUpdateComplete(uint16_t ConnHdl)
{
	BtGapWbaLinkProc_t *link;

	link = BtGapWbaLinkProcFind(ConnHdl, false);
	if (link == nullptr)
	{
		return;
	}
	// Success or failure releases ownership of the local PHY procedure.
	link->bPhyPending = false;
	if (!link->bDlePending)
	{
		memset(link, 0, sizeof(*link));
	}
	BtGapWbaLinkProcProcess();
}

// aci_gap_init returns the service, Device Name characteristic and Appearance
// characteristic handles. ST creates Peripheral Preferred Connection Parameters
// immediately after Appearance when the peripheral role is enabled, so its
// characteristic handle is Appearance + 2 (declaration/value pair spacing).
void BtGapWbaNativeHandlesSet(uint8_t Role, uint8_t DeviceNameMaxLen,
		uint16_t GapSrvcHdl, uint16_t DevNameCharHdl,
		uint16_t AppearanceCharHdl)
{
	s_GapWba.GapSrvcHdl = GapSrvcHdl;
	s_GapWba.DevNameCharHdl = DevNameCharHdl;
	s_GapWba.AppearanceCharHdl = AppearanceCharHdl;
	s_GapWba.DevNameMaxLen = DeviceNameMaxLen;
	s_GapWba.bLegacyNameUpdatePending = false;
	s_GapWba.PpcpCharHdl = BT_ATT_HANDLE_INVALID;

	if ((Role & GAP_PERIPHERAL_ROLE) != 0 &&
		AppearanceCharHdl != BT_ATT_HANDLE_INVALID &&
		AppearanceCharHdl <= (uint16_t)(UINT16_MAX - 2U))
	{
		s_GapWba.PpcpCharHdl = (uint16_t)(AppearanceCharHdl + 2U);
	}
}

// BtAppGapDeviceNameSet historically used GapService + 2, which is the value
// handle in the native service layout. aci_gatt_update_char_value expects the
// characteristic handle returned by aci_gap_init. Correct only that exact GAP
// path; all user-service updates pass through unchanged.
uint16_t BtGapWbaNativeCharHandleResolve(uint16_t SrvcHdl, uint16_t CharHdl)
{
	if (SrvcHdl == s_GapWba.GapSrvcHdl &&
		CharHdl == (uint16_t)(s_GapWba.GapSrvcHdl + 2U) &&
		s_GapWba.DevNameCharHdl != BT_ATT_HANDLE_INVALID)
	{
		return s_GapWba.DevNameCharHdl;
	}
	return CharHdl;
}

void BtGapWbaNativeCharUpdateComplete(uint16_t SrvcHdl,
		uint16_t RequestedCharHdl, uint16_t ActualCharHdl, uint8_t Status)
{
	if (Status == BLE_STATUS_SUCCESS &&
		SrvcHdl == s_GapWba.GapSrvcHdl &&
		RequestedCharHdl != ActualCharHdl &&
		ActualCharHdl == s_GapWba.DevNameCharHdl)
	{
		// BtAppGapDeviceNameSet calls BtGapSetDevName immediately after this
		// native update. Consume only that one forwarding call.
		s_GapWba.bLegacyNameUpdatePending = true;
	}
}

static bool BtGapWbaNativeCharUpdate(uint16_t CharHdl,
		const uint8_t *pData, uint8_t Len)
{
	if (s_GapWba.GapSrvcHdl == BT_ATT_HANDLE_INVALID ||
		CharHdl == BT_ATT_HANDLE_INVALID || (Len > 0 && pData == nullptr))
	{
		return false;
	}

	return aci_gatt_update_char_value(s_GapWba.GapSrvcHdl, CharHdl,
		0, Len, (uint8_t *)pData) == BLE_STATUS_SUCCESS;
}

static uint16_t BtGapWbaMsecTo1_25(float Ms)
{
	if (Ms <= 0.0f)
	{
		return 0;
	}

	float units = Ms / 1.25f;
	if (units >= 65535.0f)
	{
		return 0xFFFF;
	}

	return (uint16_t)(units + 0.5f);
}

static bool BtGapWbaConnParamsValid(uint16_t IntervalMin,
		uint16_t IntervalMax, uint16_t Latency, uint16_t Timeout)
{
	if (IntervalMin < 0x0006 || IntervalMax > 0x0C80 ||
		IntervalMin > IntervalMax || Latency > 0x01F3 ||
		Timeout < 0x000A || Timeout > 0x0C80)
	{
		return false;
	}

	// Core Vol 6 Part B: supervision timeout must be greater than
	// 2 * max_interval * (latency + 1). Convert the mixed HCI units without
	// floating point: timeout(10ms) * 4 > interval(1.25ms) * (latency + 1).
	return (uint32_t)Timeout * 4U >
		(uint32_t)IntervalMax * ((uint32_t)Latency + 1U);
}

static bool BtGapWbaScanParamsConvert(uint32_t IntervalMs,
		uint32_t WindowMs, uint16_t *pInterval, uint16_t *pWindow)
{
	if (pInterval == nullptr || pWindow == nullptr)
	{
		return false;
	}

	uint64_t interval = ((uint64_t)IntervalMs * 1600U) / 1000U;
	uint64_t window = ((uint64_t)WindowMs * 1600U) / 1000U;
	if (interval < BT_GAP_HCI_SCAN_INTERVAL_MIN ||
		interval > BT_GAP_HCI_SCAN_INTERVAL_MAX ||
		window < BT_GAP_HCI_SCAN_INTERVAL_MIN ||
		window > BT_GAP_HCI_SCAN_INTERVAL_MAX ||
		window > interval)
	{
		return false;
	}

	*pInterval = (uint16_t)interval;
	*pWindow = (uint16_t)window;
	return true;
}

static void BtGapWbaConnParamClear(BtGapWbaConnParamLink_t *pLink)
{
	if (pLink == nullptr)
	{
		return;
	}

	memset(pLink, 0, sizeof(*pLink));
	pLink->ConnHdl = BT_CONN_HDL_INVALID;
}

static void BtGapWbaConnParamResetAll(void)
{
	for (size_t i = 0; i < CFG_BLE_NUM_LINK; i++)
	{
		BtGapWbaConnParamClear(&s_ConnParamLink[i]);
	}
}

static BtGapWbaConnParamLink_t *BtGapWbaConnParamFind(uint16_t ConnHdl)
{
	for (size_t i = 0; i < CFG_BLE_NUM_LINK; i++)
	{
		if (s_ConnParamLink[i].ConnHdl == ConnHdl)
		{
			return &s_ConnParamLink[i];
		}
	}
	return nullptr;
}

static BtGapWbaConnParamLink_t *BtGapWbaConnParamAlloc(uint16_t ConnHdl)
{
	BtGapWbaConnParamLink_t *pLink = BtGapWbaConnParamFind(ConnHdl);
	if (pLink != nullptr)
	{
		return pLink;
	}

	for (size_t i = 0; i < CFG_BLE_NUM_LINK; i++)
	{
		if (s_ConnParamLink[i].ConnHdl == BT_CONN_HDL_INVALID)
		{
			return &s_ConnParamLink[i];
		}
	}
	return nullptr;
}

static bool BtGapWbaConnParamsMatch(uint16_t Interval, uint16_t Latency,
		uint16_t Timeout)
{
	return Interval >= s_GapWba.ConnIntervalMin &&
		Interval <= s_GapWba.ConnIntervalMax &&
		Latency == s_GapWba.ConnLatency &&
		Timeout == s_GapWba.ConnSupTimeout;
}

static void BtGapWbaConnParamRetry(BtGapWbaConnParamLink_t *pLink)
{
	if (pLink == nullptr)
	{
		return;
	}

	pLink->bAwaitingComplete = false;
	if (pLink->Attempts >= BT_GAP_WBA_CONN_PARAMS_MAX_ATTEMPTS)
	{
		BtGapWbaConnParamClear(pLink);
		return;
	}

	pLink->DueTime = BtGattMsTick() + BT_GAP_WBA_CONN_PARAMS_NEXT_DELAY_MS;
}

static void BtGapWbaConnParamIssue(BtGapWbaConnParamLink_t *pLink)
{
	if (pLink == nullptr ||
		pLink->Attempts >= BT_GAP_WBA_CONN_PARAMS_MAX_ATTEMPTS)
	{
		BtGapWbaConnParamClear(pLink);
		return;
	}

	if (BtGapWbaLinkProcBusy(pLink->ConnHdl))
	{
		return;
	}

	pLink->Attempts++;
	tBleStatus status;
	if (pLink->Role == BT_CONN_ROLE_PERIPHERAL)
	{
		status = aci_l2cap_connection_parameter_update_req(
			pLink->ConnHdl,
			s_GapWba.ConnIntervalMin,
			s_GapWba.ConnIntervalMax,
			s_GapWba.ConnLatency,
			s_GapWba.ConnSupTimeout);
	}
	else if (pLink->Role == BT_CONN_ROLE_CENTRAL)
	{
		status = aci_gap_start_connection_update(
			pLink->ConnHdl,
			s_GapWba.ConnIntervalMin,
			s_GapWba.ConnIntervalMax,
			s_GapWba.ConnLatency,
			s_GapWba.ConnSupTimeout,
			0,	// minimum connection-event length
			0);	// maximum connection-event length
	}
	else
	{
		BtGapWbaConnParamClear(pLink);
		return;
	}

	if (status == BLE_STATUS_SUCCESS)
	{
		pLink->bAwaitingComplete = true;
		// Also bounds a lost L2CAP response or HCI completion event.
		pLink->DueTime = BtGattMsTick() + BT_GAP_WBA_CONN_PARAMS_NEXT_DELAY_MS;
	}
	else
	{
		BtGapWbaConnParamRetry(pLink);
	}
}

// Declared in bt_wba_event_router.h. Called once per second from the timer
// event of bt_app_stm32wba.cpp.
void BtGapWbaConnParamProcess(void)
{
	BtGapWbaLinkProcProcess();
	if (!s_GapWba.bConnParamsValid)
	{
		return;
	}

	uint32_t now = BtGattMsTick();
	for (size_t i = 0; i < CFG_BLE_NUM_LINK; i++)
	{
		BtGapWbaConnParamLink_t *pLink = &s_ConnParamLink[i];
		if (pLink->ConnHdl == BT_CONN_HDL_INVALID)
		{
			continue;
		}

		if (BtPeerFindByHdl(pLink->ConnHdl) == nullptr)
		{
			BtGapWbaConnParamClear(pLink);
			continue;
		}

		if ((int32_t)(now - pLink->DueTime) < 0)
		{
			continue;
		}

		// Due while awaiting means the response/completion watchdog expired.
		pLink->bAwaitingComplete = false;
		BtGapWbaConnParamIssue(pLink);
	}
}

void BtGapWbaConnParamsConnected(uint16_t ConnHdl, uint8_t Role,
		uint16_t Interval, uint16_t Latency, uint16_t Timeout)
{
	BtGapWbaLinkProcClear(ConnHdl);

	// A controller handle may be reused after a lost disconnect event. Remove
	// any stale state before deciding whether this new link needs an update.
	BtGapWbaConnParamClear(BtGapWbaConnParamFind(ConnHdl));

	if (!s_GapWba.bConnParamsValid ||
		(Role != BT_CONN_ROLE_PERIPHERAL && Role != BT_CONN_ROLE_CENTRAL) ||
		BtGapWbaConnParamsMatch(Interval, Latency, Timeout))
	{
		return;
	}

	BtGapWbaConnParamLink_t *pLink = BtGapWbaConnParamAlloc(ConnHdl);
	if (pLink == nullptr)
	{
		return;
	}

	BtGapWbaConnParamClear(pLink);
	pLink->ConnHdl = ConnHdl;
	pLink->Role = Role;
	pLink->DueTime = BtGattMsTick() + BT_GAP_WBA_CONN_PARAMS_FIRST_DELAY_MS;
}

void BtGapWbaConnParamsDisconnected(uint16_t ConnHdl)
{
	BtGapWbaLinkProcClear(ConnHdl);
	BtGapWbaConnParamClear(BtGapWbaConnParamFind(ConnHdl));
}

void BtGapWbaConnParamsUpdateComplete(uint16_t ConnHdl, uint8_t Status,
		uint16_t Interval, uint16_t Latency, uint16_t Timeout)
{
	BtGapWbaConnParamLink_t *pLink = BtGapWbaConnParamFind(ConnHdl);
	if (pLink == nullptr)
	{
		return;
	}

	if (Status == BLE_STATUS_SUCCESS)
	{
		if (BtGapWbaConnParamsMatch(Interval, Latency, Timeout))
		{
			BtGapWbaConnParamClear(pLink);
		}
		else if (pLink->bAwaitingComplete)
		{
			BtGapWbaConnParamRetry(pLink);
		}
	}
	else if (pLink->bAwaitingComplete)
	{
		BtGapWbaConnParamRetry(pLink);
	}
}

void BtGapWbaConnParamsL2capResponse(uint16_t ConnHdl, uint16_t Result)
{
	BtGapWbaConnParamLink_t *pLink = BtGapWbaConnParamFind(ConnHdl);
	if (pLink == nullptr || pLink->Role != BT_CONN_ROLE_PERIPHERAL ||
		!pLink->bAwaitingComplete)
	{
		return;
	}

	// Result 0 means accepted; the HCI update-complete event finishes the
	// procedure. A rejection is retried after the bounded backoff.
	if (Result != 0)
	{
		BtGapWbaConnParamRetry(pLink);
	}
}

// --- Public overrides (weak in bt_gap.cpp) ---

void BtGapParamInit(const BtGapCfg_t *pCfg)
{
	if (pCfg == nullptr)
	{
		return;
	}

	BtGapWbaConnParamResetAll();
	memset(s_LinkProc, 0, sizeof(s_LinkProc));
	s_GapWba.ConnIntervalMin = BtGapWbaMsecTo1_25(pCfg->ConnIntervalMin);
	s_GapWba.ConnIntervalMax = BtGapWbaMsecTo1_25(pCfg->ConnIntervalMax);
	s_GapWba.ConnLatency = pCfg->SlaveLatency;
	s_GapWba.ConnSupTimeout = (uint16_t)BT_GAP_MSEC_TO_10MS(pCfg->SupTimeout);

	bool paramsValid = BtGapWbaConnParamsValid(
		s_GapWba.ConnIntervalMin, s_GapWba.ConnIntervalMax,
		s_GapWba.ConnLatency, s_GapWba.ConnSupTimeout);

	s_GapWba.bConnParamsValid = paramsValid &&
		(pCfg->Role & (BT_GAP_ROLE_PERIPHERAL | BT_GAP_ROLE_CENTRAL)) != 0;

	if (paramsValid && (pCfg->Role & BT_GAP_ROLE_PERIPHERAL) != 0)
	{
		BtGattPreferedConnParams_t ppcp = {
			.IntervalMin = s_GapWba.ConnIntervalMin,
			.IntervalMax = s_GapWba.ConnIntervalMax,
			.Latency = s_GapWba.ConnLatency,
			.Timeout = s_GapWba.ConnSupTimeout,
		};
		BtGapSetPreferedConnParam(&ppcp);
	}
}

void BtGapSetDevName(const char *pName)
{
	if (pName == nullptr)
	{
		return;
	}

	// The old BtAppGapDeviceNameSet path already performed the corrected native
	// write before forwarding here. Consume only that one forwarding call.
	if (s_GapWba.bLegacyNameUpdatePending)
	{
		s_GapWba.bLegacyNameUpdatePending = false;
		return;
	}

	size_t len = strlen(pName);
	if (len > s_GapWba.DevNameMaxLen)
	{
		len = s_GapWba.DevNameMaxLen;
	}
	if (len > UINT8_MAX)
	{
		len = UINT8_MAX;
	}

	(void)BtGapWbaNativeCharUpdate(
		s_GapWba.DevNameCharHdl, (const uint8_t *)pName, (uint8_t)len);
}

void BtGapSetAppearance(uint16_t Val)
{
	uint8_t value[2] = {
		(uint8_t)(Val & 0xFFU),
		(uint8_t)(Val >> 8),
	};
	if (BtGapWbaNativeCharUpdate(s_GapWba.AppearanceCharHdl,
			value, sizeof(value)))
	{
		}
}

void BtGapSetPreferedConnParam(BtGattPreferedConnParams_t *pVal)
{
	if (pVal == nullptr)
	{
		return;
	}

	uint8_t value[8] = {
		(uint8_t)(pVal->IntervalMin & 0xFFU),
		(uint8_t)(pVal->IntervalMin >> 8),
		(uint8_t)(pVal->IntervalMax & 0xFFU),
		(uint8_t)(pVal->IntervalMax >> 8),
		(uint8_t)(pVal->Latency & 0xFFU),
		(uint8_t)(pVal->Latency >> 8),
		(uint8_t)(pVal->Timeout & 0xFFU),
		(uint8_t)(pVal->Timeout >> 8),
	};
	(void)BtGapWbaNativeCharUpdate(
		s_GapWba.PpcpCharHdl, value, sizeof(value));
}

bool BtGapConnect(BtGapPeerAddr_t * const pPeerAddr,
                  BtGapConnParams_t * const pConnParam)
{
	if (pPeerAddr == NULL || pConnParam == NULL)
	{
		return false;
	}

	uint16_t intervalMin = BtGapWbaMsecTo1_25(pConnParam->IntervalMin);
	uint16_t intervalMax = BtGapWbaMsecTo1_25(pConnParam->IntervalMax);
	uint16_t timeout = (uint16_t)BT_GAP_MSEC_TO_10MS(pConnParam->Timeout);
	if (!BtGapWbaConnParamsValid(
			intervalMin, intervalMax, pConnParam->Latency, timeout))
	{
		return false;
	}

	uint8_t ret = aci_gap_create_connection(
		s_GapWba.ScanInterval,
		s_GapWba.ScanWindow,
		pPeerAddr->Type,
		pPeerAddr->Addr,
		s_OwnAddrType,				// configured local address type
		intervalMin,
		intervalMax,
		pConnParam->Latency,
		timeout,
		0,							// min CE length
		80);						// max CE hint: 50 ms, matching ST central sample

	return ret == BLE_STATUS_SUCCESS;
}

bool BtGapScanInit(BtGapScanCfg_t * const pCfg)
{
	uint8_t addr[6];
	tBleStatus status;
	uint16_t interval;
	uint16_t window;

	if (pCfg == NULL)
	{
		return false;
	}

	if (!BtGapWbaScanParamsConvert(
			pCfg->Param.Interval, pCfg->Param.Duration, &interval, &window))
	{
		return false;
	}

	// Privacy is disabled in this port. Do not reinterpret identity-address
	// enum values as ST privacy modes.
	if (pCfg->Param.OwnAddrType != BTADDR_TYPE_PUBLIC &&
		pCfg->Param.OwnAddrType != BTADDR_TYPE_RAND)
	{
		return false;
	}
	if (pCfg->Param.OwnAddrType == BTADDR_TYPE_RAND && !s_bRandomAddrSet)
	{
		status = hci_read_bd_addr(addr);
		if (status != BLE_STATUS_SUCCESS)
		{
			return false;
		}
		// Stable static-random identity derived from the configured device ID.
		addr[5] |= 0xC0U;
		status = aci_hal_write_config_data(CONFIG_DATA_RANDOM_ADDRESS_OFFSET,
			CONFIG_DATA_RANDOM_ADDRESS_LEN, addr);
		if (status != BLE_STATUS_SUCCESS)
		{
			return false;
		}
		s_bRandomAddrSet = true;
	}
	s_OwnAddrType = (uint8_t)pCfg->Param.OwnAddrType;
	s_GapWba.ScanType = (pCfg->Type == BTSCAN_TYPE_ACTIVE) ?
		BT_GAP_HCI_SCAN_ACTIVE : BT_GAP_HCI_SCAN_PASSIVE;
	s_GapWba.ScanInterval = interval;
	s_GapWba.ScanWindow = window;
	s_GapWba.ScanFilterDup = (pCfg->Options & BTSCAN_OPT_DUPLICATE_FILTER) ? 1 : 0;

	return true;
}

bool BtGapScanStart(uint8_t * const pBuff, uint16_t Len)
{
	(void)pBuff;	// ST stack reports results via HCI events, not a buffer
	(void)Len;

	Scan_Param_Phy_t scanparam[2] = {};

	scanparam[0].Scan_Type = s_GapWba.ScanType;
	scanparam[0].Scan_Interval = s_GapWba.ScanInterval;
	scanparam[0].Scan_Window = s_GapWba.ScanWindow;

	uint8_t ret = aci_gap_start_scan(0, GAP_OBSERVATION_PROC,
		s_OwnAddrType,				// configured local address type
		s_GapWba.ScanFilterDup, 0, 0,
		0,							// scanning filter policy = accept all
		HCI_SCANNING_PHYS_LE_1M, scanparam);

	return ret == BLE_STATUS_SUCCESS;
}

bool BtGapScanNext(uint8_t * const pBuff, uint16_t Len)
{
	// ST's stack auto-rearms after each report; nRF SoftDevice doesn't,
	// which is why the generic API has a Next call. Here Next is a no-op
	// confirmation that scanning is still active.
	(void)pBuff;
	(void)Len;
	return true;
}

void BtGapScanStop(void)
{
	if (aci_gap_terminate_gap_proc(GAP_OBSERVATION_PROC) == BLE_STATUS_SUCCESS)
	{
		BtScanEnded();
	}
}

// --- Link procedures on an established connection ---

// The LE Set PHY bits of the ST host are the BT_GAP_PHY_* bits
static_assert(HCI_TX_PHYS_LE_1M_PREF == BT_GAP_PHY_1MBITS && HCI_TX_PHYS_LE_2M_PREF == BT_GAP_PHY_2MBITS &&
			  HCI_TX_PHYS_LE_CODED_PREF == BT_GAP_PHY_CODED,
			  "ST host PHY bits differ from BT_GAP_PHY_*");

bool BtGapSetPhy(uint16_t ConnHdl, uint8_t TxPhys, uint8_t RxPhys,
				 uint16_t PhyOptions)
{
	uint8_t allphys = 0;
	tBleStatus status;
	BtGapWbaLinkProc_t *link;

	if ((TxPhys & ~BT_GAP_PHY_ALL) != 0 || (RxPhys & ~BT_GAP_PHY_ALL) != 0 ||
		PhyOptions > BT_GAP_PHY_OPT_MAX)
	{
		return false;
	}

	// An empty mask is no preference, which LE Set PHY gives in ALL_PHYS
	if (TxPhys == 0)
	{
		allphys |= HCI_ALL_PHYS_TX_NO_PREF;
	}
	if (RxPhys == 0)
	{
		allphys |= HCI_ALL_PHYS_RX_NO_PREF;
	}

	if (BtGapWbaLinkProcBusy(ConnHdl))
	{
		return false;
	}
	link = BtGapWbaLinkProcFind(ConnHdl, true);
	if (link == nullptr)
	{
		return false;
	}
	link->bPhyPending = true;

	// The result arrives as the LE PHY Update Complete event
	status = hci_le_set_phy(ConnHdl, allphys, TxPhys, RxPhys, PhyOptions);
	SysLogPrintf(SysLogGet(), "WBA PHY request: hdl=%u tx=%u rx=%u status=0x%02x\r\n",
			(unsigned)ConnHdl, (unsigned)TxPhys, (unsigned)RxPhys, (unsigned)status);
	if (status != BLE_STATUS_SUCCESS)
	{
		memset(link, 0, sizeof(*link));
	}
	return status == BLE_STATUS_SUCCESS;
}

bool BtGapReadPhy(uint16_t ConnHdl, uint8_t *pTxPhy, uint8_t *pRxPhy)
{
	if (pTxPhy == nullptr || pRxPhy == nullptr)
	{
		return false;
	}

	uint8_t tx = 0;
	uint8_t rx = 0;

	if (hci_le_read_phy(ConnHdl, &tx, &rx) != BLE_STATUS_SUCCESS)
	{
		return false;
	}

	// 1, 2, 3 for 1M, 2M and coded, the API uses the bit mask of LE Set PHY
	if (tx < HCI_TX_PHY_LE_1M || tx > HCI_TX_PHY_LE_CODED ||
		rx < HCI_RX_PHY_LE_1M || rx > HCI_RX_PHY_LE_CODED)
	{
		return false;
	}

	*pTxPhy = (uint8_t)(1 << (tx - 1));
	*pRxPhy = (uint8_t)(1 << (rx - 1));

	return true;
}

bool BtGapSetDataLength(uint16_t ConnHdl, uint16_t TxOctets, uint16_t TxTime)
{
	tBleStatus status;
	BtGapWbaLinkProc_t *link;

	if (TxOctets < BT_GAP_DATA_LEN_OCTETS_MIN ||
		TxOctets > BT_GAP_DATA_LEN_OCTETS_MAX ||
		TxTime < BT_GAP_DATA_LEN_TIME_MIN ||
		TxTime > BT_GAP_DATA_LEN_TIME_MAX)
	{
		return false;
	}

	link = BtGapWbaLinkProcFind(ConnHdl, false);
	if (link != nullptr && link->bPhyPending)
	{
		link->TxOctets = TxOctets;
		link->TxTime = TxTime;
		link->bDlePending = true;
		SysLogPrintf(SysLogGet(), "WBA DLE queued for PHY completion: hdl=%u\r\n",
				(unsigned)ConnHdl);
		return true;
	}

	status = hci_le_set_data_length(ConnHdl, TxOctets, TxTime);
	SysLogPrintf(SysLogGet(), "WBA DLE request: hdl=%u octets=%u time=%u status=0x%02x\r\n",
			(unsigned)ConnHdl, (unsigned)TxOctets, (unsigned)TxTime, (unsigned)status);
	return status == BLE_STATUS_SUCCESS;
}

// Strong override of the weak generic BtGapConnSecGet. The ST host owns link
// security on this port, so query it through aci_gap_get_security_level and map
// the reported security level (1 to 4) into BtConnSec_t.
bool BtGapConnSecGet(uint16_t ConnHdl, BtConnSec_t *pSec)
{
	if (pSec == nullptr)
	{
		return false;
	}

	uint8_t mode = 0;
	uint8_t level = 0;
	if (aci_gap_get_security_level(ConnHdl, &mode, &level) != BLE_STATUS_SUCCESS)
	{
		return false;
	}

	pSec->Level = BT_GAP_SEC_LEVEL_NONE;
	pSec->KeySize = 0;
	pSec->Flags = 0;

	switch (level)
	{
		case 0x02:
			pSec->Level = BT_GAP_SEC_LEVEL_ENC_UNAUTH;
			break;
		case 0x03:
			pSec->Level = BT_GAP_SEC_LEVEL_ENC_AUTH;
			break;
		case 0x04:
			pSec->Level = BT_GAP_SEC_LEVEL_LESC_AUTH;
			pSec->Flags |= BT_GAP_SEC_FLAG_SC;
			break;
		default:
			// 0x01 is security mode 1 level 1 (no security).
			break;
	}

	// The ST host API reports the security mode and level but not the
	// negotiated encryption-key size. Leave KeySize at zero, which the common
	// ATT security gate defines as "not reported", rather than asserting 16.

	// The ST host owns the bond table as an opaque blob and a reliable per-link
	// bonded query is not available here (resolvable peer address plus opaque
	// storage), so BT_GAP_SEC_FLAG_BONDED is left unset on this port.

	return true;
}
