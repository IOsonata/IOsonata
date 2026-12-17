/**-------------------------------------------------------------------------
@file	bt_hci_ctlr_sdc.cpp

@brief	Generic implementation of Bluetooth controller device.

Implementation of Bluetooth controller using Nordic Softdevice Controller

@author	Hoang Nguyen Hoan
@date	Nov. 30, 2022

@license

MIT License

Copyright (c) 2022, I-SYST inc., all rights reserved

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
#include <memory.h>
#include <new>

// ---- SDC controller bring-up ----

#include <stdlib.h>
#include "nrf.h"
#include "sdc.h"
#include "sdc_soc.h"
#include "sdc_hci_vs.h"
#include "nrf_mpsl.h"

#include "sdc_hci.h"
#include "sdc_hci_cmd_le.h"
#include "sdc_hci_cmd_controller_baseband.h"
#include "sdc_hci_cmd_link_control.h"
#include "sdc_hci_cmd_info_params.h"

#include "istddef.h"
#include "bluetooth/bt_hci.h"
#include "bluetooth/bt_hci_ctlr.h"
#include "bluetooth/bt_gap.h"
#include "bluetooth/bt_smp.h"		// BtSmpMsTick, defined here from the controller timer
#include "bluetooth/bt_gatt.h"		// BtGattMsTick
#include "coredev/system_core_clock.h"
#include "coredev/timer.h"
#include "timer_nrfx.h"
#include "nrf_mac.h"
#include "crypto_rng_nrf.h"
#include "crypto/crypto_uecc.h"

#if defined(NRF54L15_XXAA)
#include "cracen_intrf.h"
#include "crypto/ba414ep.h"
#elif defined(NRF52840_XXAA)
#include "crypto_cc3xx.h"
#endif

/******** For DEBUG Trace ************/
// Define DEBUG_ENABLE to turn on the SMP handshake trace for this file: every
// SMP PDU in/out and the link state. Output goes to the SysLog transport the
// app configured (UART, USB, RTT, BLE, or any other DeviceIntrf); the trace
// does not assume a transport. A release build defines NDEBUG, which strips all
// trace regardless of DEBUG_ENABLE.
//#define DEBUG_ENABLE

// Which persistence the build uses. Deliberately independent of DEBUG_ENABLE
// and of NDEBUG: the release build is where a bond has to survive a reset, and
// this one line says whether the store is even in the picture.
#define STORE_TRACE

#if !defined(NDEBUG) && defined(DEBUG_ENABLE)
#include "syslog.h"
#define DEBUG_PRINTF(...)		SysLogPrintf(SysLogGet(), __VA_ARGS__)
#else
#define DEBUG_PRINTF(...)
#endif
/*******************************/

// Temporary startup trace, including Release_SDC builds.
#define SDC_INIT_TRACE
#if defined(SDC_INIT_TRACE)
#include "syslog.h"
#define SDC_INIT_PRINTF(...)	SysLogPrintf(SysLogGet(), __VA_ARGS__)
#else
#define SDC_INIT_PRINTF(...)
#endif


// The controller binding is installed only after sdc_enable succeeds.
static BtHciCtlrDev_t *s_pBtHciCtlrSdc = nullptr;

// The commands are in groups. The group of a feature is reached only through
// a pointer that the support function of that feature sets, so that an
// application without links, scanning or periodic advertising does not
// link the controller code behind those commands. A command of a group
// that is not installed is answered as an unknown command.
#define BT_HCI_CMD_SDC_NOT_FOUND		INT32_MIN

typedef int32_t (*BtHciCmdSdcGroup_t)(uint16_t OpCode, const void *pParam, void *pRet, uint8_t RetLen);

static BtHciCmdSdcGroup_t s_pBtHciCmdSdcLink = nullptr;
static BtHciCmdSdcGroup_t s_pBtHciCmdSdcScan = nullptr;
static BtHciCmdSdcGroup_t s_pBtHciCmdSdcPadv = nullptr;

static void (*s_pBtHciCtlrSdcPeripheral)(void) = nullptr;

// Buffer sizing for periodic advertising resources. These are counts
// and a data length, not switches: the resources themselves are allocated only
// when the application asks for a non zero set or sync count.
//
// Two response transmit buffers let one be filled while the other is on air.
// The data size is the largest a single subevent response holds, 7.8.126.
// The receive counts are one periodic advertising event's worth, since a report
// is consumed before the next event.
#define BT_SDC_PAWR_TX_BUFFER_COUNT		2
#define BT_SDC_PAWR_TX_DATA_SIZE		251
#define BT_SDC_PAWR_RX_BUFFER_COUNT		2
#define BT_SDC_PSYNC_BUFFER_COUNT		2

// The pool the whole controller configuration is carved out of. Periodic
// advertising grows what sdc_cfg_set asks for, and the check below reports the
// number it wants when this is too small, so a device that turns the feature on
// finds out here rather than on air.
//
// UART over BLE requires 12496 bytes with the standard ACL buffers on the
// tested SDK. The 16 KB default covers that configuration. Larger link or
// periodic configurations can provide g_BtHciCtlrMemPool in target sources;
// generic examples do not need controller-specific storage.
// BtHciCtlrMemPoolSizeNeeded reports the actual SDK requirement, which is
// checked before sdc_enable below.
alignas(8) static uint8_t s_BtStackSdcMemPool[BT_HCI_CTLR_MEMPOOL_DEFAULT_SIZE];

extern "C" __attribute__((weak)) const BtHciCtlrMemPool_t g_BtHciCtlrMemPool = {
	s_BtStackSdcMemPool, sizeof(s_BtStackSdcMemPool)
};

// Pool size the last controller configuration asked for
static int32_t s_BtStackSdcMemNeeded = 0;

// Link-time reference to the scan module. Declared weak here so that it does
// not pull the module in: it is defined when the application calls
// BtAppScanInit, BtAppScan or BtAppScanStop, and unresolved otherwise.
extern "C" __attribute__((weak)) void (* const g_pBtHciCtlrCentralSupport)(void);

// Same link-time reference for the periodic advertising module, defined when
// the application calls BtPadvInit.
extern "C" __attribute__((weak)) void (* const g_pBtHciCtlrPeriodicAdvSupport)(void);

// Millisecond clock of the host, from the low frequency timer this port
// runs beside the controller. The SMP and GATT transaction timeouts read it
// through BtSmpMsTick and BtGattMsTick, declared in bt_smp.h and bt_gatt.h,
// whose library defaults return 0 and leave the timeouts inert. Only a link
// needs the clock, so the timer starts with connection support below.
static TimerDev_t s_BtHciCtlrSdcTimer;

const static TimerCfg_t s_BtHciCtlrSdcTimerCfg = {
	.DevNo = 1,
	.ClkSrc = TIMER_CLKSRC_DEFAULT,
	.Freq = 0,			// 0 => Default frequency
	.IntPrio = 6,
	.EvtHandler = nullptr
};

bool BtHciCtlrInUse(void)
{
	return s_pBtHciCtlrSdc != nullptr;
}

// SDC HCI calls and MPSL low priority processing must not preempt one
// another. Mask only that priority and lower; the high-priority radio/timer IRQs
// remain enabled. Callers above the MPSL low priority cannot safely enter
// the controller and must defer their work to application context.
static bool BtHciSdcEnter(uint32_t *pState)
{
#if defined(NRF54L_SERIES)
	IRQn_Type irq = SWI00_IRQn;
#else
	IRQn_Type irq = MPSL_LOW_PRIO_IRQn;
#endif
	uint32_t priority = NVIC_GetPriority(irq);
	uint32_t exception = __get_IPSR();

	if (priority == 0 || (exception != 0 &&
		(exception < 4 || NVIC_GetPriority((IRQn_Type)((int)exception - 16)) < priority)))
	{
		return false;
	}

	*pState = __get_BASEPRI();
	__set_BASEPRI_MAX(priority << (8 - __NVIC_PRIO_BITS));
	__DSB();
	__ISB();
	return true;
}

static void BtHciSdcLeave(uint32_t State)
{
	__set_BASEPRI(State);
	__ISB();
}

static inline size_t BtHciCtlrSendData(BtHciCtlrDev_t * const pDev, void *pData, size_t Len)
{
	// The signature is the generic transmit one. This transport reaches the
	// controller through the linked library rather than through a device.
	uint32_t state;
	int32_t res;

	if (pDev == nullptr || pDev != s_pBtHciCtlrSdc ||
		pDev->Send == nullptr || !BtHciSdcEnter(&state))
	{
		return 0;
	}
	res = sdc_hci_data_put((uint8_t*)pData);
	BtHciSdcLeave(state);
	return res == 0 ? Len : 0;
}

void BtHciCtlrProcess(BtHciCtlrDev_t * const pDev)
{
	// HCI_MSG_BUFFER_MAX_SIZE is what sdc_hci_get documents as the minimum
	// buffer. It does not cover isochronous channels: enabling ISO requires
	// HCI_MSG_BUFFER_ISO_MAX_SIZE (or the configured rx_sdu_buffer_size)
	// here, so revisit this buffer if ISO support is ever turned on.
	uint8_t buf[HCI_MSG_BUFFER_MAX_SIZE];

	// sdc_hci_get takes uint8_t *p_msg_type_out and writes exactly one byte.
	// Passing a sdc_hci_msg_type_t through a uint8_t cast only works while the
	// enum happens to be one byte wide, which is the arm-none-eabi default
	// (-fshort-enums, AAPCS) but not guaranteed and not set by any project
	// file here. With a four byte enum the call fills the low byte and leaves
	// the other three indeterminate, so the comparison below can fail for a
	// real event and route every event into the ACL data path. Use the type
	// the API asks for.
	uint8_t mtype = SDC_HCI_MSG_TYPE_NONE;
	uint32_t state;
	int32_t res;

	if (pDev == nullptr || pDev != s_pBtHciCtlrSdc || pDev->Send == nullptr)
	{
		return;
	}

	// Drain every queued message. The controller can queue several at once,
	// for example a command completion followed by an Encryption Change event
	// during pairing; stopping after one strands the later packets.
	while (pDev == s_pBtHciCtlrSdc && pDev->RxHandler != nullptr)
	{
		if (!BtHciSdcEnter(&state))
		{
			return;
		}
		res = sdc_hci_get(buf, &mtype);
		BtHciSdcLeave(state);
		if (res != 0)
		{
			break;
		}
		pDev->RxHandler(pDev, mtype == SDC_HCI_MSG_TYPE_EVT, buf);
	}
}

static void BtHciCtlrSdcPowerOff(DevIntrf_t * const pIntrf)
{
	BtHciCtlrDev_t *dev = s_pBtHciCtlrSdc;
	uint32_t state;
	int32_t res;

	if (dev == nullptr || pIntrf != &dev->DevIntrf || dev->Send == nullptr ||
		!BtHciSdcEnter(&state))
	{
		return;
	}

	// sdc_disable is synchronous. Flash must remain arbitrated until the
	// radio has stopped, including when the controller refuses to stop.
	res = sdc_disable();
	if (res == 0)
	{
		dev->Send = nullptr;
		dev->SendCommand = nullptr;
		dev->Receive = nullptr;
		dev->hRxFifo = nullptr;
		dev->RxHandler = nullptr;
		dev->OnWake = nullptr;
		pIntrf->EnCnt = 0;
		// Keep the binding reserved while closing the NVM session: aborting
		// pending NVM work may call its completion handler.
		MpslNvmArbiterStop();
		s_pBtHciCtlrSdc = nullptr;
	}
	BtHciSdcLeave(state);
}

// Commands of a link, installed by BtHciCtlrLinkSupport
static int32_t BtHciCmdSdcLink(uint16_t OpCode, const void *pParam, void *pRet, uint8_t RetLen)
{
	sdc_hci_cmd_le_long_term_key_request_reply_return_t keyReply;
	sdc_hci_cmd_le_long_term_key_request_negative_reply_return_t keyNegativeReply;
	sdc_hci_cmd_le_read_phy_return_t phy;
	sdc_hci_cmd_le_set_data_length_return_t dataLength;
	int32_t res;

	switch (OpCode)
	{
		case BT_HCI_CMD_CTLR_ENABLE_ENCRYPTION:
			res = sdc_hci_cmd_le_enable_encryption((const sdc_hci_cmd_le_enable_encryption_t*)pParam);
			break;

		case BT_HCI_CMD_CTLR_LONGTERM_KEY_REQUEST_REPLY:
			{
				res = sdc_hci_cmd_le_long_term_key_request_reply((const sdc_hci_cmd_le_long_term_key_request_reply_t*)pParam, &keyReply);
			}
			break;

		case BT_HCI_CMD_CTLR_LONGTERM_KEY_REQUEST_NEG_REPLY:
			{
				res = sdc_hci_cmd_le_long_term_key_request_negative_reply((const sdc_hci_cmd_le_long_term_key_request_negative_reply_t*)pParam, &keyNegativeReply);
			}
			break;

		// Link procedures bt_gap_hci runs on an established connection.
		case BT_HCI_CMD_CTLR_READ_PHY:
			{
				res = sdc_hci_cmd_le_read_phy((const sdc_hci_cmd_le_read_phy_t*)pParam, &phy);
				if (pRet != nullptr && RetLen > 0)
				{
					memcpy(pRet, &phy, RetLen < sizeof(phy) ? RetLen : sizeof(phy));
				}
			}
			break;

		case BT_HCI_CMD_CTLR_SET_PHY:
			res = sdc_hci_cmd_le_set_phy((const sdc_hci_cmd_le_set_phy_t*)pParam);
			break;

		case BT_HCI_CMD_CTLR_SET_DATA_LEN:
			{
				res = sdc_hci_cmd_le_set_data_length((const sdc_hci_cmd_le_set_data_length_t*)pParam, &dataLength);
				if (pRet != nullptr && RetLen > 0)
				{
					memcpy(pRet, &dataLength, RetLen < sizeof(dataLength) ? RetLen : sizeof(dataLength));
				}
			}
			break;

		case BT_HCI_CMD_LINKCTRL_DISCONNECT:
			res = sdc_hci_cmd_lc_disconnect((const sdc_hci_cmd_lc_disconnect_t*)pParam);
			break;

		default:
			return BT_HCI_CMD_SDC_NOT_FOUND;
	}

	return res;
}

// Commands of scanning, connection initiation and periodic sync, installed
// by BtHciCtlrCentralSupport
static int32_t BtHciCmdSdcScan(uint16_t OpCode, const void *pParam, void *pRet, uint8_t RetLen)
{
	sdc_hci_cmd_le_read_periodic_adv_list_size_return_t listSize;
	sdc_hci_cmd_le_set_periodic_adv_response_data_return_t responseData;
	sdc_hci_cmd_le_set_periodic_sync_subevent_return_t syncSubevent;
	int32_t res;

	switch (OpCode)
	{
		// Periodic advertising, receiving side. Create Sync is answered with
		// Command Status rather than Command Complete, which changes nothing
		// here: the SDC entry point returns the status either way.
		case BT_HCI_CMD_CTLR_PERIODIC_ADV_CREATE_SYNC:
			res = sdc_hci_cmd_le_periodic_adv_create_sync((const sdc_hci_cmd_le_periodic_adv_create_sync_t*)pParam);
			break;

		case BT_HCI_CMD_CTLR_PERIODIC_ADV_CREATE_SYNC_CANCEL:
			res = sdc_hci_cmd_le_periodic_adv_create_sync_cancel();
			break;

		case BT_HCI_CMD_CTLR_PERIODIC_ADV_TERMINATE_SYNC:
			res = sdc_hci_cmd_le_periodic_adv_terminate_sync((const sdc_hci_cmd_le_periodic_adv_terminate_sync_t*)pParam);
			break;

		case BT_HCI_CMD_CTLR_PERIODIC_ADV_LIST_ADD_DEV:
			res = sdc_hci_cmd_le_add_device_to_periodic_adv_list((const sdc_hci_cmd_le_add_device_to_periodic_adv_list_t*)pParam);
			break;

		case BT_HCI_CMD_CTLR_PERIODIC_ADV_LIST_REMOVE_DEV:
			res = sdc_hci_cmd_le_remove_device_from_periodic_adv_list((const sdc_hci_cmd_le_remove_device_from_periodic_adv_list_t*)pParam);
			break;

		case BT_HCI_CMD_CTLR_PERIODIC_ADV_LIST_CLEAR:
			res = sdc_hci_cmd_le_clear_periodic_adv_list();
			break;

		case BT_HCI_CMD_CTLR_PERIODIC_ADV_LIST_READ_SIZE:
			{
				res = sdc_hci_cmd_le_read_periodic_adv_list_size(&listSize);
				if (pRet != nullptr && RetLen > 0)
				{
					memcpy(pRet, &listSize, RetLen < sizeof(listSize) ? RetLen : sizeof(listSize));
				}
			}
			break;

		case BT_HCI_CMD_CTLR_SET_PERIODIC_ADV_RECEIVE_ENABLE:
			res = sdc_hci_cmd_le_set_periodic_adv_receive_enable((const sdc_hci_cmd_le_set_periodic_adv_receive_enable_t*)pParam);
			break;

		case BT_HCI_CMD_CTLR_SET_PERIODIC_ADV_RESPONSE_DATA:
			{
				res = sdc_hci_cmd_le_set_periodic_adv_response_data((const sdc_hci_cmd_le_set_periodic_adv_response_data_t*)pParam, &responseData);
				if (pRet != nullptr && RetLen > 0)
				{
					memcpy(pRet, &responseData, RetLen < sizeof(responseData) ? RetLen : sizeof(responseData));
				}
			}
			break;

		case BT_HCI_CMD_CTLR_SET_PERIODIC_SYNC_SUBEVENT:
			{
				res = sdc_hci_cmd_le_set_periodic_sync_subevent((const sdc_hci_cmd_le_set_periodic_sync_subevent_t*)pParam, &syncSubevent);
				if (pRet != nullptr && RetLen > 0)
				{
					memcpy(pRet, &syncSubevent, RetLen < sizeof(syncSubevent) ? RetLen : sizeof(syncSubevent));
				}
			}
			break;

		case BT_HCI_CMD_CTLR_SET_EXT_SCAN_PARAM:
			res = sdc_hci_cmd_le_set_ext_scan_params((const sdc_hci_cmd_le_set_ext_scan_params_t*)pParam);
			break;

		case BT_HCI_CMD_CTLR_SET_EXT_SCAN_ENABLE:
			res = sdc_hci_cmd_le_set_ext_scan_enable((const sdc_hci_cmd_le_set_ext_scan_enable_t*)pParam);
			break;

		case BT_HCI_CMD_CTLR_CREATE_CONN:
			res = sdc_hci_cmd_le_create_conn((const sdc_hci_cmd_le_create_conn_t*)pParam);
			break;

		case BT_HCI_CMD_CTLR_EXT_CREATE_CONN:
			res = sdc_hci_cmd_le_ext_create_conn((const sdc_hci_cmd_le_ext_create_conn_t*)pParam);
			break;

		default:
			return BT_HCI_CMD_SDC_NOT_FOUND;
	}

	return res;
}

// Commands of periodic advertising, installed by BtHciCtlrPeriodicAdvSupport
static int32_t BtHciCmdSdcPadv(uint16_t OpCode, const void *pParam, void *pRet, uint8_t RetLen)
{
	sdc_hci_cmd_le_set_periodic_adv_params_v2_return_t advParams;
	sdc_hci_cmd_le_set_periodic_adv_subevent_data_return_t subeventData;
	int32_t res;

	switch (OpCode)
	{
		// Periodic advertising, advertiser side. bt_padv_hci.cpp builds these
		// three in the wire layout of Vol 4 Part E 7.8.61 to 7.8.63, which is
		// what the SDC parameter types are, so the buffer casts across the
		// same way the extended advertising commands above do. Without these
		// cases the opcodes reach the default and the whole feature answers
		// 0xFF on this controller.
		case BT_HCI_CMD_CTLR_SET_PERIODIC_ADV_PARAM:
			res = sdc_hci_cmd_le_set_periodic_adv_params((const sdc_hci_cmd_le_set_periodic_adv_params_t*)pParam);
			break;

		case BT_HCI_CMD_CTLR_SET_PERIODIC_ADV_DATA:
			res = sdc_hci_cmd_le_set_periodic_adv_data((const sdc_hci_cmd_le_set_periodic_adv_data_t*)pParam);
			break;

		case BT_HCI_CMD_CTLR_SET_PERIODIC_ADV_ENABLE:
			res = sdc_hci_cmd_le_set_periodic_adv_enable((const sdc_hci_cmd_le_set_periodic_adv_enable_t*)pParam);
			break;

		// Periodic Advertising with Responses. All four return the handle
		// they were given alongside the status, which the callers do not read
		// back since it is the one they asked for.
		case BT_HCI_CMD_CTLR_SET_PERIODIC_ADV_PARAM_V2:
			{
				res = sdc_hci_cmd_le_set_periodic_adv_params_v2((const sdc_hci_cmd_le_set_periodic_adv_params_v2_t*)pParam, &advParams);
				if (pRet != nullptr && RetLen > 0)
				{
					memcpy(pRet, &advParams, RetLen < sizeof(advParams) ? RetLen : sizeof(advParams));
				}
			}
			break;

		case BT_HCI_CMD_CTLR_SET_PERIODIC_ADV_SUBEVENT_DATA:
			{
				res = sdc_hci_cmd_le_set_periodic_adv_subevent_data((const sdc_hci_cmd_le_set_periodic_adv_subevent_data_t*)pParam, &subeventData);
				if (pRet != nullptr && RetLen > 0)
				{
					memcpy(pRet, &subeventData, RetLen < sizeof(subeventData) ? RetLen : sizeof(subeventData));
				}
			}
			break;

		default:
			return BT_HCI_CMD_SDC_NOT_FOUND;
	}

	return res;
}

// SDC command executor, the BtHciCtlrCommand of this port. The SDC HCI command
// interface is typed, not raw: each opcode maps to a sdc_hci_cmd_* wrapper. The
// generic parameters are the standard HCI wire layout, which matches the SDC
// command struct, so they cast directly. The wrappers are synchronous, so this
// returns the status inline; the generic command credit and match path is used
// only by a controller behind a link.
static uint8_t BtHciSdcCommand(BtHciDevice_t * const pDev, uint16_t OpCode, const void *pParam, uint8_t ParamLen, void *pRet, uint8_t RetLen)
{
	// Only one response is used per command. Share its stack storage; the
	// placement construction selects a typed response without allocating memory.
	union {
		sdc_hci_cmd_le_set_ext_adv_params_return_t advParams;
		sdc_hci_cmd_le_set_ext_adv_params_v2_return_t advParamsV2;
		sdc_hci_cmd_le_read_max_data_length_return_t maxDataLength;
		sdc_hci_cmd_le_encrypt_return_t encrypted;
		sdc_hci_cmd_le_rand_return_t random;
		sdc_hci_cmd_le_read_buffer_size_return_t bufferSize;
		sdc_hci_cmd_ip_read_bd_addr_return_t bdAddr;
		uint8_t addr[6];
	} ret;
	uint64_t mac;
	int32_t res;
	int i;

	// The wrappers below take the parameter block whole and know its length
	// from its type, and they reach the controller through the linked library,
	// so neither the device nor the length is read here.
	(void)pDev;
	(void)ParamLen;

	switch (OpCode)
	{
		case BT_HCI_CMD_CTLR_SET_EXT_ADV_PARAM:
			{
				new (&ret.advParams) sdc_hci_cmd_le_set_ext_adv_params_return_t;
				res = sdc_hci_cmd_le_set_ext_adv_params((const sdc_hci_cmd_le_set_ext_adv_params_t*)pParam, &ret.advParams);
				if (pRet != nullptr && RetLen > 0)
				{
					memcpy(pRet, &ret.advParams, RetLen < sizeof(ret.advParams) ? RetLen : sizeof(ret.advParams));
				}
			}
			break;

		// Advertising Coding Selection. [v2] is a separate entry point, and
		// like [v1] it returns the selected transmit power.
		case BT_HCI_CMD_CTLR_SET_EXT_ADV_PARAM_V2:
			{
				new (&ret.advParamsV2) sdc_hci_cmd_le_set_ext_adv_params_v2_return_t;
				res = sdc_hci_cmd_le_set_ext_adv_params_v2((const sdc_hci_cmd_le_set_ext_adv_params_v2_t*)pParam, &ret.advParamsV2);
				if (pRet != nullptr && RetLen > 0)
				{
					memcpy(pRet, &ret.advParamsV2, RetLen < sizeof(ret.advParamsV2) ? RetLen : sizeof(ret.advParamsV2));
				}
			}
			break;

		case BT_HCI_CMD_CTLR_SET_HOST_FEATURE:
			res = sdc_hci_cmd_le_set_host_feature((const sdc_hci_cmd_le_set_host_feature_t*)pParam);
			break;

		case BT_HCI_CMD_CTLR_SET_EXT_ADV_DATA:
			res = sdc_hci_cmd_le_set_ext_adv_data((const sdc_hci_cmd_le_set_ext_adv_data_t*)pParam);
			break;

		case BT_HCI_CMD_CTLR_SET_EXT_SCAN_RESP_DATA:
			res = sdc_hci_cmd_le_set_ext_scan_response_data((const sdc_hci_cmd_le_set_ext_scan_response_data_t*)pParam);
			break;

		case BT_HCI_CMD_CTLR_SET_EXT_ADV_ENABLE:
			res = sdc_hci_cmd_le_set_ext_adv_enable((const sdc_hci_cmd_le_set_ext_adv_enable_t*)pParam);
			break;

		case BT_HCI_CMD_CTLR_SET_ADV_SET_RAND_ADDR:
			res = sdc_hci_cmd_le_set_adv_set_random_address((const sdc_hci_cmd_le_set_adv_set_random_address_t*)pParam);
			break;

		case BT_HCI_CMD_CTLR_SET_RANDOM_ADDR:
			res = sdc_hci_cmd_le_set_random_address((const sdc_hci_cmd_le_set_random_address_t*)pParam);
			break;

		case BT_HCI_CMD_CTLR_READ_MAX_DATA_LEN:
			{
				new (&ret.maxDataLength) sdc_hci_cmd_le_read_max_data_length_return_t;
				res = sdc_hci_cmd_le_read_max_data_length(&ret.maxDataLength);
				if (pRet != nullptr && RetLen > 0)
				{
					memcpy(pRet, &ret.maxDataLength, RetLen < sizeof(ret.maxDataLength) ? RetLen : sizeof(ret.maxDataLength));
				}
			}
			break;

		case BT_HCI_CMD_CTLR_WRITE_SUGG_DEFAULT_DATA_LEN:
			res = sdc_hci_cmd_le_write_suggested_default_data_length((const sdc_hci_cmd_le_write_suggested_default_data_length_t*)pParam);
			break;

		case BT_HCI_CMD_CTLR_SET_EVENT_MASK:
			res = sdc_hci_cmd_le_set_event_mask((const sdc_hci_cmd_le_set_event_mask_t*)pParam);
			break;

		case BT_HCI_CMD_BASEBAND_SET_EVENT_MASK:
			res = sdc_hci_cmd_cb_set_event_mask((const sdc_hci_cmd_cb_set_event_mask_t*)pParam);
			break;

		case BT_HCI_CMD_BASEBAND_SET_EVENT_MASK_PAGE2:
			res = sdc_hci_cmd_cb_set_event_mask_page_2((const sdc_hci_cmd_cb_set_event_mask_page_2_t*)pParam);
			break;

		case BT_HCI_CMD_CTLR_ENCRYPT:
			{
				new (&ret.encrypted) sdc_hci_cmd_le_encrypt_return_t;
				res = sdc_hci_cmd_le_encrypt((const sdc_hci_cmd_le_encrypt_t*)pParam, &ret.encrypted);
				if (pRet != nullptr && RetLen > 0)
				{
					memcpy(pRet, &ret.encrypted, RetLen < sizeof(ret.encrypted) ? RetLen : sizeof(ret.encrypted));
				}
			}
			break;

		case BT_HCI_CMD_CTLR_RAND:
			{
				new (&ret.random) sdc_hci_cmd_le_rand_return_t;
				res = sdc_hci_cmd_le_rand(&ret.random);
				if (pRet != nullptr && RetLen > 0)
				{
					memcpy(pRet, &ret.random, RetLen < sizeof(ret.random) ? RetLen : sizeof(ret.random));
				}
			}
			break;

		case BT_HCI_CMD_CTLR_READ_BUFF_SIZE:
			{
				// What the controller was configured with above, so the host
				// sizes its ACL fragmentation and credits from the same source
				// whatever controller it runs on.
				new (&ret.bufferSize) sdc_hci_cmd_le_read_buffer_size_return_t;
				res = sdc_hci_cmd_le_read_buffer_size(&ret.bufferSize);
				if (pRet != nullptr && RetLen > 0)
				{
					memcpy(pRet, &ret.bufferSize, RetLen < sizeof(ret.bufferSize) ? RetLen : sizeof(ret.bufferSize));
				}
			}
			break;

		case BT_HCI_CMD_VS_ISYST_READ_STATIC_ADDR:
			{
				// What identifies this device is the factory address in the
				// FICR, returned with the two top bits set as a static random
				// address, the one every nRF5x build has advertised with. The
				// same answer HciController gives to this I-SYST command, so
				// the host asks the one question of every controller.
				mac = nrf_get_mac_address();
				for (i = 0; i < 6; i++)
				{
					ret.addr[i] = (uint8_t)(mac >> (8 * i));
				}
				if (pRet != nullptr && RetLen > 0)
				{
					memcpy(pRet, ret.addr, RetLen < sizeof(ret.addr) ? RetLen : sizeof(ret.addr));
				}
				res = 0;
			}
			break;

		case BT_HCI_CMD_INFO_READ_BD_ADDR:
			{
				// The public address, which the controller has only when one
				// was programmed into it; all zeros otherwise, and the host
				// falls back on the static address above.
				new (&ret.bdAddr) sdc_hci_cmd_ip_read_bd_addr_return_t;
				res = sdc_hci_cmd_ip_read_bd_addr(&ret.bdAddr);
				if (pRet != nullptr && RetLen > 0)
				{
					memcpy(pRet, &ret.bdAddr, RetLen < sizeof(ret.bdAddr) ? RetLen : sizeof(ret.bdAddr));
				}
			}
			break;

		default:
			// Not a command of the base set, try the installed groups
			res = BT_HCI_CMD_SDC_NOT_FOUND;
			if (s_pBtHciCmdSdcLink != nullptr)
			{
				res = s_pBtHciCmdSdcLink(OpCode, pParam, pRet, RetLen);
			}
			if (res == BT_HCI_CMD_SDC_NOT_FOUND && s_pBtHciCmdSdcScan != nullptr)
			{
				res = s_pBtHciCmdSdcScan(OpCode, pParam, pRet, RetLen);
			}
			if (res == BT_HCI_CMD_SDC_NOT_FOUND && s_pBtHciCmdSdcPadv != nullptr)
			{
				res = s_pBtHciCmdSdcPadv(OpCode, pParam, pRet, RetLen);
			}
			if (res == BT_HCI_CMD_SDC_NOT_FOUND)
			{
				return 0xFF;
			}
			break;
	}

	// Propagate the controller status byte. The sdc_hci_cmd_* wrappers return
	// the HCI status, 0 on success, and a caller needs the actual code to tell
	// a rejected parameter from a set the controller has no room for. Flatten
	// only a value that is not a status byte, which the uint8_t return already
	// bounds, so 0xFF here means an out of range internal result.
	return (res >= 0 && res <= 0xFF) ? (uint8_t)res : 0xFF;
}

uint8_t BtHciCtlrCommand(BtHciDevice_t * const pDev, uint16_t OpCode, const void *pParam, uint8_t ParamLen, void *pRet, uint8_t RetLen)
{
	uint32_t state;
	uint8_t res;

	if (!BtHciSdcEnter(&state))
	{
		return BT_HCI_ERR_COMMAND_DISALLOWED;
	}
	res = BtHciSdcCommand(pDev, OpCode, pParam, ParamLen, pRet, RetLen);
	BtHciSdcLeave(state);
	return res;
}

int32_t BtHciCtlrMemPoolSizeNeeded(void)
{
	return s_BtStackSdcMemNeeded;
}

// Enable periodic advertising in the controller. Has to run before the
// controller is configured and after sdc_support_ext_adv.
void BtHciCtlrPeriodicAdvSupport(void)
{
	s_pBtHciCmdSdcPadv = BtHciCmdSdcPadv;

	// Periodic advertising in the Advertising state.
	sdc_support_le_periodic_adv();
	// Periodic advertising with responses, the advertiser half. Separate
	// from the line above: enabling plain periodic advertising leaves the
	// four PAwR commands refused, which is what made a train run while a
	// subevent could never be configured.
	sdc_support_le_periodic_adv_with_rsp();
}

// Peripheral link features of the controller. Reached only through the
// registered callback, which BtHciCtlrPeripheralSupport sets, so a build that
// never has a link does not reference this part of the controller library.
static void BtHciCtlrSdcPeripheralSupport(void)
{
	sdc_support_peripheral();
	sdc_support_dle_peripheral();
	sdc_support_phy_update_peripheral();
	sdc_support_le_power_control_peripheral();
	sdc_support_le_conn_cte_rsp_peripheral();
}

void BtHciCtlrPeripheralSupport(void)
{
	s_pBtHciCtlrSdcPeripheral = BtHciCtlrSdcPeripheralSupport;
}

uint32_t BtSmpMsTick(void)
{
	if (s_BtHciCtlrSdcTimer.GetTickCount == nullptr)
	{
		// Timer not started
		return 0;
	}

	return TimerGetMilisecond(&s_BtHciCtlrSdcTimer);
}

uint32_t BtGattMsTick(void)
{
	return BtSmpMsTick();
}

void BtHciCtlrLinkSupport(void)
{
	s_pBtHciCmdSdcLink = BtHciCmdSdcLink;

	// The clock the link timeouts run on. The device timer and not the Timer
	// class: the class initializes through TimerInit, which links the high
	// frequency timer driver along with the low frequency one.
	if (s_BtHciCtlrSdcTimer.GetTickCount == nullptr)
	{
		nRFxLFTimerInit(&s_BtHciCtlrSdcTimer, &s_BtHciCtlrSdcTimerCfg);
	}
}

// P-256 key agreement for LE Secure Connections. The SDC runs on several
// families with different P-256 hardware, selected at compile time:
//   nRF54L15            : CRACEN            -> Ba414ep (hardware)
//   nRF52840            : CryptoCell CC310  -> CryptoCc3xx (hardware)
//   nRF52832            : no accelerator    -> CryptoUecc (software)
//   nRF5340 (net core)  : CC312 is on the app core secure domain, not
//                         reachable from the network core -> CryptoUecc
//   nRF54H20 radio core : CRACEN is in the secure domain -> CryptoUecc
// Randomness comes from the Nordic hardware RNG. Linked only when the
// security module references it.
KeyAgreeEngine *BtHciCtlrKeyAgreeEngine(void)
{
	KeyAgreeEngine *pEcdh = nullptr;
#if defined(NRF54L15_XXAA)
	static Ba414ep s_Ecdh;								// CRACEN engine object
	if (s_Ecdh.Init(CracenIntrfInstance(), CryptoRngNrfInstance()))
	{
		pEcdh = &s_Ecdh;
		DEBUG_PRINTF("Crypto ECDH engine: Ba414ep (CRACEN hardware P-256)\r\n");
	}
#elif defined(NRF52840_XXAA)
	alignas(CryptoCc3xx) static uint8_t s_CryptoEcdhMem[CRYPTO_CC3XX_MEMSIZE];
	pEcdh = CryptoCc3xxCreate(s_CryptoEcdhMem, sizeof(s_CryptoEcdhMem),
							 CryptoRngNrfInstance());
	if (pEcdh != nullptr)
	{
		DEBUG_PRINTF("Crypto ECDH engine: CryptoCc3xx (CC310 hardware P-256)\r\n");
	}
#else
	alignas(uint64_t) static uint8_t s_CryptoEcdhMem[CRYPTO_UECC_MEMSIZE];
	pEcdh = CryptoUeccCreate(s_CryptoEcdhMem, sizeof(s_CryptoEcdhMem),
							 CryptoRngNrfInstance());
	if (pEcdh != nullptr)
	{
		DEBUG_PRINTF("Crypto ECDH engine: CryptoUecc (software P-256)\r\n");
	}
#endif

	return pEcdh;
}

// Enable the scan, periodic sync and central features of the controller.
// Has to run before the controller is configured. Kept out of
// BtHciCtlrEnable so that only a build with the scan module references this
// part of the controller library.
void BtHciCtlrCentralSupport(void)
{
	s_pBtHciCmdSdcScan = BtHciCmdSdcScan;

	sdc_support_scan();
	sdc_support_ext_scan();
	// Periodic advertising in the Synchronization state, which is the
	// receiving side: an observer syncs to a train, an advertiser
	// transmits one. This was in the peripheral branch above, where the
	// prerequisite sdc.h states for it, sdc_support_ext_scan(), is never
	// called, so an observer build did not enable it at all and Create
	// Sync would have been refused by the controller.
	sdc_support_le_periodic_sync();
	// The responder half of PAwR, which is what lets a synchronized device
	// answer a subevent rather than only receive it.
	sdc_support_le_periodic_sync_with_rsp();
	sdc_support_central();
	sdc_support_ext_central();
	sdc_support_dle_central();
	sdc_support_phy_update_central();
	sdc_support_le_power_control_central();
	sdc_support_le_conn_cte_rsp_central();
}

static void BtStackSdcAssert(const char * file, const uint32_t line)
{
	// Both are read by the trace, which a build without DEBUG_ENABLE compiles
	// away. The halt below is what the fault handler is for either way.
	(void)file;
	(void)line;

	DEBUG_PRINTF("SDC Fault: %s, %d\n", file, line);
	while(1);
}

// Controller entropy source. The SoftDevice Controller draws its entropy pool
// through this fixed-signature callback; it routes to the Nordic hardware RNG
// (CryptoRngNrf): a CRACEN CTR-DRBG seeded from the CRACEN TRNG on nRF54L, the
// NRF_RNG peripheral on nRF52/53/91. This removes the libc rand path so BLE
// pairing, SMP, OOB and key material never draw from a software PRNG. The build
// must link the Nordic RNG (rng_nrfx.cpp); a part without an RNG peripheral does
// not link. The nRF54H20 radio core is such a part until the secure domain
// entropy service is integrated.
//
// sdc_rand_source_t once had a priority pair alongside the poll callback. It
// holds only rand_poll now, so the two getters written for it had no caller
// left and are gone with the initializer lines that named them.
static void BtStackRandPrioLowGetBlocking(uint8_t *pBuff, uint8_t Len)
{
	// Fail closed: the poll source must not report weak entropy. Retry until the
	// hardware RNG delivers, rather than proceeding with an unfilled buffer.
	while (CryptoRngNrfInstance()->Random(pBuff, Len) != CRYPTO_STATUS_OK)
	{
	}
}

static void BtStackSdcCB()
{
	if (s_pBtHciCtlrSdc != nullptr && s_pBtHciCtlrSdc->OnWake != nullptr)
	{
		s_pBtHciCtlrSdc->OnWake();
	}

	BtHciCtlrProcess(s_pBtHciCtlrSdc);
}

static void BtHciCtlrSdcEventConfig(void)
{
	sdc_hci_cmd_vs_event_length_set_t eventLength = {
		.event_length_us = 11250,
	};
	sdc_hci_cmd_vs_conn_event_extend_t extend = {
		.enable = 1,
	};
	uint32_t state;
	uint8_t lengthStatus;
	uint8_t extendStatus;

	if (BtHciSdcEnter(&state) == false)
	{
		SDC_INIT_PRINTF("SDC: event tuning unavailable; keeping controller defaults\r\n");
		return;
	}
	lengthStatus = sdc_hci_cmd_vs_event_length_set(&eventLength);
	extendStatus = sdc_hci_cmd_vs_conn_event_extend(&extend);
	BtHciSdcLeave(state);
	if (lengthStatus != 0 || extendStatus != 0)
	{
		SDC_INIT_PRINTF("SDC: event tuning status length=0x%02x extension=0x%02x\r\n",
			lengthStatus, extendStatus);
	}
	else
	{
		SDC_INIT_PRINTF("SDC: event budget 11250 us, extension enabled\r\n");
	}
}

// SDC bring-up, reached from the generic BtHciCtlrEnable once BtHciCtlrInit
// has succeeded. The argument checks and the init gate live there now, so this
// starts from a device that is already wired.
bool BtHciCtlrStart(BtHciCtlrDev_t * const pDev, const BtHciCtlrCfg_t *pCfg)
{
	sdc_rand_source_t rand_functions = {
		.rand_poll = BtStackRandPrioLowGetBlocking
	};
	sdc_cfg_t cfg;
	int32_t res;
	int32_t ram = 0;
	int arb;
	uint32_t state;

	if (pDev == nullptr || pCfg == nullptr || BtHciCtlrInUse())
	{
		return false;
	}

	// MPSL first. sdc_init answers -NRF_EPERM when MPSL is not up, and it used
	// to run 188 lines ahead of MpslInit, so it had been returning that error
	// on every boot. The result was assigned and never read, which is why
	// nothing showed until the result was checked.
	SDC_INIT_PRINTF("SDC: MpslInit\r\n");
	// MPSL also owns shared clocks and remains initialized after controller
	// shutdown or a later startup failure. Do not initialize it a second time.
	if (nRFxMpslActive() == false && MpslInit() == false)
	{
		BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_MPSL_INIT, 0);
		SDC_INIT_PRINTF("MpslInit failed\r\n");

		return false;
	}

	// sdc_init returns -NRF_EINVAL or -NRF_EPERM (MPSL not up, or the low
	// frequency clock accuracy is not good enough). Everything below operates
	// on a controller that was never initialised, so stop here rather than
	// carry on and fail somewhere less obvious.
	SDC_INIT_PRINTF("SDC: sdc_init\r\n");
	res = sdc_init(BtStackSdcAssert);
	if (res != 0)
	{
		BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_CTLR_INIT, res);
		SDC_INIT_PRINTF("sdc_init failed %d\r\n", (int)res);

		return false;
	}

	//sdc_hci_cmd_cb_reset();

	// Without an entropy source the controller cannot produce the random
	// numbers pairing and private addresses need. sdc_enable does refuse to
	// start in that case, but failing here names the cause.
	SDC_INIT_PRINTF("SDC: random source register\r\n");
	res = sdc_rand_source_register(&rand_functions);
	if (res != 0)
	{
		SDC_INIT_PRINTF("sdc_rand_source_register failed %d\r\n", (int)res);

		return false;
	}

	// The sdc_support_* calls below are not checked. What they document is a
	// call order error, returned when they run after sdc_cfg_set or
	// sdc_enable, and the order here is fixed. Their return type also differs
	// between nrfxlib versions, so nothing should depend on the value.
	sdc_support_le_2m_phy();
	sdc_support_le_coded_phy();
	//sdc_support_le_power_control();

	if (pCfg->Role & (BT_GAP_ROLE_PERIPHERAL | BT_GAP_ROLE_BROADCASTER))
	{
		// Config for peripheral role
		sdc_support_adv();
		sdc_support_ext_adv();
		// Periodic advertising is enabled by BtHciCtlrPeriodicAdvSupport,
		// reached only through the pointer the periodic advertising module
		// defines. An application that advertises periodically calls
		// BtPadvInit, which links that module. Without it the reference stays
		// unresolved and the controller code for it is not linked. sdc.h
		// requires sdc_support_ext_adv() first, which is the line above.
		if (&g_pBtHciCtlrPeriodicAdvSupport != nullptr)
		{
			g_pBtHciCtlrPeriodicAdvSupport();
		}
		if (pCfg->Role & BT_GAP_ROLE_PERIPHERAL)
		{
			// Link features are enabled only when connection support asked
			// for them with BtHciCtlrPeripheralSupport before this point.
			if (s_pBtHciCtlrSdcPeripheral == nullptr)
			{
				BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_PERIPHERAL_SUPPORT, (int32_t)pCfg->Role);
				SDC_INIT_PRINTF("peripheral role asked but BtHciCtlrPeripheralSupport was not called\r\n");

				return false;
			}
			s_pBtHciCtlrSdcPeripheral();
		}
	}
	if (pCfg->Role & (BT_GAP_ROLE_CENTRAL | BT_GAP_ROLE_OBSERVER))
	{
		// Config for central role.
		// The scan, sync and central features of the controller are enabled
		// by BtHciCtlrCentralSupport, reached only through the pointer the
		// scan module defines. A central or observer application calls
		// BtAppScanInit, which links that module. Without it this is a weak
		// reference that stays unresolved, and the controller code for these
		// features is not linked at all.
		if (&g_pBtHciCtlrCentralSupport == nullptr)
		{
			BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_CENTRAL_SUPPORT, (int32_t)pCfg->Role);
			SDC_INIT_PRINTF("central/observer role asked but the scan module is not linked\r\n");

			return false;
		}
		g_pBtHciCtlrCentralSupport();
	}

	// Reserve max always. It seems sdc lib is not capable of changing it in runtime
	cfg.buffer_cfg.rx_packet_size = pCfg->MaxDataLen;
	cfg.buffer_cfg.tx_packet_size = pCfg->MaxDataLen;
	cfg.buffer_cfg.rx_packet_count = pCfg->RxPktCount;
	cfg.buffer_cfg.tx_packet_count = pCfg->TxPktCount;

	SDC_INIT_PRINTF("sdc_cfg_set\r\n");

	ram = sdc_cfg_set(SDC_DEFAULT_RESOURCE_CFG_TAG,
				       	  SDC_CFG_TYPE_BUFFER_CFG,
						  &cfg);
	if (ram < 0)
	{
		BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_CFG_SET, (int32_t)SDC_CFG_TYPE_BUFFER_CFG);
		SDC_INIT_PRINTF("sdc_cfg_set SDC_CFG_TYPE_BUFFER_CFG failed %d\r\n", (int)ram);

		return false;
	}


	if (pCfg->Role & (BT_GAP_ROLE_PERIPHERAL | BT_GAP_ROLE_BROADCASTER))
	{
		// Config for peripheral role
		// A broadcaster that is not also a peripheral never has a link, so
		// no link memory is reserved for it.
		cfg.peripheral_count.count = (pCfg->Role & BT_GAP_ROLE_PERIPHERAL) ?
									 pCfg->CentralDevMax : 0;

		ram = sdc_cfg_set(SDC_DEFAULT_RESOURCE_CFG_TAG,
					       	  SDC_CFG_TYPE_PERIPHERAL_COUNT,
							  &cfg);
		if (ram < 0)
		{
			BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_CFG_SET, (int32_t)SDC_CFG_TYPE_PERIPHERAL_COUNT);
			SDC_INIT_PRINTF("sdc_cfg_set SDC_CFG_TYPE_PERIPHERAL_COUNT failed %d\r\n", (int)ram);

			return false;
		}

		cfg.adv_count.count = 1;

		ram = sdc_cfg_set(SDC_DEFAULT_RESOURCE_CFG_TAG,
							  SDC_CFG_TYPE_ADV_COUNT,
							  &cfg);
		if (ram < 0)
		{
			BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_CFG_SET, (int32_t)SDC_CFG_TYPE_ADV_COUNT);
			SDC_INIT_PRINTF("sdc_cfg_set SDC_CFG_TYPE_ADV_COUNT failed %d\r\n", (int)ram);

			return false;
		}

		cfg.adv_buffer_cfg.max_adv_data = 255;

		ram = sdc_cfg_set(SDC_DEFAULT_RESOURCE_CFG_TAG,
							  SDC_CFG_TYPE_ADV_BUFFER_CFG,
							  &cfg);
		if (ram < 0)
		{
			BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_CFG_SET, (int32_t)SDC_CFG_TYPE_ADV_BUFFER_CFG);
			SDC_INIT_PRINTF("sdc_cfg_set SDC_CFG_TYPE_ADV_BUFFER_CFG failed %d\r\n", (int)ram);

			return false;
		}

		// Periodic advertising sets. The controller allocates none unless it is
		// told to, so sdc_support_le_periodic_adv() alone leaves every periodic
		// advertising command refused for want of a set to act on.
		if (pCfg->PeriodicAdvCount > 0)
		{
			cfg.periodic_adv_count.count = pCfg->PeriodicAdvCount;

			ram = sdc_cfg_set(SDC_DEFAULT_RESOURCE_CFG_TAG,
							  SDC_CFG_TYPE_PERIODIC_ADV_COUNT,
							  &cfg);
			if (ram < 0)
			{
				BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_CFG_SET, (int32_t)SDC_CFG_TYPE_PERIODIC_ADV_COUNT);
				SDC_INIT_PRINTF("sdc_cfg_set SDC_CFG_TYPE_PERIODIC_ADV_COUNT failed %d\r\n", (int)ram);

				return false;
			}
		}

		// Sets carrying responses, and the buffers the responses arrive in. The
		// count is separate from the one above because a PAwR set costs the
		// response buffers as well.
		if (pCfg->PawrAdvCount > 0)
		{
			cfg.periodic_adv_rsp_count.count = pCfg->PawrAdvCount;

			ram = sdc_cfg_set(SDC_DEFAULT_RESOURCE_CFG_TAG,
							  SDC_CFG_TYPE_PERIODIC_ADV_RSP_COUNT,
							  &cfg);
			if (ram < 0)
			{
				BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_CFG_SET, (int32_t)SDC_CFG_TYPE_PERIODIC_ADV_RSP_COUNT);
				SDC_INIT_PRINTF("sdc_cfg_set SDC_CFG_TYPE_PERIODIC_ADV_RSP_COUNT failed %d\r\n", (int)ram);

				return false;
			}

			cfg.periodic_adv_rsp_buffer_cfg.tx_buffer_count = BT_SDC_PAWR_TX_BUFFER_COUNT;
			cfg.periodic_adv_rsp_buffer_cfg.max_tx_data_size = BT_SDC_PAWR_TX_DATA_SIZE;
			cfg.periodic_adv_rsp_buffer_cfg.rx_buffer_count = BT_SDC_PAWR_RX_BUFFER_COUNT;

			ram = sdc_cfg_set(SDC_DEFAULT_RESOURCE_CFG_TAG,
							  SDC_CFG_TYPE_PERIODIC_ADV_RSP_BUFFER_CFG,
							  &cfg);
			if (ram < 0)
			{
				BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_CFG_SET, (int32_t)SDC_CFG_TYPE_PERIODIC_ADV_RSP_BUFFER_CFG);
				SDC_INIT_PRINTF("sdc_cfg_set SDC_CFG_TYPE_PERIODIC_ADV_RSP_BUFFER_CFG failed %d\r\n", (int)ram);

				return false;
			}
		}
	}

	if (pCfg->Role & (BT_GAP_ROLE_CENTRAL | BT_GAP_ROLE_OBSERVER))
	{
		// Config for central role
		cfg.central_count.count = pCfg->PeriphDevMax;
		ram = sdc_cfg_set(SDC_DEFAULT_RESOURCE_CFG_TAG,
					       	  SDC_CFG_TYPE_CENTRAL_COUNT,
							  &cfg);
		if (ram < 0)
		{
			BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_CFG_SET, (int32_t)SDC_CFG_TYPE_CENTRAL_COUNT);
			SDC_INIT_PRINTF("sdc_cfg_set SDC_CFG_TYPE_CENTRAL_COUNT failed %d\r\n", (int)ram);

			return false;
		}


		cfg.scan_buffer_cfg.count = 10;

		ram = sdc_cfg_set(SDC_DEFAULT_RESOURCE_CFG_TAG,
						  SDC_CFG_TYPE_SCAN_BUFFER_CFG,
						  &cfg);
		if (ram < 0)
		{
			BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_CFG_SET, (int32_t)SDC_CFG_TYPE_SCAN_BUFFER_CFG);
			SDC_INIT_PRINTF("sdc_cfg_set SDC_CFG_TYPE_SCAN_BUFFER_CFG failed %d\r\n", (int)ram);

			return false;
		}

		// Trains this device can be synchronized to, and the buffers their
		// reports arrive in. Without a count the controller has nothing to hold
		// a train in and Create Sync is refused.
		if (pCfg->PeriodicSyncCount > 0)
		{
			cfg.periodic_sync_count.count = pCfg->PeriodicSyncCount;

			ram = sdc_cfg_set(SDC_DEFAULT_RESOURCE_CFG_TAG,
							  SDC_CFG_TYPE_PERIODIC_SYNC_COUNT,
							  &cfg);
			if (ram < 0)
			{
				BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_CFG_SET, (int32_t)SDC_CFG_TYPE_PERIODIC_SYNC_COUNT);
				SDC_INIT_PRINTF("sdc_cfg_set SDC_CFG_TYPE_PERIODIC_SYNC_COUNT failed %d\r\n", (int)ram);

				return false;
			}

			cfg.periodic_sync_buffer_cfg.count = BT_SDC_PSYNC_BUFFER_COUNT;

			ram = sdc_cfg_set(SDC_DEFAULT_RESOURCE_CFG_TAG,
							  SDC_CFG_TYPE_PERIODIC_SYNC_BUFFER_CFG,
							  &cfg);
			if (ram < 0)
			{
				BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_CFG_SET, (int32_t)SDC_CFG_TYPE_PERIODIC_SYNC_BUFFER_CFG);
				SDC_INIT_PRINTF("sdc_cfg_set SDC_CFG_TYPE_PERIODIC_SYNC_BUFFER_CFG failed %d\r\n", (int)ram);

				return false;
			}
		}

		// Transmit buffers for answering a subevent. A responder that syncs to
		// a PAwR train without these receives it and cannot reply.
		if (pCfg->PawrSyncCount > 0)
		{
			cfg.periodic_sync_rsp_tx_buffer_cfg.count = pCfg->PawrSyncCount;

			ram = sdc_cfg_set(SDC_DEFAULT_RESOURCE_CFG_TAG,
							  SDC_CFG_TYPE_PERIODIC_SYNC_RSP_TX_BUFFER_CFG,
							  &cfg);
			if (ram < 0)
			{
				BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_CFG_SET, (int32_t)SDC_CFG_TYPE_PERIODIC_SYNC_RSP_TX_BUFFER_CFG);
				SDC_INIT_PRINTF("sdc_cfg_set SDC_CFG_TYPE_PERIODIC_SYNC_RSP_TX_BUFFER_CFG failed %d\r\n", (int)ram);

				return false;
			}
		}
	}

	// ram is the pool size the configuration above needs, reported by the last
	// sdc_cfg_set. It is non-negative here because every call was checked, but
	// compare as a signed value so a negative one cannot convert to a huge
	// unsigned and pass.
	s_BtStackSdcMemNeeded = ram;
	SDC_INIT_PRINTF("SDC: pool needed=%d available=%u\r\n",
		(int)ram, (unsigned)g_BtHciCtlrMemPool.Size);

	if (g_BtHciCtlrMemPool.pMem == nullptr ||
		((uintptr_t)g_BtHciCtlrMemPool.pMem & 7U) != 0 ||
		(int32_t)g_BtHciCtlrMemPool.Size < ram)
	{
		// Missing, not aligned on 8 bytes, or too small
		BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_MEM_POOL, ram);
		SDC_INIT_PRINTF("sdc mem pool too small: have %d need %d\r\n",
					 (int)g_BtHciCtlrMemPool.Size, (int)ram);

		return false;
	}

	// The radio is about to run, so the memory controller stops being ours
	// alone. Offer the timeslot session as its arbiter; without this a write
	// would go straight at the controller while the link is live.
	SDC_INIT_PRINTF("SDC: MpslNvmArbiterStart\r\n");
	arb = MpslNvmArbiterStart();
	if (arb != 0)
	{
		BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_ARBITER, (int32_t)arb);
		SDC_INIT_PRINTF("MpslNvmArbiterStart failed %d\r\n", arb);

		return false;
	}

	// Enable BLE stack.

	SDC_INIT_PRINTF("sdc_enable\r\n");

	if (!BtHciSdcEnter(&state))
	{
		MpslNvmArbiterStop();
		return false;
	}
	res = sdc_enable(BtStackSdcCB, g_BtHciCtlrMemPool.pMem);
	if (res == 0)
	{
		// Bind before unmasking MPSL's low priority callback.
		s_pBtHciCtlrSdc = pDev;
		pDev->Send = BtHciCtlrSendData;
		pDev->DevIntrf.PowerOff = BtHciCtlrSdcPowerOff;
	}
	BtHciSdcLeave(state);
	if (res != 0)
	{
		BtHciCtlrErrorSet(BT_HCI_CTLR_ERROR_CTLR_ENABLE, (int32_t)res);
		SDC_INIT_PRINTF("sdc_enable failed %d\r\n", (int)res);

		// The radio never started, so the timeslot session opened above has
		// nothing to arbitrate against. Close it, or the memory controller
		// keeps going through a session that will never see a radio event.
		MpslNvmArbiterStop();

		return false;
	}

	// Connection scheduling is optional tuning, not controller initialization.
	// Broadcasters and observers have no ACL connection events to configure.
	// A refused hint leaves the controller's existing setting in use.
	if (pCfg->Role & (BT_GAP_ROLE_PERIPHERAL | BT_GAP_ROLE_CENTRAL))
	{
		BtHciCtlrSdcEventConfig();
	}

	// Default TX power of advertising and links. The SDC has its own entry
	// point for it; a controller behind a link needs a vendor command.
	(void)BtHciSdcEnter(&state);
	sdc_default_tx_power_set(pCfg->TxPower);
	BtHciSdcLeave(state);

// No FPU exception interrupt on the nRF54L and on the nRF54H20 radio core
#if !defined(NRF54L15_XXAA) && !defined(NRF54LM20A_XXAA) && !defined(NRF54LM20B_XXAA) && \
	!defined(NRF54H20_XXAA)
#if (__FPU_USED == 1)
	// Patch for the controller and an RTOS to sleep properly when the FPU is
	// in use: a pending FPU exception keeps the core from entering sleep.
	NVIC_SetPriority(FPU_IRQn, 6);
	NVIC_ClearPendingIRQ(FPU_IRQn);
	NVIC_EnableIRQ(FPU_IRQn);
#endif
#endif

#if defined(NRF52_SERIES) && defined(NRFX_LFRC_CAL_LOG)
	// Startup marker identifies an SDC library built with LFRC diagnostics.
	// Calibration happens in System Clock; do not access CLOCK registers here.
	SDC_INIT_PRINTF("SDC: LFRC diagnostic enabled=%u external=%u completed=%lu\r\n",
		(unsigned)nRFxMpslLfclkCalibrationIsEnabled(),
		(unsigned)nRFxMpslExternalClockGet(),
		(unsigned long)nRFxMpslLfclkCalibrationCount());
#endif
	SDC_INIT_PRINTF("SDC: controller ready\r\n");
	return true;
}
