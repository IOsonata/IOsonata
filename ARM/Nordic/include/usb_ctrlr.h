/**-------------------------------------------------------------------------
@file	usb_ctrlr.h

@brief	USB controller description for Nordic parts.

Everything about the USB controllers that changes from one target to the next.
Every target that has a USB controller provides a usb_ctrlr.h of its own on its
include path, the same way it provides iopinctrl.h. Generic USB code includes
it by plain name and never switches on a vendor macro.

This file also declares the UsbCtrlr entry points usb_<mcu>.cpp
implements, so the port describes both what it is and what it provides.

The values here describe the silicon, not a class or a configuration. They are
compile-time constants so an application can size CFifo memory and DMA staging
buffers statically, before any endpoint is configured and without calling into
the stack.

Runtime APIs take DevNo. The current supported ports expose one controller,
so the capability accessors select controller zero with normal constant
expressions. They do not construct identifiers with token-pasting macros.

Packet lengths are allocation bounds: the largest packet the controller can
move on that transfer type at the fastest speed it supports. The value an
endpoint actually negotiates comes from its descriptor and may be smaller.

@author	Hoang Nguyen Hoan
@date	Sep. 3, 2026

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
#ifndef __USB_CTRLR_H__
#define __USB_CTRLR_H__

#include <stdbool.h>
#include <stdint.h>

#include "nrf.h"
#include "nrf_peripherals.h"
#if defined(NRF5340_XXAA_APPLICATION)
// The application-core configuration selects secure/nonsecure peripherals.
#include "nrfx_config.h"
#endif
#include "coredev/iopincfg.h"
#include "usb/usb_def.h"

#if defined(USBD_PRESENT)
#include "cfifo.h"
#endif

#if defined(NRF52840_XXAA) && !defined(USB_CONFIG_DESC_MAXLEN)
// Existing class layouts need at most 702 bytes on this controller.
// Larger custom composites may override this when building the library.
#define USB_CONFIG_DESC_MAXLEN		768U
#endif

#ifndef NRFUSBD_ISO_TRACE
#define NRFUSBD_ISO_TRACE			0
#endif

/** @addtogroup USB
  * @{
  */

typedef enum __Usb_Ctrlr_Trans_Type {
	CONTROL = USB_ENDPATT_TRANS_CONTROL,
	ISO = USB_ENDPATT_TRANS_ISO,
	BULK = USB_ENDPATT_TRANS_BULK,
	INT = USB_ENDPATT_TRANS_INT,
} UsbCtrlrTransType_t;

#if defined(USBD_PRESENT)

// nRF52840 and nRF5340 USBD. Full speed only. Endpoint numbers 0 through 7
// are control, bulk or interrupt. Endpoint 8 is the dedicated isochronous
// endpoint in both directions.
enum {
	USB_CTRLR_CNT = 1,
	USB_HIGHSPEED_CAPABLE_0 = 0,
	USB_EPIN_CNT_0 = 8,
	USB_EPOUT_CNT_0 = 8,
	USB_CTRLR0_CONTROL_PKT_LEN_MAX = 64,
	USB_CTRLR0_BULK_PKT_LEN_MAX = 64,
	USB_CTRLR0_INT_PKT_LEN_MAX = 64,
	USB_CTRLR0_ISO_PKT_LEN_MAX = 512,
	USB_ISO_SUPPORTED_0 = 1,
	USB_ISO_EPIN_MASK_0 = (1U << 8),
	USB_ISO_EPOUT_MASK_0 = (1U << 8),
};

#elif defined(USBHS_PRESENT)

// nRF54 USBHS. High speed capable, so the bulk and interrupt bounds are the
// high-speed maxima. A full-speed host negotiates smaller packets and buffers
// sized from these constants still fit.
enum {
	USB_CTRLR_CNT = 1,
	USB_HIGHSPEED_CAPABLE_0 = 1,
	USB_EPIN_CNT_0 = 16,
	USB_EPOUT_CNT_0 = 16,
	USB_CTRLR0_CONTROL_PKT_LEN_MAX = 64,
	USB_CTRLR0_BULK_PKT_LEN_MAX = 512,
	USB_CTRLR0_INT_PKT_LEN_MAX = 1024,
	USB_CTRLR0_ISO_PKT_LEN_MAX = 1024,
	USB_ISO_SUPPORTED_0 = 1,
	USB_ISO_EPIN_MASK_0 = 0xFFFEU,
	USB_ISO_EPOUT_MASK_0 = 0xFFFEU,
};

#else
#error "usb_ctrlr: this part has no USB controller"
#endif

#define USB_EPIN_CNT(CtrlrNo) \
	((CtrlrNo) == 0 ? USB_EPIN_CNT_0 : 0)
#define USB_EPOUT_CNT(CtrlrNo) \
	((CtrlrNo) == 0 ? USB_EPOUT_CNT_0 : 0)
#define USB_HIGHSPEED_CAPABLE(CtrlrNo) \
	((CtrlrNo) == 0 ? USB_HIGHSPEED_CAPABLE_0 : 0)
#define USB_ISO_SUPPORTED(CtrlrNo) \
	((CtrlrNo) == 0 ? USB_ISO_SUPPORTED_0 : 0)
#define USB_ISO_EPIN_MASK(CtrlrNo) \
	((CtrlrNo) == 0 ? (uint32_t)USB_ISO_EPIN_MASK_0 : 0U)
#define USB_ISO_EPOUT_MASK(CtrlrNo) \
	((CtrlrNo) == 0 ? (uint32_t)USB_ISO_EPOUT_MASK_0 : 0U)
#define USB_CTRLR_PKT_LEN_MAX(CtrlrNo, TransType) \
	((CtrlrNo) != 0 ? 0 : \
	 (TransType) == CONTROL ? USB_CTRLR0_CONTROL_PKT_LEN_MAX : \
	 (TransType) == ISO ? USB_CTRLR0_ISO_PKT_LEN_MAX : \
	 (TransType) == BULK ? USB_CTRLR0_BULK_PKT_LEN_MAX : \
	 (TransType) == INT ? USB_CTRLR0_INT_PKT_LEN_MAX : 0)

#define USB_CTRLR_ISO_INIT(DevNo) UsbCtrlrIsoInit(DevNo)


//////////////////////////////////////////////////////////////////////////////
// Public. What the generic USB layer sees and what usb_<mcu>.cpp
// must implement. Helpers private to the port stay in the port source, or in
// a private section below when several port files share them.
//////////////////////////////////////////////////////////////////////////////

//
// Controller layer. Events come from the USB interrupt.
//

typedef enum __Usb_Ctrlr_Xfer_Result {
	USB_CTRLR_XFER_SUCCESS,
	USB_CTRLR_XFER_FAILED,
	USB_CTRLR_XFER_CANCELLED,
} UsbCtrlrXferResult_t;

typedef enum __Usb_Ctrlr_Evt_Type {
	USB_CTRLR_EVT_RESET,		//!< USB bus reset
	USB_CTRLR_EVT_SETUP,		//!< New EP0 SETUP request
	USB_CTRLR_EVT_DRDY,			//!< Data is ready in the device to be retrieved
	USB_CTRLR_EVT_XFER_CMPL,	//!< Endpoint transfer completed successfully
	USB_CTRLR_EVT_CANCEL,		//!< Endpoint transfer cancelled
	USB_CTRLR_EVT_SUSPEND,		//!< Bus entered suspend
	USB_CTRLR_EVT_RESUME,		//!< Bus resumed
	USB_CTRLR_EVT_SOF,			//!< Start of frame
	USB_CTRLR_EVT_ADDRESS,		//!< Hardware accepted SET_ADDRESS itself
	USB_CTRLR_EVT_XFER_FAILED,	//!< Endpoint transfer failed
} UsbCtrlrEvtType_t;

#pragma pack(push, 4)

typedef struct __Usb_Ctrlr_Xfer_Evt {
	uint8_t EpAddr;
	uint16_t Length;
	UsbCtrlrXferResult_t Result;
	const uint8_t *pBuffer;		//!< EP0 OUT bytes, valid during the callback only
} UsbCtrlrXferEvt_t;

typedef struct __Usb_Ctrlr_Evt {
	UsbCtrlrEvtType_t Type;
	union {
		UsbSetupData_t Setup;
		UsbCtrlrXferEvt_t Xfer;
		uint16_t FrameNo;
		uint8_t Address;
	};
} UsbCtrlrEvt_t;

#pragma pack(pop)

/**
 * @brief	Non-control endpoint event callback.
 *
 * Registered with UsbCtrlrEpBind. Called from the USB interrupt, or from the
 * controller call that changed the endpoint state. DRDY asks the owner for an
 * OUT destination; an owner without room supplies none and submits one with
 * UsbCtrlrEpReceive when space returns. XFER_CMPL reports success; failure and
 * cancellation use their own events.
 */
typedef void (*UsbCtrlrEpHandler_t)(UsbCtrlrEvtType_t Event,
									uint16_t Length, void *pContext);

/// What the generic layer hands the port at UsbCtrlrInit.
typedef struct __Usb_Ctrlr_Config {
	int IntPrio;					//!< Interrupt priority of the USB peripheral
	const IOPinCfg_t *pIOPinMap;	//!< Optional board USB pins
	int NbIOPins;					//!< Number of entries in pIOPinMap
	bool bLowPowerSuspend;			//!< true - Sit in USB low power while suspended
} UsbCtrlrCfg_t;

#ifdef __cplusplus
extern "C" {
#endif

bool UsbCtrlrInit(int DevNo, const UsbCtrlrCfg_t *pCfg);
bool UsbCtrlrStart(int DevNo);
void UsbCtrlrStop(int DevNo);
// Called from the process event.
void UsbCtrlrProcess(int DevNo);
#if defined(USBD_PRESENT)
static inline bool UsbCtrlrVbusDetected(int DevNo)
{
	(void)DevNo;
#if defined(NRF5340_XXAA_APPLICATION)
	return (NRF_USBREGULATOR->USBREGSTATUS &
		USBREG_USBREGSTATUS_VBUSDETECT_Msk) != 0;
#else
	return (NRF_POWER->USBREGSTATUS &
		POWER_USBREGSTATUS_VBUSDETECT_Msk) != 0;
#endif
}
#else
bool UsbCtrlrVbusDetected(int DevNo);
#endif
#if defined(USBD_PRESENT)
// This controller is full-speed only; expose that fact to USB callers.
static inline bool UsbCtrlrHighSpeed(int DevNo)
{
	(void)DevNo;
	return false;
}
#else
bool UsbCtrlrHighSpeed(int DevNo);
#endif
bool UsbCtrlrIsoInit(int DevNo);
#if defined(USBD_PRESENT)
static inline void UsbCtrlrIntEnable(int DevNo)
{
	(void)DevNo;
	NVIC_EnableIRQ(USBD_IRQn);
}

static inline void UsbCtrlrIntDisable(int DevNo)
{
	(void)DevNo;
	NVIC_DisableIRQ(USBD_IRQn);
}

static inline void UsbCtrlrConnect(int DevNo)
{
	(void)DevNo;
	NRF_USBD->USBPULLUP = 1;
}

static inline void UsbCtrlrDisconnect(int DevNo)
{
	(void)DevNo;
	NRF_USBD->USBPULLUP = 0;
}
#else
void UsbCtrlrIntEnable(int DevNo);
void UsbCtrlrIntDisable(int DevNo);
void UsbCtrlrConnect(int DevNo);
void UsbCtrlrDisconnect(int DevNo);
#endif
void UsbCtrlrRemoteWakeup(int DevNo);
void UsbCtrlrSofEnable(int DevNo, bool Enable);
#if defined(USBD_PRESENT)
// SOF only serves the ISO endpoint pair here: the controller enables it while
// that pair is open, so the core does not derive it from the descriptors.
#define USB_CTRLR_SOF_BY_ISO_OPEN	1
#endif
#if defined(USBD_PRESENT)
// USBD applies SET_ADDRESS in hardware.
static inline void UsbCtrlrSetAddress(int DevNo, uint8_t Address)
{
	(void)DevNo;
	(void)Address;
}
#else
void UsbCtrlrSetAddress(int DevNo, uint8_t Address);
#endif
bool UsbCtrlrEpOpen(int DevNo, const UsbEndPointDesc_t *pDesc);
bool UsbCtrlrIsoOpen(int DevNo, uint8_t EpNo, bool bIn, uint16_t MaxPacketSize);
bool UsbCtrlrEpOpenData(int DevNo, uint8_t EpNo, bool bIn, uint8_t Type,
						 uint16_t MaxPacketSize);
void UsbCtrlrEpClose(int DevNo, uint8_t EpNo, bool bIn);
void UsbCtrlrEpCloseAll(int DevNo);
// Bind a non-control endpoint's owner and callback during interface Init.
// Transfer buffers are supplied separately by EpReceive and EpSend.
void UsbCtrlrEpBind(int DevNo, uint8_t EpNo, bool bIn, bool bBlocking,
					 UsbCtrlrEpHandler_t Handler, void *pContext);
// Submit a non-NULL OUT DMA destination in response to DRDY. Capacity is
// writable payload space and must cover the configured endpoint MPS.
// A successful submission owns the buffer until completion or cancellation; it does not publish data to the application. One outstanding
// receive per endpoint. Returns false when the request cannot be accepted.
// Regular OUT shares the transfer queue with IN; ISO retains interval scheduling.
bool UsbCtrlrEpReceive(int DevNo, uint8_t EpNo, uint8_t *pBuffer,
						  uint16_t Capacity);
#if !defined(USBD_PRESENT)
void UsbCtrlrEpProcessEvent(int DevNo, uint8_t EpNo, bool bIn,
						 UsbCtrlrEvtType_t Event, uint16_t Value);
#endif
// EpNum is an endpoint number: device IN, host OUT. The controller schedules RX.
// pBuffer supplies the DMA source and remains owned until the completion callback.
// It may be NULL only for a zero-length transfer.
bool UsbCtrlrEpSend(int DevNo, uint8_t EpNum, uint8_t *pBuffer, uint16_t Length);
// Isochronous service-interval transfer. A non-NULL IN buffer sends one
// frame (Length may be zero for a ZLP); OUT lands in the buffer supplied
// for the ISO OUT endpoint with UsbCtrlrEpReceive.
bool UsbCtrlrIsoSend(int DevNo, uint8_t EpNum, uint8_t *pBuffer,
					 uint16_t Length);
// Bench diagnostics: copy of the controller's per-frame ISO trace ring.
// Returns the byte count and points *ppData at it; zero when the build has
// no trace (NRFUSBD_ISO_TRACE 0).
uint16_t UsbCtrlrIsoTraceSnapshot(int DevNo, uint8_t **ppData);
// IN returns bytes copied into the queue; completion notifies that it drained.
// A zero-length send queues a data ZLP; negative means it was not accepted.
int UsbCtrlrEp0Send(int DevNo, uint8_t *pBuffer, int Length);
bool UsbCtrlrEp0Status(int DevNo, uint8_t EpAddr);
void UsbCtrlrEpStall(int DevNo, uint8_t EpNo, bool bIn);
void UsbCtrlrEpClearStall(int DevNo, uint8_t EpNo, bool bIn);
size_t UsbCtrlrGetSerial(int DevNo, char *pBuff, size_t BuffLen);

#ifdef __cplusplus
}
#endif

#if defined(USBD_PRESENT)

// Shared nRF52/nRF53 USBD implementation state used by the base and optional ISO
// archive members. This is a target-family header; nRF54 USBHS does not see it.
enum
{
	NRF_USB_EP_COUNT = 9,
	NRFX_USBD_DATA_EP_COUNT = 8,
	NRFX_USBD_EP_COUNT = 9,
	NRFX_USBD_ISO_EP_NO = 8,
	NRFX_USBD_MAX_PACKET_SIZE = 64,
	NRFX_USBD_ISO_MAX_PACKET_SIZE = 512,
};

typedef struct __nRF_Usb_Ep_Registration
{
	UsbCtrlrEpHandler_t Handler;
	void *pContext;
} nRFUsbEpReg_t;

enum
{
	USBD_FLAG_SUSPENDED   = 0x01U,
	USBD_FLAG_REMOTE_WAKE = 0x02U,
	USBD_FLAG_MAC_AWAKE   = 0x04U,
};

enum
{
	NRFUSBD_ISO_IN_READY  = 0x01U,
	NRFUSBD_ISO_OUT_READY = 0x02U,
};

typedef struct __nRF_Usbd_State
{
	// Keep queue metadata at small offsets for Thumb loads/stores.
	uint8_t IntPrio;
	bool LowPowerSuspend;
	bool SofEnabled;
	bool IsoOpen;                 //!< Both EP8 directions are open.
	uint16_t IsoInDmaLen;
	uint8_t IsoDataFlag;          //!< ISO directions with data ready for DMA.
	volatile uint8_t Flags;       //!< Controller power/wake state only.
	hCFifo_t hQue;
	hCFifo_t hEp0Que;
	// Regular DMA buffers and lengths live in hQue; only ISO retains slots.
	uint8_t *pIsoBuffer[2];
	uint16_t IsoMaxPacketSize[2];
	// Non-control endpoints 1-8.
	nRFUsbEpReg_t EpReg[NRF_USB_EP_COUNT - 1][2];
	alignas(4) uint8_t Ep0Bounce[NRFX_USBD_MAX_PACKET_SIZE];
} nRFUsbdState_t;

extern nRFUsbdState_t s_Usbd;

void nRFUsbEpRegisteredEvent(uint8_t EpNum, uint8_t Dir,
							 UsbCtrlrEvtType_t Event, uint16_t Length);
// Deliver an event to a bound endpoint; used by the core for ISO SOF.
static inline void UsbCtrlrEpProcessEvent(int DevNo, uint8_t EpNo, bool bIn,
						 UsbCtrlrEvtType_t Event, uint16_t Value)
{
	(void)DevNo;
	nRFUsbEpRegisteredEvent(EpNo, bIn, Event, Value);
}
void nRFUsbdDmaUnlock(void);
void nRFUsbdResumeQueuedDmaLocked(void);
void nRFUsbdIsoComplete(uint8_t In);
void nRFUsbdIsoSofMark(void);

/** Start EasyDMA with the channel already locked by the caller. */
void nRFUsbdDmaStartLocked(volatile uint32_t *pTask,
	volatile uint32_t *pEnd);

#endif

/** @} End of group USB */

#endif
