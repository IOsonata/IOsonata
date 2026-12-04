/**-------------------------------------------------------------------------
@file	usb.cpp

@brief	Generic USB layer.

Identity, Chapter 9 and device class dispatch in one place. usb_dev.cpp held the
application entry points and usbd_core.cpp held the protocol engine, which
meant two init calls and two config structs carrying the same interrupt
priority. UsbInit() is now one call.

Bus power is not watched through a port callback. UsbProcess() polls
UsbCtrlrVbusDetected() on the level rather than the edge, because a board
already on a cable at reset never produces an edge, and reports
USB_EVT_ATTACHED and USB_EVT_DETACHED to the application itself.

DevNo is stored at init and passed to every UsbCtrlr call. The state here is
still file scope, so one controller is initialized at a time. On a part with
more than one controller (USB_CTRLR_CNT above 1), UsbInit selects the one that
runs.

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
#include <string.h>

#include "app_evt_handler.h"
#include "cfifo.h"
#include "coredev/interrupt.h"
#include "usb/usb.h"

#if defined(USB_DEBUG_TRACE) && USB_DEBUG_TRACE > 0
#include "syslog.h"
#define USB_CORE_TRACE(...) SysLogPrintf(SysLogGet(), "[USB] " __VA_ARGS__)
#else
#define USB_CORE_TRACE(...) ((void)0)
#endif

#define USB_CORE_CLASS_MAXCNT		USB_EP_CNT_MAX_ALL
#define USB_CORE_INTRF_MAXCNT		16

#define USBD_CORE_EP0_MPS_DEFAULT		64U
#define USBD_CORE_DEVICE_DESC_LEN		((uint16_t)sizeof(UsbDevDesc_t))
#define USBD_CORE_CONFIG_DESC_LEN		((uint16_t)sizeof(UsbCfgDesc_t))
#define USB_CORE_STRING_DESC_MAXLEN		66U
#define USB_CORE_STR_MANUFACTURER		1U
#define USB_CORE_STR_PRODUCT			2U
#define USB_CORE_STR_SERIAL			3U
#define USB_CORE_STR_FUNCTION			4U

#define USB_SERIAL_MAXLEN			33	//!< 32 hexadecimal characters and a terminator

static_assert(USB_CORE_CLASS_MAXCNT > 0 && USB_CORE_CLASS_MAXCNT <= 16,
	"USB endpoint count must fit the 16-bit endpoint ownership masks");

/// Chapter 9 settings. Built by UsbInit from UsbCfg_t and usb_ctrlr.h, never
/// supplied by an application, which is why it is no longer in a header.
typedef struct __Usb_Core_Config {
	uint8_t Ep0Mps;					//!< EP0 max packet size
} UsbCoreCfg_t;

typedef enum __Usbd_Core_Ctrl_State {
	USB_CTRL_IDLE,
	USB_CTRL_DATA_IN,
	USB_CTRL_DATA_IN_ZLP,
	USB_CTRL_DATA_OUT,
	USB_CTRL_STATUS_IN,
	USB_CTRL_STATUS_OUT,
} UsbCoreCtrlState_t;

static void UsbCoreAbortControl(void);
static bool UsbCoreHandleClassRequest(void);

// One state block: every function then addresses its fields from a single
// literal base instead of one literal per file-scope object.
static struct
{
	// Byte and halfword members first so the control path reaches them with
	// short load and store offsets; word members follow.
	bool VbusLast;				//!< Bus power at the previous UsbProcess pass
	bool Initialized;
	bool Started;
	bool DevInitialized;			//!< UsbInit completed
	bool DevStarted;				//!< Controller started by UsbEnable
	bool Suspended;
	bool RemoteWakeup;
	uint8_t Address;
	uint8_t PendingAddress;
	bool AddressPending;
	uint8_t Configuration;
	uint8_t ConfigIndex;			//!< Selected descriptor index, zero when unconfigured
	bool CtrlNeedZlp;
	uint8_t CtrlReply[2];
	UsbCoreCfg_t Cfg;
	UsbSetupData_t Setup;
	UsbCoreCtrlState_t CtrlState;
	uint16_t HaltIn;
	uint16_t HaltOut;
#if !defined(USB_CTRLR_SOF_BY_ISO_OPEN)
	uint16_t IsoSofMask;			//!< ISO endpoints of the active alternate settings
#endif
	uint16_t CtrlDataLen;
	uint16_t CtrlActual;			//!< IN bytes accepted; OUT bytes received
	int DevNo;					//!< Controller this instance drives
	int ActiveClass;
	uint8_t *CtrlData;
	int ObjectCnt;
	UsbClass *Object[USB_CORE_CLASS_MAXCNT];
	// Endpoint to class index, [0] OUT and [1] IN. Ownership masks are
	// fixed once a class registers and may not overlap. They route
	// endpoint-recipient requests; data endpoint events go directly to
	// their registered callbacks. Minus one means no class owns that
	// endpoint.
	int8_t EpClass[2][16];
	uint8_t Alternate[USB_CORE_INTRF_MAXCNT];
	UsbDevDesc_t DeviceDesc;
	UsbDevQualDesc_t QualifierDesc;
	uint8_t ConfigDesc[USB_CONFIG_DESC_MAXLEN];
	uint8_t StringDesc[USB_CORE_STRING_DESC_MAXLEN];
	UsbCfg_t DevCfg;				//!< Copy of the UsbInit configuration
	char Serial[USB_SERIAL_MAXLEN];	//!< Serial from the controller unique id
} s_Core;

static uint8_t UsbCoreRecipient(const UsbSetupData_t *pSetup)
{
	return pSetup->bmRequestType & USB_REQTYPE_MASK_RECIPIENT;
}

static bool UsbCoreDirIn(const UsbSetupData_t *pSetup)
{
	return (pSetup->bmRequestType & USB_REQTYPE_DIRHOST) != 0;
}

static bool UsbCoreValidEp0Mps(uint8_t Mps)
{
	// 8, 16, 32 or 64: one bit set within that range.
	return Mps >= 8U && Mps <= 64U && (Mps & (Mps - 1U)) == 0U;
}

static const uint8_t *UsbCoreGetDescriptor(uint8_t Type, uint8_t Index,
										uint16_t LangId, uint16_t *pLength)
{
	return UsbGetDescriptor(s_Core.DevNo, Type, Index, LangId,
		UsbGetSpeed(s_Core.DevNo), pLength);
}

static uint8_t UsbDescMaxPower(const UsbCfg_t *pCfg)
{
	if (pCfg == nullptr || pCfg->bSelfPowered)
	{
		return 0U;
	}

	const uint32_t units = ((uint32_t)pCfg->MaxPower + 1U) / 2U;
	return units > 255U ? 255U : (uint8_t)units;
}

// The descriptor builders below run from UsbGetDescriptor only, which has
// already resolved pCfg for this DevNo and checked pLength.
static const uint8_t *UsbDescDevice(int DevNo, const UsbCfg_t *pCfg,
									uint8_t Index, uint16_t *pLength)
{
	if (Index != 0U)
	{
		return nullptr;
	}

	s_Core.DeviceDesc.bLength = sizeof(s_Core.DeviceDesc);
	s_Core.DeviceDesc.bDescriptorType = USB_DESCTYPE_DEVICE;
	s_Core.DeviceDesc.bcdUSB = 0x0200U;
	s_Core.DeviceDesc.bDeviceClass = pCfg->DeviceClass;
	s_Core.DeviceDesc.bDeviceSubClass = pCfg->DeviceSubClass;
	s_Core.DeviceDesc.bDeviceProtocol = pCfg->DeviceProtocol;
	s_Core.DeviceDesc.bMaxPacketSize = USB_CTRLR_PKT_LEN_MAX(DevNo, CONTROL);
	s_Core.DeviceDesc.idVendor = pCfg->Vid;
	s_Core.DeviceDesc.idProduct = pCfg->Pid;
	s_Core.DeviceDesc.bcdDevice = pCfg->DevVer;
	s_Core.DeviceDesc.iManufacturer = pCfg->pManufacturer != nullptr ?
		USB_CORE_STR_MANUFACTURER : 0U;
	s_Core.DeviceDesc.iProduct = pCfg->pProduct != nullptr ?
		USB_CORE_STR_PRODUCT : 0U;
	s_Core.DeviceDesc.iSerialNumber = pCfg->pSerial != nullptr ?
		USB_CORE_STR_SERIAL : 0U;
	s_Core.DeviceDesc.bNumConfigurations = 1U;

	*pLength = sizeof(s_Core.DeviceDesc);
	return reinterpret_cast<const uint8_t *>(&s_Core.DeviceDesc);
}

static const uint8_t *UsbDescQualifier(int DevNo, const UsbCfg_t *pCfg,
									   uint8_t Index, uint16_t *pLength)
{
	if (Index != 0U || !USB_HIGHSPEED_CAPABLE(DevNo))
	{
		return nullptr;
	}

	memset(&s_Core.QualifierDesc, 0, sizeof(s_Core.QualifierDesc));
	s_Core.QualifierDesc.bLength = sizeof(s_Core.QualifierDesc);
	s_Core.QualifierDesc.bDescriptorType = USB_DESCTYPE_DEVICE_QUALIFIER;
	s_Core.QualifierDesc.bcdUSB = 0x0200U;
	s_Core.QualifierDesc.bDeviceClass = pCfg->DeviceClass;
	s_Core.QualifierDesc.bDeviceSubClass = pCfg->DeviceSubClass;
	s_Core.QualifierDesc.bDeviceProtocol = pCfg->DeviceProtocol;
	s_Core.QualifierDesc.bMaxPacketSize0 = USB_CTRLR_PKT_LEN_MAX(DevNo, CONTROL);
	s_Core.QualifierDesc.bNumConfigurations = 1U;

	*pLength = sizeof(s_Core.QualifierDesc);
	return reinterpret_cast<const uint8_t *>(&s_Core.QualifierDesc);
}

static const uint8_t *UsbDescString(const UsbCfg_t *pCfg,
								 uint8_t Index, uint16_t LangId,
								 uint16_t *pLength)
{
	if (Index == 0U)
	{
		s_Core.StringDesc[0] = 4U;
		s_Core.StringDesc[1] = USB_DESCTYPE_STRING;
		s_Core.StringDesc[2] = 0x09U;
		s_Core.StringDesc[3] = 0x04U;
		*pLength = 4U;
		return s_Core.StringDesc;
	}

	if (LangId != 0U && LangId != 0x0409U)
	{
		return nullptr;
	}

	const char *pString = nullptr;
	switch (Index)
	{
		case USB_CORE_STR_MANUFACTURER:
			pString = pCfg->pManufacturer;
			break;
		case USB_CORE_STR_PRODUCT:
			pString = pCfg->pProduct;
			break;
		case USB_CORE_STR_SERIAL:
			pString = pCfg->pSerial;
			break;
		case USB_CORE_STR_FUNCTION:
			pString = pCfg->pFuncName;
			break;
		default:
			return nullptr;
	}

	if (pString == nullptr)
	{
		return nullptr;
	}

	size_t length = 2U;
	while (length < sizeof(s_Core.StringDesc) && *pString != '\0')
	{
		s_Core.StringDesc[length++] = (uint8_t)*pString++;
		s_Core.StringDesc[length++] = 0U;
	}
	s_Core.StringDesc[0] = (uint8_t)length;
	s_Core.StringDesc[1] = USB_DESCTYPE_STRING;
	*pLength = (uint16_t)length;
	return s_Core.StringDesc;
}

static const uint8_t *UsbDescConfiguration(int DevNo, const UsbCfg_t *pCfg,
										uint8_t Index, UsbSpeed_t Speed,
										bool OtherSpeed, uint16_t *pLength)
{
	if (Index != 0U || (OtherSpeed && !USB_HIGHSPEED_CAPABLE(DevNo)))
	{
		return nullptr;
	}

	if (OtherSpeed)
	{
		Speed = Speed == USB_SPEED_HIGH ? USB_SPEED_FULL : USB_SPEED_HIGH;
	}

	uint16_t offset = sizeof(UsbCfgDesc_t);
	uint8_t interfaceCount = 0U;
	for (int i = 0; i < s_Core.ObjectCnt; i++)
	{
		const UsbDeviceClass *pClass =
			static_cast<const UsbDeviceClass *>(s_Core.Object[i]);
		const uint16_t fragmentLength = pClass->DescriptorLength();
		const uint8_t *pFragment = pClass->Descriptor();
		if (fragmentLength == 0U ||
			(uint32_t)offset + fragmentLength > sizeof(s_Core.ConfigDesc))
		{
			return nullptr;
		}

		if (pFragment != nullptr)
		{
			memcpy(&s_Core.ConfigDesc[offset], pFragment, fragmentLength);
		}
		pClass->BuildDescriptor(&s_Core.ConfigDesc[offset], Speed);
		offset = (uint16_t)(offset + fragmentLength);

		const uint8_t last = (uint8_t)(pClass->FirstInterface() +
			pClass->InterfaceCount());
		if (last > interfaceCount)
		{
			interfaceCount = last;
		}
	}

	// No registered class leaves interfaceCount at zero as well.
	if (interfaceCount == 0U)
	{
		return nullptr;
	}

	uint8_t attributes = USB_CONFATT_RESERVED;
	if (pCfg->bSelfPowered)
	{
		attributes |= USB_CONFATT_SELF_POWERED;
	}
	if (pCfg->bRemoteWakeup)
	{
		attributes |= USB_CONFATT_REMOTE_WAKEUP;
	}

	// Header written in place, after the class fragments.
	UsbCfgDesc_t *pConfig = reinterpret_cast<UsbCfgDesc_t *>(s_Core.ConfigDesc);
	pConfig->bLength = sizeof(UsbCfgDesc_t);
	pConfig->bDescriptorType = OtherSpeed ?
		USB_DESCTYPE_OSC : USB_DESCTYPE_CONFIGURATION;
	pConfig->wTotalLength = offset;
	pConfig->bNumInterfaces = interfaceCount;
	pConfig->bConfigurationValue = 1U;
	pConfig->iConfiguration = 0U;
	pConfig->bmAttributes = attributes;
	pConfig->bMaxPower = UsbDescMaxPower(pCfg);
	*pLength = offset;
	return s_Core.ConfigDesc;
}

static bool UsbCoreValidateConfigDescriptor(const uint8_t *pDesc,
											 uint16_t ProviderLength,
											 uint8_t DescType,
											 uint16_t *pLength)
{
	if (pDesc == nullptr || pLength == nullptr ||
		ProviderLength < USBD_CORE_CONFIG_DESC_LEN ||
		pDesc[0] != USBD_CORE_CONFIG_DESC_LEN ||
		pDesc[1] != DescType)
	{
		return false;
	}

	const uint16_t totalLength = (uint16_t)pDesc[2] |
		((uint16_t)pDesc[3] << 8);
	if (totalLength < USBD_CORE_CONFIG_DESC_LEN ||
		totalLength > ProviderLength)
	{
		return false;
	}

	uint16_t remaining = totalLength;
	while (remaining != 0U)
	{
		if (remaining < 2U)
			return false;
		const uint8_t dlen = *pDesc;
		if (dlen < 2U || dlen > remaining)
			return false;
		remaining -= dlen;
		pDesc += dlen;
	}

	*pLength = totalLength;
	return true;
}

// Type is USB_DESCTYPE_CONFIGURATION or USB_DESCTYPE_OSC, which both callers
// have already settled, and the validator refuses a null pLength.
static const uint8_t *UsbCoreGetConfigDescriptor(uint8_t Type, uint8_t Index,
												uint16_t *pLength)
{
	uint16_t providerLength;
	const uint8_t *pDesc = UsbCoreGetDescriptor(Type, Index, 0,
												&providerLength);

	return UsbCoreValidateConfigDescriptor(pDesc, providerLength, Type,
													 pLength) ? pDesc : nullptr;
}

static const uint8_t *UsbCoreGetConfigByIndex(uint8_t Index,
										uint16_t *pLength)
{
	return UsbCoreGetConfigDescriptor(USB_DESCTYPE_CONFIGURATION, Index,
												   pLength);
}

static uint8_t UsbCoreConfigurationCount(void)
{
	uint16_t len;
	const uint8_t *pDesc = UsbCoreGetDescriptor(USB_DESCTYPE_DEVICE,
												0, 0, &len);

	if (pDesc == nullptr || len < USBD_CORE_DEVICE_DESC_LEN ||
		pDesc[0] < USBD_CORE_DEVICE_DESC_LEN ||
		pDesc[1] != USB_DESCTYPE_DEVICE)
	{
		return 0;
	}

	return pDesc[17];
}

static int UsbCoreConfigIndex(uint8_t Value)
{
	const uint8_t count = UsbCoreConfigurationCount();

	for (uint8_t i = 0; i < count; i++)
	{
		uint16_t len;
		const uint8_t *pDesc = UsbCoreGetConfigByIndex(i, &len);

		if (pDesc != nullptr && pDesc[5] == Value)
		{
			return i;
		}
	}

	return -1;
}

// Retain the index, not a pointer: descriptor providers may reuse a buffer.
static const uint8_t *UsbCoreActiveConfig(uint16_t *pLength)
{
	return UsbCoreGetConfigByIndex(s_Core.ConfigIndex, pLength);
}

// The complete descriptor stream is validated by UsbCoreGetConfigDescriptor.
// These walks invoke no provider or class callbacks that could replace it.
static const uint8_t *UsbCoreNextDescriptor(const uint8_t *pDesc,
											uint16_t Len, uint16_t *pOfs)
{
	const uint16_t ofs = *pOfs;
	if (ofs >= Len)
		return nullptr;
	*pOfs = (uint16_t)(ofs + pDesc[ofs]);
	return &pDesc[ofs];
}

// Alternate below 0x100 must match; USB_CORE_ANY_ALTERNATE accepts every
// alternate setting of the interface.
enum { USB_CORE_ANY_ALTERNATE = 0x100 };

static bool UsbCoreInterfaceMatch(uint8_t InterfaceNo, uint16_t Alternate)
{
	uint16_t len;
	const uint8_t *pDesc = UsbCoreActiveConfig(&len);

	if (pDesc == nullptr)
	{
		return false;
	}

	uint16_t ofs = 0;
	const uint8_t *p;
	while ((p = UsbCoreNextDescriptor(pDesc, len, &ofs)) != nullptr)
	{
		if (p[1] == USB_DESCTYPE_INTERFACE && p[0] >= sizeof(UsbIntrfDesc_t) &&
			p[2] == InterfaceNo &&
			(Alternate == USB_CORE_ANY_ALTERNATE || p[3] == Alternate))
		{
			return true;
		}
	}

	return false;
}

// Interface-recipient wIndex of the current SETUP: an interface below
// MaxIntrf that the active configuration advertises, with the given alternate
// or USB_CORE_ANY_ALTERNATE. Returns the interface number, or -1 when the
// request is refused.
static int UsbCoreInterfaceRecipient(uint16_t MaxIntrf, uint16_t Alternate)
{
	const uint16_t wIndex = s_Core.Setup.wIndex;

	if (s_Core.Configuration == 0 || wIndex >= MaxIntrf ||
		!UsbCoreInterfaceMatch((uint8_t)wIndex, Alternate))
	{
		return -1;
	}

	return wIndex;
}

// Walk over the endpoint descriptors of the active configuration that sit in
// an interface at its selected alternate setting. Interface descriptors turn
// Active on or off; endpoint descriptors are reported only while it is on.
typedef struct __Usb_Core_Walk {
	const uint8_t *pDesc;
	uint16_t Len;
	uint16_t Ofs;
	bool Active;
} UsbCoreWalk_t;

static bool UsbCoreWalkStart(UsbCoreWalk_t *pWalk)
{
	pWalk->pDesc = UsbCoreActiveConfig(&pWalk->Len);
	pWalk->Ofs = 0;
	pWalk->Active = false;
	return pWalk->pDesc != nullptr;
}

static const uint8_t *UsbCoreNextActiveEndpoint(UsbCoreWalk_t *pWalk)
{
	const uint8_t *p;
	while ((p = UsbCoreNextDescriptor(pWalk->pDesc, pWalk->Len,
									  &pWalk->Ofs)) != nullptr)
	{
		if (p[1] == USB_DESCTYPE_INTERFACE)
		{
			pWalk->Active = p[0] >= sizeof(UsbIntrfDesc_t) &&
				p[2] < USB_CORE_INTRF_MAXCNT &&
				s_Core.Alternate[p[2]] == p[3];
		}
		else if (pWalk->Active && p[1] == USB_DESCTYPE_ENDPOINT &&
				 p[0] >= sizeof(UsbEndPointDesc_t))
		{
			return p;
		}
	}
	return nullptr;
}

#if defined(USB_CTRLR_SOF_BY_ISO_OPEN)
// The controller enables SOF itself while its ISO endpoint pair is open.
static inline void UsbCoreUpdateSof(void)
{
}

// Endpoints offered each SOF: the controller's fixed ISO pair.
static inline uint16_t UsbCoreSofMask(void)
{
	return (uint16_t)(USB_ISO_EPIN_MASK(s_Core.DevNo) &
		USB_ISO_EPOUT_MASK(s_Core.DevNo));
}
#else
// ISO endpoint numbers in the active alternate settings that a class owns.
static uint16_t UsbCoreIsoActiveMask(void)
{
	if (s_Core.Configuration == 0U)
		return 0U;

	UsbCoreWalk_t walk;
	const uint8_t *p;

	if (!UsbCoreWalkStart(&walk))
		return 0U;

	uint16_t mask = 0U;
	while ((p = UsbCoreNextActiveEndpoint(&walk)) != nullptr)
	{
		if ((p[3] & 0x03U) == USB_ENDPATT_TRANS_ISO)
		{
			const uint8_t epNum = USB_ENDPADDR_NUM(p[2]);
			const uint8_t dir = USB_ENDPADDR_IS_IN(p[2]) ? 1U : 0U;
			if (epNum != 0U && epNum < 16U && s_Core.EpClass[dir][epNum] >= 0)
				mask |= (uint16_t)(1U << epNum);
		}
	}
	return (uint16_t)(mask & USB_ISO_EPIN_MASK(s_Core.DevNo) &
		USB_ISO_EPOUT_MASK(s_Core.DevNo));
}

// Runs on every configuration, alternate setting, reset, suspend and resume
// change, so each SOF only visits the ISO endpoints in use instead of every
// ISO capable endpoint number.
static void UsbCoreUpdateSof(void)
{
	s_Core.IsoSofMask = UsbCoreIsoActiveMask();
	if (s_Core.Initialized)
		UsbCtrlrSofEnable(s_Core.DevNo,
			!s_Core.Suspended && s_Core.IsoSofMask != 0U);
}

static inline uint16_t UsbCoreSofMask(void)
{
	return s_Core.IsoSofMask;
}
#endif

// Clear halt tracking for both the old and new alternate in one descriptor walk.
static void UsbCoreClearInterfaceHalt(uint8_t InterfaceNo,
									  uint8_t OldAlternate,
									  uint8_t NewAlternate)
{
	uint16_t len;
	const uint8_t *desc = UsbCoreActiveConfig(&len);
	if (desc == nullptr)
		return;

	bool active = false;
	uint16_t ofs = 0U;
	const uint8_t *p;
	while ((p = UsbCoreNextDescriptor(desc, len, &ofs)) != nullptr)
	{
		if (p[1] == USB_DESCTYPE_INTERFACE)
		{
			active = p[0] >= sizeof(UsbIntrfDesc_t) && p[2] == InterfaceNo &&
				(p[3] == OldAlternate || p[3] == NewAlternate);
		}
		else if (active && p[1] == USB_DESCTYPE_ENDPOINT &&
				 p[0] >= sizeof(UsbEndPointDesc_t))
		{
			const uint8_t epnum = USB_ENDPADDR_NUM(p[2]);
			if (epnum != 0U && (p[2] & 0x70U) == 0U)
			{
				uint16_t *mask = USB_ENDPADDR_IS_IN(p[2]) ?
					&s_Core.HaltIn : &s_Core.HaltOut;
				*mask &= (uint16_t)~(1U << epnum);
			}
		}
	}
}

static bool UsbCoreEndpointExists(uint8_t EpNo, bool bIn)
{
	if (EpNo == 0U)
	{
		return true;
	}

	UsbCoreWalk_t walk;
	const uint8_t *p;

	if (!UsbCoreWalkStart(&walk))
	{
		return false;
	}

	while ((p = UsbCoreNextActiveEndpoint(&walk)) != nullptr)
	{
		const uint8_t epAddr = p[2];
		if (USB_ENDPADDR_NUM(epAddr) == EpNo &&
			(bool)USB_ENDPADDR_IS_IN(epAddr) == bIn)
		{
			return true;
		}
	}

	return false;
}

// Endpoint-recipient wIndex of the current SETUP: an endpoint address with no
// reserved bits that exists in the active configuration. Endpoint zero is
// accepted only when AllowEp0 is set; any other endpoint needs a configured
// device. Returns the endpoint address, or -1 when the request is refused.
static int UsbCoreEndpointRecipient(bool AllowEp0)
{
	const uint16_t wIndex = s_Core.Setup.wIndex;
	const uint8_t epAddr = (uint8_t)wIndex;
	const uint8_t epNum = USB_ENDPADDR_NUM(epAddr);

	if ((wIndex & 0xFF70U) != 0U ||
		(epNum == 0U ? !AllowEp0 : s_Core.Configuration == 0U) ||
		!UsbCoreEndpointExists(epNum, USB_ENDPADDR_IS_IN(epAddr)))
	{
		return -1;
	}

	return epAddr;
}

static int UsbCoreFindClass(uint8_t InterfaceNo)
{
	for (int i = 0; i < s_Core.ObjectCnt; i++)
	{
		const UsbDeviceClass *pClass =
			static_cast<const UsbDeviceClass *>(s_Core.Object[i]);
		const uint8_t first = pClass->FirstInterface();
		const uint8_t count = pClass->InterfaceCount();

		if (count != 0 && InterfaceNo >= first &&
			InterfaceNo < (uint8_t)(first + count))
		{
			return i;
		}
	}

	return -1;
}

// EpNo is a data endpoint number, 1 to 15, as UsbCoreEndpointRecipient
// returns it.
static int UsbCoreFindEndpointClass(uint8_t EpNo, bool bIn)
{
	return s_Core.EpClass[bIn ? 1 : 0][EpNo];
}

static void UsbCoreResetControl(void)
{
	s_Core.CtrlState = USB_CTRL_IDLE;
	s_Core.ActiveClass = -1;
	s_Core.CtrlData = nullptr;
	s_Core.CtrlDataLen = 0;
	s_Core.CtrlActual = 0;
	s_Core.CtrlNeedZlp = false;
	s_Core.PendingAddress = 0;
	s_Core.AddressPending = false;
}

static void UsbCoreStallControl(void)
{
	UsbCoreAbortControl();
	UsbCtrlrEpStall(s_Core.DevNo, 0U, false);
}

static bool UsbCoreInvokeActive(UsbCtrlStage_t Stage,
								 uint16_t Length)
{
	uint8_t *pData = s_Core.CtrlData;
	uint16_t len = Length;
	if (s_Core.ActiveClass < 0 || s_Core.ActiveClass >= s_Core.ObjectCnt)
	{
		return true;
	}

	return static_cast<UsbDeviceClass *>(s_Core.Object[s_Core.ActiveClass])->
		Control(&s_Core.Setup, Stage, &pData, &len);
}

static void UsbCoreAbortControl(void)
{
	// UsbCoreInvokeActive does nothing without an active class.
	(void)UsbCoreInvokeActive(USB_CTRL_ABORT, s_Core.CtrlActual);
	UsbCoreResetControl();
}

static bool UsbCoreStartStatus(void)
{
	const uint8_t epAddr = UsbCoreDirIn(&s_Core.Setup) ?
		USB_ENDPADDR_DIR_OUT : USB_ENDPADDR_DIR_IN;

	s_Core.CtrlState = USB_ENDPADDR_IS_IN(epAddr) ?
		USB_CTRL_STATUS_IN : USB_CTRL_STATUS_OUT;

	if (!UsbCtrlrEp0Status(s_Core.DevNo, epAddr))
	{
		UsbCoreStallControl();
		return false;
	}

	return true;
}

// Publish the accepted offset before an interrupt can complete this chunk.
static bool UsbCoreSendIn(void)
{
	const uint32_t state = DisableInterrupt();
	const uint16_t remaining = s_Core.CtrlDataLen - s_Core.CtrlActual;
	uint8_t *pData = s_Core.CtrlData;
	if (pData != nullptr)
		pData += s_Core.CtrlActual;
	const int copied = UsbCtrlrEp0Send(s_Core.DevNo, pData, remaining);
	const bool accepted = copied > 0 || copied == remaining;
	if (accepted)
		s_Core.CtrlActual += copied;
	EnableInterrupt(state);
	return accepted;
}

static bool UsbCoreStartIn(const uint8_t *pData, uint16_t Available)
{
	if (s_Core.Setup.wLength == 0)
	{
		s_Core.CtrlData = const_cast<uint8_t *>(pData);
		s_Core.CtrlDataLen = 0;
		s_Core.CtrlActual = 0;
		return UsbCoreStartStatus();
	}

	const uint16_t sendLen = Available < s_Core.Setup.wLength ?
		Available : s_Core.Setup.wLength;

	if (sendLen > 0 && pData == nullptr)
	{
		return false;
	}

	s_Core.CtrlData = const_cast<uint8_t *>(pData);
	s_Core.CtrlDataLen = sendLen;
	s_Core.CtrlActual = 0;
	// Ep0Mps is a power of two, every writer runs UsbCoreValidEp0Mps.
	s_Core.CtrlNeedZlp =
		sendLen > 0 && sendLen < s_Core.Setup.wLength &&
		(sendLen & (s_Core.Cfg.Ep0Mps - 1U)) == 0;
	s_Core.CtrlState = USB_CTRL_DATA_IN;

	return UsbCoreSendIn();
}

static bool UsbCoreStartOut(uint8_t *pData, uint16_t Capacity)
{
	if (s_Core.Setup.wLength == 0)
	{
		s_Core.CtrlData = pData;
		s_Core.CtrlDataLen = 0;
		s_Core.CtrlActual = 0;
		return UsbCoreStartStatus();
	}

	if (pData == nullptr || Capacity < s_Core.Setup.wLength)
	{
		return false;
	}

	s_Core.CtrlData = pData;
	s_Core.CtrlDataLen = s_Core.Setup.wLength;
	s_Core.CtrlActual = 0;
	s_Core.CtrlState = USB_CTRL_DATA_OUT;

	return true;
}

static bool UsbCoreConfigAttribute(uint8_t mask)
{
	uint16_t len;
	// ActiveConfig has already validated the complete configuration header.
	const uint8_t *desc = UsbCoreActiveConfig(&len);
	return desc != nullptr && (desc[7] & mask) != 0U;
}

static void UsbCoreClearEndpointState(void)
{
	s_Core.HaltIn = 0;
	s_Core.HaltOut = 0;
	s_Core.RemoteWakeup = false;
	memset(s_Core.Alternate, 0, sizeof(s_Core.Alternate));
}

static bool UsbCoreSelectConfig(int Index, uint8_t Configuration)
{
	return static_cast<UsbDeviceClass *>(s_Core.Object[Index])->
		SelectConfig(Configuration);
}

static void UsbCoreUnconfigureClasses(void)
{
	if (s_Core.Configuration == 0)
	{
		return;
	}

	for (int i = 0; i < s_Core.ObjectCnt; i++)
	{
		(void)UsbCoreSelectConfig(i, 0);
	}
}

static bool UsbCoreApplyConfiguration(uint8_t Configuration)
{
	const int index = Configuration != 0U ? UsbCoreConfigIndex(Configuration) : 0;
	if (index < 0)
		return false;

	UsbCoreUnconfigureClasses();
	UsbCtrlrEpCloseAll(s_Core.DevNo);
	s_Core.Configuration = 0;
	s_Core.ConfigIndex = 0;
	UsbCoreClearEndpointState();
	UsbCoreUpdateSof();

	if (Configuration == 0)
	{
		return true;
	}

	for (int i = 0; i < s_Core.ObjectCnt; i++)
	{
		if (!UsbCoreSelectConfig(i, Configuration))
		{
			for (int n = 0; n <= i; n++)
			{
				(void)UsbCoreSelectConfig(n, 0);
			}
			UsbCtrlrEpCloseAll(s_Core.DevNo);
			return false;
		}
	}

	s_Core.ConfigIndex = (uint8_t)index;
	s_Core.Configuration = Configuration;
	UsbCoreUpdateSof();

	return true;
}

static void UsbCoreSetEndpointHalt(uint8_t EpNo, bool bIn, bool Halt)
{
	const uint16_t bit = (uint16_t)(1U << EpNo);
	uint16_t *pMask = bIn ? &s_Core.HaltIn : &s_Core.HaltOut;

	if (Halt)
	{
		UsbCtrlrEpStall(s_Core.DevNo, EpNo, bIn);
		*pMask |= bit;
	}
	else
	{
		UsbCtrlrEpClearStall(s_Core.DevNo, EpNo, bIn);
		*pMask &= (uint16_t)~bit;
	}
}

static bool UsbCoreEndpointHalted(uint8_t EpNo, bool bIn)
{
	const uint16_t bit = (uint16_t)(1U << EpNo);
	const uint16_t mask = bIn ? s_Core.HaltIn : s_Core.HaltOut;

	return (mask & bit) != 0;
}

static bool UsbCoreHandleGetDescriptor(void)
{
	if (s_Core.Setup.bmRequestType != (USB_REQTYPE_DIRHOST | USB_REQTYPE_DEVICE))
	{
		return false;
	}

	const uint8_t type = (uint8_t)(s_Core.Setup.wValue >> 8);
	const uint8_t index = (uint8_t)s_Core.Setup.wValue;

	if (type != USB_DESCTYPE_STRING && s_Core.Setup.wIndex != 0U)
	{
		return false;
	}

	uint16_t len;
	const uint8_t *pDesc;
	if (type == USB_DESCTYPE_CONFIGURATION || type == USB_DESCTYPE_OSC)
	{
		pDesc = UsbCoreGetConfigDescriptor(type, index, &len);
	}
	else
	{
		pDesc = UsbCoreGetDescriptor(type, index, s_Core.Setup.wIndex, &len);
	}

	if (pDesc == nullptr)
	{
		return false;
	}

	if (type == USB_DESCTYPE_DEVICE && len >= 8U &&
		UsbCoreValidEp0Mps(pDesc[7]))
	{
		// Keep the control-transfer termination calculation aligned with the
		// descriptor advertised to the host.
		s_Core.Cfg.Ep0Mps = pDesc[7];
	}

	return UsbCoreStartIn(pDesc, len);
}

static bool UsbCoreHandleGetStatus(void)
{
	if (!UsbCoreDirIn(&s_Core.Setup) || s_Core.Setup.wValue != 0 ||
		s_Core.Setup.wLength != 2)
	{
		return false;
	}

	uint16_t status = 0;
	const uint8_t recipient = UsbCoreRecipient(&s_Core.Setup);

	switch (recipient)
	{
		case USB_REQTYPE_DEVICE:
			if (s_Core.Setup.wIndex != 0)
			{
				return false;
			}
			if (UsbCoreConfigAttribute(USB_CONFATT_SELF_POWERED))
			{
				status |= USB_DEVSTATUS_SELF_POWERED;
			}
			if (s_Core.RemoteWakeup)
			{
				status |= USB_DEVSTATUS_REMOTE_WAKEUP;
			}
			break;

		case USB_REQTYPE_INTERFACE:
			if (UsbCoreInterfaceRecipient(0x100U, USB_CORE_ANY_ALTERNATE) < 0)
			{
				return false;
			}
			break;

		case USB_REQTYPE_ENDPOINT:
		{
			const int epAddr = UsbCoreEndpointRecipient(true);
			if (epAddr < 0)
			{
				return false;
			}
			if (UsbCoreEndpointHalted(USB_ENDPADDR_NUM(epAddr),
									  USB_ENDPADDR_IS_IN(epAddr)))
			{
				status = USB_ENDPSTATUS_HALT;
			}
			break;
		}

		default:
			return false;
	}

	s_Core.CtrlReply[0] = (uint8_t)status;
	s_Core.CtrlReply[1] = (uint8_t)(status >> 8);
	return UsbCoreStartIn(s_Core.CtrlReply, 2);
}

static bool UsbCoreHandleFeature(bool Set)
{
	if (UsbCoreDirIn(&s_Core.Setup) || s_Core.Setup.wLength != 0)
	{
		return false;
	}

	const uint8_t recipient = UsbCoreRecipient(&s_Core.Setup);

	if (recipient == USB_REQTYPE_DEVICE &&
		s_Core.Setup.wValue == USB_FEATSEL_DEVICE_REMOTE_WAKEUP &&
		s_Core.Setup.wIndex == 0 && s_Core.Configuration != 0 &&
		UsbCoreConfigAttribute(USB_CONFATT_REMOTE_WAKEUP))
	{
		s_Core.RemoteWakeup = Set;
		return UsbCoreStartStatus();
	}

	if (recipient == USB_REQTYPE_ENDPOINT &&
		s_Core.Setup.wValue == USB_FEATSEL_ENDPOINT_HALT)
	{
		const int epAddr = UsbCoreEndpointRecipient(false);
		if (epAddr < 0)
		{
			return false;
		}

		UsbCoreSetEndpointHalt(USB_ENDPADDR_NUM(epAddr),
							   USB_ENDPADDR_IS_IN(epAddr), Set);
		return UsbCoreStartStatus();
	}

	return false;
}

static bool UsbCoreHandleSetConfiguration(void)
{
	if (s_Core.Setup.bmRequestType != USB_REQTYPE_DEVICE ||
		s_Core.Setup.wIndex != 0 || s_Core.Setup.wLength != 0 ||
		s_Core.Setup.wValue > 0xFFU || s_Core.Address == 0)
	{
		return false;
	}

	if (!UsbCoreApplyConfiguration((uint8_t)s_Core.Setup.wValue))
	{
		return false;
	}

	return UsbCoreStartStatus();
}

static bool UsbCoreHandleGetInterface(void)
{
	if (s_Core.Setup.bmRequestType != (USB_REQTYPE_DIRHOST | USB_REQTYPE_INTERFACE) ||
		s_Core.Setup.wValue != 0 || s_Core.Setup.wLength != 1)
	{
		return false;
	}

	const int interfaceNo = UsbCoreInterfaceRecipient(USB_CORE_INTRF_MAXCNT,
													  USB_CORE_ANY_ALTERNATE);
	if (interfaceNo < 0)
	{
		return false;
	}

	s_Core.CtrlReply[0] = s_Core.Alternate[interfaceNo];
	return UsbCoreStartIn(s_Core.CtrlReply, 1);
}

static bool UsbCoreHandleSetInterface(void)
{
	if (s_Core.Setup.bmRequestType != USB_REQTYPE_INTERFACE ||
		s_Core.Setup.wLength != 0 || s_Core.Setup.wValue > 0xFFU)
	{
		return false;
	}

	const uint8_t alternate = (uint8_t)s_Core.Setup.wValue;
	const int interfaceNo = UsbCoreInterfaceRecipient(USB_CORE_INTRF_MAXCNT,
													  alternate);
	if (interfaceNo < 0)
	{
		return false;
	}

	const int cls = UsbCoreFindClass(interfaceNo);
	if (cls < 0)
	{
		return false;
	}

	const uint8_t oldAlternate = s_Core.Alternate[interfaceNo];
	const bool selected =
		static_cast<UsbDeviceClass *>(s_Core.Object[cls])->
			SelectInterface(interfaceNo, alternate);
	if (!selected)
	{
		return false;
	}

	UsbCoreClearInterfaceHalt(interfaceNo, oldAlternate, alternate);
	s_Core.Alternate[interfaceNo] = alternate;
	UsbCoreUpdateSof();
	return UsbCoreStartStatus();
}

static bool UsbCoreHandleStandard(void)
{
	switch (s_Core.Setup.bRequest)
	{
		case USB_REQ_GET_STATUS:
			return UsbCoreHandleGetStatus();

		case USB_REQ_CLEAR_FEATURE:
			return UsbCoreHandleFeature(false);

		case USB_REQ_SET_FEATURE:
			return UsbCoreHandleFeature(true);

		case USB_REQ_SET_ADDRESS:
			if (s_Core.Setup.bmRequestType != USB_REQTYPE_DEVICE ||
				s_Core.Setup.wIndex != 0 || s_Core.Setup.wLength != 0 ||
				s_Core.Setup.wValue > 127U || s_Core.Configuration != 0)
			{
				return false;
			}
			s_Core.PendingAddress = (uint8_t)s_Core.Setup.wValue;
			s_Core.AddressPending = true;
			UsbCtrlrSetAddress(s_Core.DevNo, s_Core.PendingAddress);
			return UsbCoreStartStatus();

		case USB_REQ_GET_DESCRIPTOR:
			if (UsbCoreRecipient(&s_Core.Setup) == USB_REQTYPE_DEVICE)
			{
				return UsbCoreHandleGetDescriptor();
			}
			return UsbCoreRecipient(&s_Core.Setup) == USB_REQTYPE_INTERFACE &&
				UsbCoreHandleClassRequest();

		case USB_REQ_GET_CONFIGURATION:
			if (s_Core.Setup.bmRequestType != (USB_REQTYPE_DIRHOST | USB_REQTYPE_DEVICE) ||
				s_Core.Setup.wValue != 0 || s_Core.Setup.wIndex != 0 ||
				s_Core.Setup.wLength != 1)
			{
				return false;
			}
			s_Core.CtrlReply[0] = s_Core.Configuration;
			return UsbCoreStartIn(s_Core.CtrlReply, 1);

		case USB_REQ_SET_CONFIGURATION:
			return UsbCoreHandleSetConfiguration();

		case USB_REQ_GET_INTERFACE:
			return UsbCoreHandleGetInterface();

		case USB_REQ_SET_INTERFACE:
			return UsbCoreHandleSetInterface();

		default:
			return false;
	}
}

static bool UsbCoreCallClassSetup(int Index)
{
	uint8_t *pData = nullptr;
	uint16_t len = 0;
	const bool handled =
		static_cast<UsbDeviceClass *>(s_Core.Object[Index])->
			Control(&s_Core.Setup, USB_CTRL_SETUP, &pData, &len);
	if (!handled)
	{
		return false;
	}

	s_Core.ActiveClass = Index;

	if (s_Core.Setup.wLength == 0)
	{
		s_Core.CtrlData = pData;
		s_Core.CtrlDataLen = 0;
		s_Core.CtrlActual = 0;
		return UsbCoreStartStatus();
	}

	if (UsbCoreDirIn(&s_Core.Setup))
	{
		return UsbCoreStartIn(pData, len);
	}

	return UsbCoreStartOut(pData, len);
}

static bool UsbCoreHandleClassRequest(void)
{
	const uint8_t recipient = UsbCoreRecipient(&s_Core.Setup);

	if (recipient == USB_REQTYPE_INTERFACE)
	{
		const int interfaceNo = UsbCoreInterfaceRecipient(
			USB_CORE_INTRF_MAXCNT, USB_CORE_ANY_ALTERNATE);
		if (interfaceNo < 0)
		{
			return false;
		}

		const int cls = UsbCoreFindClass(interfaceNo);
		return cls >= 0 && UsbCoreCallClassSetup(cls);
	}

	if (recipient == USB_REQTYPE_ENDPOINT)
	{
		const int epAddr = UsbCoreEndpointRecipient(false);
		if (epAddr < 0)
		{
			return false;
		}

		const int cls = UsbCoreFindEndpointClass(USB_ENDPADDR_NUM(epAddr),
												 USB_ENDPADDR_IS_IN(epAddr));
		return cls >= 0 && UsbCoreCallClassSetup(cls);
	}

	for (int i = 0; i < s_Core.ObjectCnt; i++)
	{
		if (UsbCoreCallClassSetup(i))
		{
			return true;
		}
	}

	return false;
}

static void UsbDevProcessSetup(const UsbSetupData_t *pSetup)
{
	if (pSetup == nullptr)
	{
		return;
	}

	UsbCoreAbortControl();
	memcpy(&s_Core.Setup, pSetup, sizeof(s_Core.Setup));

	const uint8_t type = s_Core.Setup.bmRequestType & USB_REQTYPE_MASK_TYPE;
	bool handled = false;

	if (type == USB_REQTYPE_STANDARD)
	{
		handled = UsbCoreHandleStandard();
	}
	else if (type == USB_REQTYPE_CLASS || type == USB_REQTYPE_VEND)
	{
		handled = UsbCoreHandleClassRequest();
	}

	if (!handled)
	{
		UsbCoreStallControl();
	}
}

static void UsbCoreProcessEp0Complete(const UsbCtrlrXferEvt_t *pXfer)
{
	if (pXfer == nullptr || pXfer->Result != USB_CTRLR_XFER_SUCCESS)
	{
		UsbCoreStallControl();
		return;
	}

	switch (s_Core.CtrlState)
	{
		case USB_CTRL_DATA_OUT:
			if (pXfer->Length > s_Core.CtrlDataLen - s_Core.CtrlActual)
			{
				UsbCoreStallControl();
				return;
			}
			memcpy(s_Core.CtrlData + s_Core.CtrlActual, pXfer->pBuffer, pXfer->Length);
			s_Core.CtrlActual += pXfer->Length;
			if (s_Core.CtrlActual < s_Core.CtrlDataLen &&
				pXfer->Length == s_Core.Cfg.Ep0Mps)
				return;
			break;
		case USB_CTRL_DATA_IN:
			if (s_Core.CtrlActual < s_Core.CtrlDataLen)
			{
				if (!UsbCoreSendIn())
					UsbCoreStallControl();
				return;
			}
			break;

		case USB_CTRL_DATA_IN_ZLP:
			(void)UsbCoreStartStatus();
			return;

		case USB_CTRL_STATUS_IN:
		case USB_CTRL_STATUS_OUT:
			if (s_Core.AddressPending)
			{
				s_Core.Address = s_Core.PendingAddress;
			}
			(void)UsbCoreInvokeActive(USB_CTRL_COMPLETE,
									   s_Core.CtrlActual);
			UsbCoreResetControl();
			return;

		case USB_CTRL_IDLE:
		default:
			return;
	}

	if (!UsbCoreInvokeActive(USB_CTRL_DATA, s_Core.CtrlActual))
	{
		UsbCoreStallControl();
		return;
	}

	if (s_Core.CtrlNeedZlp)
	{
		s_Core.CtrlNeedZlp = false;
		s_Core.CtrlState = USB_CTRL_DATA_IN_ZLP;
		if (UsbCtrlrEp0Send(s_Core.DevNo, nullptr, 0) < 0)
		{
			UsbCoreStallControl();
		}
		return;
	}

	(void)UsbCoreStartStatus();
}

static void UsbCoreNotifyReset(void)
{
	UsbCoreUnconfigureClasses();

	for (int i = 0; i < s_Core.ObjectCnt; i++)
	{
		s_Core.Object[i]->Reset();
	}
}

static void UsbCoreNotifyDetach(void)
{
	for (int i = 0; i < s_Core.ObjectCnt; i++)
	{
		static_cast<UsbDeviceClass *>(s_Core.Object[i])->Detach();
	}
}

static void UsbCoreResetDeviceState(bool NotifyClasses)
{
	UsbCoreAbortControl();

	if (NotifyClasses)
	{
		UsbCoreNotifyReset();
	}

	s_Core.Address = 0;
	s_Core.Configuration = 0;
	s_Core.ConfigIndex = 0;
	s_Core.Suspended = false;
	UsbCoreClearEndpointState();
	UsbCoreUpdateSof();
}

void UsbDevProcessEvent(int DevNo, const UsbCtrlrEvt_t *pEvt)
{
	if (pEvt == nullptr)
	{
		return;
	}

	// Only a bus state change has class work for the process event. SOF,
	// SETUP and EP0 transfers are complete when this returns, and data
	// transfers never come here.
	switch (pEvt->Type)
	{
		case USB_CTRLR_EVT_RESET:
			UsbCoreResetDeviceState(true);
			UsbProcessQue(DevNo);
			break;

		case USB_CTRLR_EVT_SETUP:
			UsbDevProcessSetup(&pEvt->Setup);
			break;

		case USB_CTRLR_EVT_XFER_CMPL:
			if (USB_ENDPADDR_NUM(pEvt->Xfer.EpAddr) == 0)
			{
				UsbCoreProcessEp0Complete(&pEvt->Xfer);
			}
			break;

		case USB_CTRLR_EVT_SUSPEND:
			s_Core.Suspended = true;
			UsbCoreUpdateSof();
			UsbProcessQue(DevNo);
			break;

		case USB_CTRLR_EVT_RESUME:
			s_Core.Suspended = false;
			UsbCoreUpdateSof();
			UsbProcessQue(DevNo);
			break;

		case USB_CTRLR_EVT_SOF:
			if (!s_Core.Suspended && s_Core.Configuration != 0U)
			{
				uint16_t mask = UsbCoreSofMask();
				while (mask != 0U)
				{
					const uint8_t epNum = (uint8_t)__builtin_ctz(mask);
					const uint16_t bit = (uint16_t)(1U << epNum);
					if (s_Core.EpClass[0][epNum] >= 0 &&
						s_Core.EpClass[1][epNum] >= 0)
					{
						UsbCtrlrEpProcessEvent(s_Core.DevNo, epNum, true,
							USB_CTRLR_EVT_SOF, pEvt->FrameNo);
					}
					mask &= (uint16_t)~bit;
				}
			}
			break;

		case USB_CTRLR_EVT_ADDRESS:
			s_Core.Address = pEvt->Address;
			break;

		default:
			break;
	}
}

static bool UsbCoreInit(const UsbCoreCfg_t *pCfg)
{
	if (pCfg == nullptr)
	{
		return false;
	}

	memcpy(&s_Core.Cfg, pCfg, sizeof(s_Core.Cfg));
	if (s_Core.Cfg.Ep0Mps == 0)
	{
		s_Core.Cfg.Ep0Mps = USBD_CORE_EP0_MPS_DEFAULT;
	}
	else if (!UsbCoreValidEp0Mps(s_Core.Cfg.Ep0Mps))
	{
		return false;
	}

	// Object[] is only read below ObjectCnt, which restarts at zero below.
	// Minus one is no owner. Zero would claim class zero owns every
	// endpoint, so this cannot be left to static initialization.
	memset(s_Core.EpClass, -1, sizeof(s_Core.EpClass));
	s_Core.ObjectCnt = 0;
	s_Core.Initialized = false;
	s_Core.Started = false;
	UsbCoreResetDeviceState(false);

	s_Core.Initialized = true;
	return true;
}

static bool UsbCoreRegisterObject(UsbDeviceClass *pClass,
								  uint8_t FirstInterface,
								  uint8_t InterfaceCount,
								  uint16_t EpInMask,
								  uint16_t EpOutMask)
{
	if (!s_Core.Initialized || pClass == nullptr ||
		s_Core.Started ||
		s_Core.ObjectCnt >= USB_CORE_CLASS_MAXCNT)
	{
		return false;
	}

	if (((EpInMask | EpOutMask) & 1U) != 0)
	{
		return false;
	}

	// Interface range of the new class, empty when it has no interface.
	const uint16_t lastA = (uint16_t)FirstInterface + (uint16_t)InterfaceCount;
	if (InterfaceCount != 0 && lastA > USB_CORE_INTRF_MAXCNT)
	{
		return false;
	}

	// One pass over the registered classes: the same object, an interface
	// range overlap or an endpoint ownership overlap each refuse the request.
	for (int i = 0; i < s_Core.ObjectCnt; i++)
	{
		const UsbDeviceClass *pRegistered =
			static_cast<const UsbDeviceClass *>(s_Core.Object[i]);
		const uint16_t firstB = pRegistered->FirstInterface();
		const uint16_t lastB = firstB + pRegistered->InterfaceCount();

		if (pRegistered == pClass ||
			(EpInMask & pRegistered->EpInMask()) != 0 ||
			(EpOutMask & pRegistered->EpOutMask()) != 0 ||
			(InterfaceCount != 0 && pRegistered->InterfaceCount() != 0 &&
			 FirstInterface < lastB && firstB < lastA))
		{
			return false;
		}
	}

	s_Core.Object[s_Core.ObjectCnt] = pClass;

	for (int ep = 1; ep < 16; ep++)
	{
		const uint16_t bit = (uint16_t)(1U << ep);

		if ((EpInMask & bit) != 0)
		{
			s_Core.EpClass[1][ep] = (int8_t)s_Core.ObjectCnt;
		}
		if ((EpOutMask & bit) != 0)
		{
			s_Core.EpClass[0][ep] = (int8_t)s_Core.ObjectCnt;
		}
	}

	s_Core.ObjectCnt++;
	return true;
}

static void UsbCoreStart(void)
{
	if (!s_Core.Initialized || s_Core.Started)
	{
		return;
	}

	UsbCtrlrIntEnable(s_Core.DevNo);
	UsbCtrlrConnect(s_Core.DevNo);
	s_Core.Started = true;
}

static void UsbCoreStop(void)
{
	if (!s_Core.Started)
	{
		return;
	}

	UsbCtrlrDisconnect(s_Core.DevNo);
	UsbCtrlrIntDisable(s_Core.DevNo);
	UsbCtrlrEpCloseAll(s_Core.DevNo);
	UsbCoreResetDeviceState(true);
	s_Core.Started = false;
}

static bool UsbCoreRemoteWakeup(void)
{
	if (!s_Core.Started || !s_Core.Suspended || !s_Core.RemoteWakeup)
	{
		return false;
	}

	UsbCtrlrRemoteWakeup(s_Core.DevNo);
	return true;
}

static bool UsbCoreConfigured(void)
{
	return s_Core.Started && s_Core.Configuration != 0;
}

static bool UsbCoreSuspended(void)
{
	return s_Core.Started && s_Core.Suspended;
}

static uint8_t UsbCoreAddress(void)
{
	// A controller can confirm Address state after a newer SETUP has
	// overwritten the assigned value. Report zero when the number is unknown.
	return s_Core.Address <= 127U ? s_Core.Address : 0U;
}

static uint8_t UsbCoreConfiguration(void)
{
	return s_Core.Configuration;
}

static uint8_t UsbCoreAlternate(uint8_t InterfaceNo)
{
	return InterfaceNo < USB_CORE_INTRF_MAXCNT ?
		s_Core.Alternate[InterfaceNo] : 0;
}

static bool UsbCoreRemoteWakeupEnabled(void)
{
	return s_Core.RemoteWakeup;
}

//
// Application entry points.
//

static bool UsbDevInit(const UsbCfg_t *pCfg)
{
	if (pCfg == nullptr || pCfg->Vid == 0 || pCfg->Pid == 0)
	{
		USB_CORE_TRACE("UsbDevInit invalid cfg\r\n");
		return false;
	}

	s_Core.DevInitialized = false;
	s_Core.DevStarted = false;
	memcpy(&s_Core.DevCfg, pCfg, sizeof(s_Core.DevCfg));

	if (s_Core.DevCfg.MaxPower == 0)
	{
		s_Core.DevCfg.MaxPower = 100;
	}

	// A supplied serial is used in place, like the other UsbCfg_t strings.
	// The string descriptor caps the length it reports.
	if (s_Core.DevCfg.pSerial == nullptr)
	{
		UsbCtrlrGetSerial(s_Core.DevNo, s_Core.Serial,
						  sizeof(s_Core.Serial));
		s_Core.DevCfg.pSerial = s_Core.Serial;
	}

	UsbCtrlrCfg_t ctrlrCfg = {};
	ctrlrCfg.IntPrio = s_Core.DevCfg.IntPrio;
	ctrlrCfg.pIOPinMap = s_Core.DevCfg.pIOPinMap;
	ctrlrCfg.NbIOPins = s_Core.DevCfg.NbIOPins;
	ctrlrCfg.bLowPowerSuspend = s_Core.DevCfg.bLowPowerSuspend;

	if (!UsbCtrlrInit(s_Core.DevNo, &ctrlrCfg))
	{
		USB_CORE_TRACE("UsbCtrlrInit failed dev=%d prio=%d lowpwr=%u\r\n",
			s_Core.DevNo, ctrlrCfg.IntPrio,
			static_cast<unsigned>(ctrlrCfg.bLowPowerSuspend));
		return false;
	}

	UsbCoreCfg_t coreCfg = {};
	coreCfg.Ep0Mps = USB_CTRLR_PKT_LEN_MAX(s_Core.DevNo, CONTROL);

	if (!UsbCoreInit(&coreCfg))
	{
		USB_CORE_TRACE("UsbCoreInit failed ep0mps=%u\r\n",
			static_cast<unsigned>(coreCfg.Ep0Mps));
		return false;
	}

	s_Core.DevInitialized = true;
	return true;
}


static bool UsbDevEnable(void)
{
	if (!s_Core.DevInitialized)
	{
		return false;
	}

	if (s_Core.DevStarted)
	{
		return true;
	}

	uint16_t descriptorLength = 0U;
	if (UsbCoreGetDescriptor(USB_DESCTYPE_CONFIGURATION, 0U, 0U,
							 &descriptorLength) == nullptr)
	{
		return false;
	}

	// One call. Power, clock and PHY come up and endpoint zero is prepared.
	if (!UsbCtrlrStart(s_Core.DevNo))
	{
		return false;
	}

	UsbCoreStart();
	s_Core.DevStarted = true;

	return true;
}

static void UsbDevDisable(void)
{
	if (!s_Core.DevStarted)
	{
		return;
	}

	UsbCoreStop();
	UsbCtrlrStop(s_Core.DevNo);
	s_Core.DevStarted = false;
}

static void UsbDevProcess(void)
{
	if (!s_Core.DevInitialized)
	{
		return;
	}

	UsbCtrlrProcess(s_Core.DevNo);

	if (!s_Core.DevStarted)
	{
		//
		// Retry on the level, not only on the attach edge. A board already on
		// a cable at reset never produces an edge, so an Enable that failed
		// during start up would be the only attempt ever made and the port
		// would stay down with nothing to show for it. Enable is cheap while
		// there is no bus power, because UsbCtrlrStart answers false immediately.
		//

		if (UsbCtrlrVbusDetected(s_Core.DevNo))
		{
			(void)UsbDevEnable();
		}

		if (!s_Core.DevStarted)
		{
			return;
		}
	}

	for (int i = 0; i < s_Core.ObjectCnt; i++)
	{
		s_Core.Object[i]->Process();
	}
}

static bool UsbDevMounted(void)
{
	return s_Core.DevStarted && UsbCoreConfigured();
}

static bool UsbDevSuspended(void)
{
	return s_Core.DevStarted && UsbCoreSuspended();
}

static const UsbCfg_t *UsbDevGetCfg(void)
{
	return s_Core.DevInitialized ? &s_Core.DevCfg : nullptr;
}

static const char *UsbDevGetSerial(void)
{
	return s_Core.DevCfg.pSerial;
}

//
// Entry points declared in usb.h. UsbInit is the only initialization an
// application makes; the controller, the protocol engine and the identity all
// come up inside it.
//

bool UsbInit(const UsbCfg_t *pCfg)
{
	if (pCfg == nullptr || pCfg->DevNo < 0 || pCfg->DevNo >= USB_CTRLR_CNT)
	{
		USB_CORE_TRACE("UsbInit invalid cfg dev=%d count=%d\r\n",
			pCfg != nullptr ? pCfg->DevNo : -1, USB_CTRLR_CNT);
		return false;
	}

	// Host and OTG need a dual role controller. The current targets are device
	// only, so reject the other roles rather than pretend to support them.
	if (pCfg->Mode != USB_MODE_DEVICE)
	{
		USB_CORE_TRACE("UsbInit unsupported mode=%d\r\n",
			static_cast<int>(pCfg->Mode));
		return false;
	}

	s_Core.DevNo = pCfg->DevNo;
	s_Core.VbusLast = false;

	return UsbDevInit(pCfg);
}

bool UsbClassRegister(int DevNo, UsbDeviceClass *pClass,
					  uint8_t FirstInterface, uint8_t InterfaceCount,
					  uint16_t EpInMask, uint16_t EpOutMask)
{
	if (DevNo != s_Core.DevNo ||
		!UsbCoreRegisterObject(pClass, FirstInterface, InterfaceCount,
			EpInMask, EpOutMask))
	{
		return false;
	}

	pClass->vFirstInterface = FirstInterface;
	pClass->vInterfaceCount = InterfaceCount;
	pClass->vEpInMask = EpInMask;
	pClass->vEpOutMask = EpOutMask;
	pClass->vDescLength = 0U;
	pClass->vDescTemplate = nullptr;
	pClass->vDescBuild = nullptr;
	return true;
}

bool UsbdClassRollback(int DevNo, UsbDeviceClass *pClass)
{
	if (DevNo != s_Core.DevNo || s_Core.Started || pClass == nullptr ||
		s_Core.ObjectCnt == 0 || s_Core.Object[s_Core.ObjectCnt - 1] != pClass)
	{
		return false;
	}
	const int index = --s_Core.ObjectCnt;
	for (unsigned ep = 1; ep < 16; ep++)
	{
		for (unsigned dir = 0; dir < 2; dir++)
		{
			if (s_Core.EpClass[dir][ep] == index)
			{
				s_Core.EpClass[dir][ep] = -1;
			}
		}
	}
	s_Core.Object[index] = nullptr;
	pClass->vFirstInterface = 0U;
	pClass->vInterfaceCount = 0U;
	pClass->vEpInMask = pClass->vEpOutMask = 0U;
	pClass->vDescLength = 0U;
	pClass->vDescTemplate = nullptr;
	pClass->vDescBuild = nullptr;
	return true;
}

bool UsbDescRegister(int DevNo, UsbDeviceClass *pClass,
					 const void *pTemplate, uint16_t Length,
					 UsbDescBuild_t Build)
{
	if (DevNo != s_Core.DevNo || pClass == nullptr || s_Core.Started ||
		Length == 0U || (pTemplate == nullptr && Build == nullptr))
	{
		return false;
	}

	if (pClass->vDescLength != 0U)
		return false;
	// Reject before publishing a fragment that cannot fit the shared buffer.
	uint32_t total = sizeof(UsbCfgDesc_t) + Length;
	for (int i = 0; i < s_Core.ObjectCnt; i++)
	{
		total += static_cast<UsbDeviceClass *>(s_Core.Object[i])->DescriptorLength();
	}
	if (total > sizeof(s_Core.ConfigDesc))
	{
		return false;
	}

	for (int i = 0; i < s_Core.ObjectCnt; i++)
	{
		if (s_Core.Object[i] == pClass)
		{
			pClass->vDescLength = Length;
			pClass->vDescTemplate = static_cast<const uint8_t *>(pTemplate);
			pClass->vDescBuild = Build;
			return true;
		}
	}
	return false;
}

// Weak so a flash-constrained application can supply a strong replacement
// that returns prebuilt static descriptors. When overridden, this default
// and the runtime configuration assembly it drives (including s_Core.ConfigDesc)
// are dropped by the linker's unused-section removal. A replacement owns every
// descriptor type it is asked for (device, configuration, string) and, in the
// static case, owns interface and endpoint numbering.
__attribute__((weak))
const uint8_t *UsbGetDescriptor(int DevNo, uint8_t Type, uint8_t Index,
								 uint16_t LangId, UsbSpeed_t Speed,
								 uint16_t *pLength)
{
	const UsbCfg_t *pCfg = UsbGetCfg(DevNo);
	if (pLength == nullptr || DevNo != s_Core.DevNo || pCfg == nullptr)
	{
		return nullptr;
	}

	*pLength = 0U;
	switch (Type)
	{
		case USB_DESCTYPE_DEVICE:
			return UsbDescDevice(DevNo, pCfg, Index, pLength);
		case USB_DESCTYPE_CONFIGURATION:
			return UsbDescConfiguration(DevNo, pCfg, Index, Speed, false,
										pLength);
		case USB_DESCTYPE_STRING:
			return UsbDescString(pCfg, Index, LangId, pLength);
		case USB_DESCTYPE_DEVICE_QUALIFIER:
			return UsbDescQualifier(DevNo, pCfg, Index, pLength);
		case USB_DESCTYPE_OSC:
			return UsbDescConfiguration(DevNo, pCfg, Index, Speed, true,
										pLength);
		default:
			return nullptr;
	}
}

bool UsbEnable(int DevNo)
{
	if (DevNo != s_Core.DevNo)
	{
		return false;
	}

	// First pass of the process event: reports the cable level and retries the
	// connection of a board that started without a cable.
	UsbProcessQue(DevNo);

	return UsbDevEnable();
}

void UsbDisable(int DevNo)
{
	if (DevNo == s_Core.DevNo)
	{
		UsbDevDisable();
	}
}

// Default for an application without an OS, see usb.h. Interrupt context.
__attribute__((weak)) bool UsbEvtQue(uint32_t EvtId, void *pCtx,
									  UsbEvtQueHandler_t Handler)
{
	return AppEvtHandlerQue(EvtId, pCtx, Handler);
}

// Set while the process event is in the queue, so that it is queued once
static volatile bool s_bUsbProcessQueued = false;
static volatile bool s_bUsbProcessOwed = false;

static void UsbProcessEvt(uint32_t Evt, void *pCtx)
{
	(void)pCtx;

	s_bUsbProcessQueued = false;
	UsbProcess((int)Evt);
}

void UsbProcessQue(int DevNo)
{
	if (DevNo != s_Core.DevNo || s_bUsbProcessQueued)
	{
		return;
	}

	s_bUsbProcessQueued = true;
	s_bUsbProcessOwed =
		UsbEvtQue((uint32_t)DevNo, nullptr, UsbProcessEvt) == false;
	if (s_bUsbProcessOwed)
	{
		s_bUsbProcessQueued = false;
	}
}

void UsbCheckStatus(void)
{
	if (s_bUsbProcessOwed)
	{
		UsbProcessQue(s_Core.DevNo);
	}
}

void UsbProcess(int DevNo)
{
	if (DevNo != s_Core.DevNo)
	{
		return;
	}

	UsbDevProcess();

	// Cable events are derived here rather than reported by the port, which
	// only exposes the level. UsbDevProcess has already polled the controller,
	// so this edge is against a fresh reading.
	const bool vbus = UsbCtrlrVbusDetected(s_Core.DevNo);

	if (vbus != s_Core.VbusLast)
	{
		s_Core.VbusLast = vbus;
		if (!vbus)
		{
			UsbCoreNotifyDetach();
		}

		if (s_Core.DevCfg.EvtHandler != nullptr)
		{
			s_Core.DevCfg.EvtHandler(s_Core.DevNo,
								   vbus ? USB_EVT_ATTACHED : USB_EVT_DETACHED);
		}
	}
}

UsbSpeed_t UsbGetSpeed(int DevNo)
{
	return UsbCtrlrHighSpeed(DevNo) ? USB_SPEED_HIGH : USB_SPEED_FULL;
}

bool UsbConfigured(int DevNo)
{
	return DevNo == s_Core.DevNo && UsbDevMounted();
}

bool UsbSuspended(int DevNo)
{
	return DevNo == s_Core.DevNo && UsbDevSuspended();
}

bool UsbRemoteWakeupEnabled(int DevNo)
{
	return DevNo == s_Core.DevNo && UsbCoreRemoteWakeupEnabled();
}

bool UsbRemoteWakeup(int DevNo)
{
	return DevNo == s_Core.DevNo && UsbCoreRemoteWakeup();
}

bool UsbEpSetHalt(int DevNo, uint8_t EpNo, bool bIn, bool Halt)
{
	if (DevNo != s_Core.DevNo || EpNo == 0U || EpNo >= 16U ||
		!UsbCoreEndpointExists(EpNo, bIn))
	{
		return false;
	}

	UsbCoreSetEndpointHalt(EpNo, bIn, Halt);
	return true;
}

bool UsbEpHalted(int DevNo, uint8_t EpNo, bool bIn)
{
	return DevNo == s_Core.DevNo && EpNo != 0U && EpNo < 16U &&
		UsbCoreEndpointExists(EpNo, bIn) &&
		UsbCoreEndpointHalted(EpNo, bIn);
}

const UsbCfg_t *UsbGetCfg(int DevNo)
{
	return DevNo == s_Core.DevNo ? UsbDevGetCfg() : nullptr;
}

const char *UsbGetSerial(int DevNo)
{
	return DevNo == s_Core.DevNo ? UsbDevGetSerial() : nullptr;
}

uint8_t UsbGetAddress(int DevNo)
{
	return DevNo == s_Core.DevNo ? UsbCoreAddress() : 0;
}

uint8_t UsbGetConfiguration(int DevNo)
{
	return DevNo == s_Core.DevNo ? UsbCoreConfiguration() : 0;
}

uint8_t UsbGetAlternate(int DevNo, uint8_t InterfaceNo)
{
	return DevNo == s_Core.DevNo ? UsbCoreAlternate(InterfaceNo) : 0;
}
