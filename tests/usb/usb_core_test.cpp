/**-------------------------------------------------------------------------
@file	usb_core_test.cpp

@brief	Host regression tests for the native IOsonata USB device core.

Links the production usb.cpp against a fake controller so Chapter 9,
EP0 sequencing and USB device class dispatch can be exercised without hardware.

@author	Hoang Nguyen Hoan
@date	Sep. 2, 2026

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
#include <stdio.h>
#include <string.h>
#include <initializer_list>

#include "app_evt_handler.h"
#include "usb/usb.h"
#include "usb/usbd_epalloc.h"

#define TEST_DEVNO		0

#define EP0_OUT		0x00U
#define EP0_IN		0x80U
#define EP1_OUT		0x01U
#define EP1_IN		0x81U
#define EP2_IN		0x82U

#define STD_DEV_OUT	0x00U
#define STD_IF_OUT		0x01U
#define STD_EP_OUT		0x02U
#define STD_DEV_IN		0x80U
#define STD_IF_IN		0x81U
#define STD_EP_IN		0x82U
#define CLASS_IF_OUT	0x21U
#define CLASS_EP_OUT	0x22U

#define CLASS_NO_DATA	0x40U
#define CLASS_OUT_DATA	0x41U
#define XFER_LOG_CNT	32
#define STAGE_LOG_CNT	16

#define CHECK(_Expr) \
	do { \
		if (!(_Expr)) { \
			printf("FAIL %s:%d: %s\n", __func__, __LINE__, #_Expr); \
			return false; \
		} \
	} while (0)

typedef struct {
	uint8_t EpAddr;
	uint8_t *pBuffer;
	uint16_t Length;
	uint8_t Data[4];
} XferLog_t;

typedef struct {
	XferLog_t Xfer[XFER_LOG_CNT];
	int XferCnt;
	int IntEnableCnt;
	int IntDisableCnt;
	int ConnectCnt;
	int DisconnectCnt;
	int RemoteWakeCnt;
	int SofEnableCnt;
	int IsoServiceCnt;
	int SofEpCnt;
	int SetAddressCnt;
	int CloseAllCnt;
	int StallCnt;
	int ClearStallCnt;
	uint8_t LastAddress;
	uint8_t LastStallEp;
	uint8_t LastClearStallEp;
	bool SofEnabled;
	uint16_t LastIsoServiceValue;
} CtrlrState_t;

typedef struct {
	UsbCtrlStage_t Stage[STAGE_LOG_CNT];
	uint16_t StageLen[STAGE_LOG_CNT];
	int StageCnt;
	int ConfigCnt;
	uint8_t LastConfig;
	int SetIfCnt;
	uint8_t LastAlt;
	int ResetCnt;
	int ProcessCnt;
	uint8_t CtrlBuffer[16];
} FuncState_t;

typedef struct {
	uint8_t Config[64];
	uint16_t ConfigLen;
} DescState_t;

static CtrlrState_t s_Ctrlr;
static FuncState_t s_Class;
static DescState_t s_Desc;
static bool s_VbusDetected = true;
static int s_Ep0Limit = 65535;
static uint8_t s_OutPacket[64];
static uint8_t s_LongResponse[1024];
static uint16_t s_LongLength;
static bool RecordEp0(uint8_t EpAddr, uint8_t *pBuffer, uint16_t Length);

// One interface: alternate 0 owns EP1 OUT/IN, alternate 1 owns EP2 IN.
static const uint8_t s_ConfigDesc[] = {
	9, USB_DESCTYPE_INTERFACE, 0, 0, 2, USB_INTRFCLASS_VENDOR, 0, 0, 0,
	7, USB_DESCTYPE_ENDPOINT, EP1_OUT, 2, 64, 0, 0,
	7, USB_DESCTYPE_ENDPOINT, EP1_IN, 2, 64, 0, 0,
	9, USB_DESCTYPE_INTERFACE, 0, 1, 1, USB_INTRFCLASS_VENDOR, 0, 0, 0,
	7, USB_DESCTYPE_ENDPOINT, EP2_IN, 2, 64, 0, 0
};

static const uint8_t s_IsoConfigDesc[] = {
	9, USB_DESCTYPE_INTERFACE, 0, 0, 0, USB_INTRFCLASS_VENDOR, 0, 0, 0,
	9, USB_DESCTYPE_INTERFACE, 0, 1, 2, USB_INTRFCLASS_VENDOR, 0, 0, 0,
	7, USB_DESCTYPE_ENDPOINT, 0x08U, USB_ENDPATT_TRANS_ISO, 63, 0, 2,
	7, USB_DESCTYPE_ENDPOINT, 0x88U, USB_ENDPATT_TRANS_ISO, 63, 0, 2
};

static const XferLog_t *LastXfer(void)
{
	return s_Ctrlr.XferCnt > 0 ? &s_Ctrlr.Xfer[s_Ctrlr.XferCnt - 1] : nullptr;
}

static void ClearCtrlrLog(void)
{
	memset(&s_Ctrlr, 0, sizeof(s_Ctrlr));
}

static void Setup(uint8_t Type, uint8_t Request, uint16_t Value,
				  uint16_t Index, uint16_t Length)
{
	UsbCtrlrEvt_t evt = {};
	evt.Type = USB_CTRLR_EVT_SETUP;
	evt.Setup.bmRequestType = Type;
	evt.Setup.bRequest = Request;
	evt.Setup.wValue = Value;
	evt.Setup.wIndex = Index;
	evt.Setup.wLength = Length;
	UsbDevProcessEvent(TEST_DEVNO, &evt);
	// The controller automatically arms an OUT data stage from SETUP.
	if ((Type & 0x80U) == 0U && Length != 0U)
		(void)RecordEp0(EP0_OUT, nullptr, Length);
}

static void Complete(uint8_t EpAddr, uint16_t Length,
					 UsbCtrlrXferResult_t Result = USB_CTRLR_XFER_SUCCESS)
{
	UsbCtrlrEvt_t evt = {};
	evt.Type = USB_CTRLR_EVT_XFER_CMPL;
	evt.Xfer.EpAddr = EpAddr;
	evt.Xfer.Length = Length;
	evt.Xfer.Result = Result;
	evt.Xfer.pBuffer = s_OutPacket;
	UsbDevProcessEvent(TEST_DEVNO, &evt);
}

static void Event(UsbCtrlrEvtType_t Type)
{
	UsbCtrlrEvt_t evt = {};
	evt.Type = Type;
	UsbDevProcessEvent(TEST_DEVNO, &evt);
}

static void Sof(uint16_t FrameNo)
{
	UsbCtrlrEvt_t evt = {};
	evt.Type = USB_CTRLR_EVT_SOF;
	evt.FrameNo = FrameNo;
	UsbDevProcessEvent(TEST_DEVNO, &evt);
}

static bool Request(const UsbSetupData_t *pSetup, UsbCtrlStage_t Stage,
					uint8_t **ppData, uint16_t *pLength)
{
	if (s_Class.StageCnt < STAGE_LOG_CNT)
	{
		s_Class.Stage[s_Class.StageCnt] = Stage;
		s_Class.StageLen[s_Class.StageCnt] = pLength != nullptr ? *pLength : 0;
		s_Class.StageCnt++;
	}
	if (Stage != USB_CTRL_SETUP)
	{
		return true;
	}
	if (pSetup->bRequest == 0x42U)
	{
		*ppData = s_LongResponse;
		*pLength = s_LongLength;
		return true;
	}
	if (pSetup->bRequest == CLASS_NO_DATA && pSetup->wLength == 0)
	{
		*ppData = nullptr;
		*pLength = 0;
		return true;
	}
	if (pSetup->bRequest == CLASS_OUT_DATA &&
		pSetup->wLength <= sizeof(s_Class.CtrlBuffer))
	{
		*ppData = s_Class.CtrlBuffer;
		*pLength = sizeof(s_Class.CtrlBuffer);
		return true;
	}
	if ((pSetup->bmRequestType & USB_REQTYPE_MASK_TYPE) ==
			USB_REQTYPE_STANDARD &&
		pSetup->bRequest == USB_REQ_GET_DESCRIPTOR &&
		(uint8_t)(pSetup->wValue >> 8) == USB_DESCTYPE_HID_REPORT)
	{
		s_Class.CtrlBuffer[0] = 0x05U;
		s_Class.CtrlBuffer[1] = 0x01U;
		s_Class.CtrlBuffer[2] = 0x09U;
		*ppData = s_Class.CtrlBuffer;
		*pLength = 3U;
		return true;
	}
	return false;
}

static bool Configure(uint8_t Value)
{
	s_Class.ConfigCnt++;
	s_Class.LastConfig = Value;
	return true;
}

static bool SetInterface(uint8_t, uint8_t Alternate)
{
	s_Class.SetIfCnt++;
	s_Class.LastAlt = Alternate;
	return true;
}

static void ClassReset(void)
{
	s_Class.ResetCnt++;
}

static void ClassProcess(void)
{
	s_Class.ProcessCnt++;
}

class FixtureUsbDeviceClass final : public UsbDeviceClass {
public:
	bool Control(const UsbSetupData_t *pSetup, UsbCtrlStage_t Stage,
				 uint8_t **ppData, uint16_t *pLength) override {
		return Request(pSetup, Stage, ppData, pLength);
	}
	bool SelectConfig(uint8_t ConfigValue) override {
		return Configure(ConfigValue);
	}
	bool SelectInterface(uint8_t InterfaceNo, uint8_t Option) override {
		return vWithSetInterface && SetInterface(InterfaceNo, Option);
	}
	void Reset(void) override { ClassReset(); }
	void Process(void) override { ClassProcess(); }
	bool vWithSetInterface = true;
};

static FixtureUsbDeviceClass s_FixtureClass;

static bool Fixture(bool WithSetInterface = true,
					UsbDeviceClass *pClass = nullptr)
{
	memset(&s_Ctrlr, 0, sizeof(s_Ctrlr));
	memset(&s_Class, 0, sizeof(s_Class));
	memset(&s_Desc, 0, sizeof(s_Desc));
	s_VbusDetected = true;
	memcpy(s_Desc.Config, s_ConfigDesc, sizeof(s_ConfigDesc));
	s_Desc.ConfigLen = sizeof(s_ConfigDesc);

	// Endpoint zero packet size and maximum speed are no longer given here.
	// They come from usb_ctrlr.h for this controller number.
	UsbCfg_t core = {};
	core.DevNo = TEST_DEVNO;
	core.Vid = 0x1209;
	core.Pid = 0x0001;
	core.pManufacturer = "1234567890123456789012345678901";
	core.bSelfPowered = true;
	core.bRemoteWakeup = true;
	core.MaxPower = 100U;
	if (!UsbInit(&core))
	{
		return false;
	}

	s_FixtureClass.vWithSetInterface = WithSetInterface;
	UsbDeviceClass *pObject = pClass != nullptr ? pClass : &s_FixtureClass;
	if (!UsbClassRegister(TEST_DEVNO, pObject, 0, 1,
		(1U << 1) | (1U << 2), (1U << 1)))
	{
		return false;
	}
	if (!UsbDescRegister(TEST_DEVNO, pObject,
		s_Desc.Config, s_Desc.ConfigLen, nullptr) || !UsbEnable(TEST_DEVNO))
	{
		return false;
	}
	return s_Ctrlr.IntEnableCnt == 1 && s_Ctrlr.ConnectCnt == 1;
}

static void QueueTestEvent(uint32_t Event, void *pContext)
{
	*static_cast<uint32_t *>(pContext) |= 1UL << Event;
}

// The application gives the queue its memory. UsbInit does not own it.
alignas(4) uint8_t g_AppEvtHandlerQueMem[APPEVT_HANDLER_QUE_MEMSIZE(16)];

static bool TestAppEvtQueue(void)
{
	CHECK(AppEvtHandlerInit(g_AppEvtHandlerQueMem, sizeof(g_AppEvtHandlerQueMem)));
	CHECK(Fixture());
	uint32_t events = 0U;
	// Work queued before UsbInit stays queued, and the default UsbEvtQue
	// puts USB work in the same queue.
	CHECK(UsbEvtQue(0U, &events, QueueTestEvent));
	CHECK(Fixture());
	AppEvtHandlerExec();
	CHECK(events == 1U);
	events = 0U;
	for (uint32_t i = 0U; i < 16U; i++)
	{
		CHECK(AppEvtHandlerQue(i, &events, QueueTestEvent));
	}
	CHECK(!AppEvtHandlerQue(16U, &events, QueueTestEvent));
	AppEvtHandlerExec();
	CHECK(events == 0xFFFFU);
	return true;
}

// The application does not call UsbProcess: controller events and UsbEnable
// queue one process event through UsbEvtQue, which the application event
// queue runs, however many events arrive before it runs.
static bool TestProcessEvent(void)
{
	CHECK(Fixture());
	AppEvtHandlerExec();
	const int before = s_Class.ProcessCnt;

	// SOF has no class work: nothing is queued
	Sof(1U);
	Sof(2U);
	CHECK(!AppEvtHandlerPending());

	// A bus state change queues it, once
	Event(USB_CTRLR_EVT_SUSPEND);
	UsbProcessQue(TEST_DEVNO);
	CHECK(s_Class.ProcessCnt == before);
	CHECK(AppEvtHandlerExec() == false);
	CHECK(s_Class.ProcessCnt == before + 1);

	// Queued again once it has run
	Event(USB_CTRLR_EVT_RESUME);
	AppEvtHandlerExec();
	CHECK(s_Class.ProcessCnt == before + 2);

	// All queued callbacks belong to the application. The USB process event
	// is refused, then recovered by the status check after normal dispatch.
	uint32_t events = 0U;
	for (uint32_t i = 0U; i < 16U; i++)
	{
		CHECK(AppEvtHandlerQue(i, &events, QueueTestEvent));
	}
	UsbProcessQue(TEST_DEVNO);
	UsbCheckStatus(); // Still full: keep the request owed.
	AppEvtHandlerExec();
	CHECK(events == 0xFFFFU);
	CHECK(s_Class.ProcessCnt == before + 2);
	UsbCheckStatus();
	UsbCheckStatus(); // Already queued: no duplicate callback.
	CHECK(AppEvtHandlerPending());
	AppEvtHandlerExec();
	CHECK(s_Class.ProcessCnt == before + 3);
	UsbCheckStatus();
	CHECK(!AppEvtHandlerPending());

	// A main loop that only calls AppEvtHandlerExec: the refusal is retried
	// by the status check that AppEvtHandlerExec runs on the empty queue.
	events = 0U;
	for (uint32_t i = 0U; i < 16U; i++)
	{
		CHECK(AppEvtHandlerQue(i, &events, QueueTestEvent));
	}
	UsbProcessQue(TEST_DEVNO);
	CHECK(s_Class.ProcessCnt == before + 3);
	int passes = 0;
	while (AppEvtHandlerExec() && passes < 4)
	{
		passes++;
	}
	CHECK(events == 0xFFFFU);
	CHECK(s_Class.ProcessCnt == before + 4);
	CHECK(!AppEvtHandlerPending());

	// Without a refusal, the empty queue runs no status check
	CHECK(AppEvtHandlerExec() == false);
	CHECK(s_Class.ProcessCnt == before + 4);
	return true;
}

static bool SetAddress(uint8_t Address)
{
	int base = s_Ctrlr.XferCnt;
	Setup(STD_DEV_OUT, USB_REQ_SET_ADDRESS, Address, 0, 0);
	if (s_Ctrlr.XferCnt != base + 1 || LastXfer()->EpAddr != EP0_IN ||
		LastXfer()->Length != 0 || UsbGetAddress(TEST_DEVNO) == Address)
	{
		return false;
	}
	Complete(EP0_IN, 0);
	return UsbGetAddress(TEST_DEVNO) == Address;
}

static bool SetConfig(uint8_t Value)
{
	int base = s_Ctrlr.XferCnt;
	Setup(STD_DEV_OUT, USB_REQ_SET_CONFIGURATION, Value, 0, 0);
	if (s_Ctrlr.XferCnt != base + 1 || LastXfer()->EpAddr != EP0_IN ||
		LastXfer()->Length != 0 || UsbGetConfiguration(TEST_DEVNO) != Value)
	{
		return false;
	}
	Complete(EP0_IN, 0);
	return true;
}

static bool TestEnableRequiresDescriptor(void)
{
	memset(&s_Ctrlr, 0, sizeof(s_Ctrlr));

	UsbCfg_t core = {};
	core.DevNo = TEST_DEVNO;
	core.Mode = USB_MODE_DEVICE;
	core.Vid = 0x1209U;
	core.Pid = 0x0001U;
	CHECK(UsbInit(&core));

	// The controller must remain disconnected until a class has registered a
	// valid configuration descriptor for EP0 to serve.
	CHECK(!UsbEnable(TEST_DEVNO));
	CHECK(s_Ctrlr.IntEnableCnt == 0);
	CHECK(s_Ctrlr.ConnectCnt == 0);
	return true;
}

static bool TestDescriptors(void)
{
	CHECK(Fixture());
	ClearCtrlrLog();
	Setup(STD_DEV_IN, USB_REQ_GET_DESCRIPTOR,
		  (uint16_t)(USB_DESCTYPE_DEVICE << 8), 0, 8);
	CHECK(s_Ctrlr.XferCnt == 1 && LastXfer()->EpAddr == EP0_IN);
	CHECK(LastXfer()->Length == 8 && LastXfer()->Data[0] == 18);
	Complete(EP0_IN, 8);
	CHECK(LastXfer()->EpAddr == EP0_OUT && LastXfer()->Length == 0);
	Complete(EP0_OUT, 0);

	int base = s_Ctrlr.XferCnt;
	Setup(STD_DEV_IN, USB_REQ_GET_DESCRIPTOR,
		  (uint16_t)(USB_DESCTYPE_CONFIGURATION << 8), 0, 255);
	CHECK(s_Ctrlr.XferCnt == base + 1);
	CHECK(LastXfer()->Length == sizeof(UsbCfgDesc_t) + sizeof(s_ConfigDesc));

	int stalls = s_Ctrlr.StallCnt;
	Setup(STD_DEV_IN, USB_REQ_GET_DESCRIPTOR,
		  (uint16_t)(USB_DESCTYPE_DEVICE << 8), 1, 18);
	CHECK(s_Ctrlr.StallCnt == stalls + 1);
	return true;
}

static bool TestStringDescriptorBounds(void)
{
	// Reuse the descriptor buffer with both growing and shrinking strings.
	for (unsigned count : {0U, 1U, 31U, 32U, 33U, 64U, 1U, 0U})
	{
		char text[65];
		memset(text, 'A', count);
		text[count] = '\0';
		UsbCfg_t cfg = {};
		cfg.Vid = 0x1209U;
		cfg.Pid = 1U;
		cfg.pManufacturer = text;
		CHECK(UsbInit(&cfg));

		uint16_t len = 0U;
		const uint8_t *desc = UsbGetDescriptor(TEST_DEVNO,
			USB_DESCTYPE_STRING, 1U, 0x0409U, USB_SPEED_FULL, &len);
		const unsigned used = count < 32U ? count : 32U;
		CHECK(desc != nullptr && len == 2U + used * 2U);
		CHECK(desc[0] == len && desc[1] == USB_DESCTYPE_STRING);
		for (unsigned i = 0; i < used; ++i)
			CHECK(desc[2U + i * 2U] == 'A' && desc[3U + i * 2U] == 0U);
	}
	return true;
}

static bool TestDescriptorValidation(void)
{
	CHECK(Fixture());
	ClearCtrlrLog();
	s_Desc.Config[32] = 6U;
	Setup(STD_DEV_IN, USB_REQ_GET_DESCRIPTOR,
		  (uint16_t)(USB_DESCTYPE_CONFIGURATION << 8), 0, 255);
	CHECK(s_Ctrlr.StallCnt == 1 && s_Ctrlr.XferCnt == 0);

	memcpy(s_Desc.Config, s_ConfigDesc, sizeof(s_ConfigDesc));
	s_Desc.Config[9] = 1;
	Setup(STD_DEV_IN, USB_REQ_GET_DESCRIPTOR,
		  (uint16_t)(USB_DESCTYPE_CONFIGURATION << 8), 0, 255);
	CHECK(s_Ctrlr.StallCnt == 2 && s_Ctrlr.XferCnt == 0);

	return true;
}

static bool TestControlZlp(void)
{
	CHECK(Fixture());
	ClearCtrlrLog();
	Setup(STD_DEV_IN, USB_REQ_GET_DESCRIPTOR,
		  (uint16_t)((USB_DESCTYPE_STRING << 8) | 1), 0x0409, 65);
	CHECK(s_Ctrlr.XferCnt == 1 && LastXfer()->Length == 64);
	Complete(EP0_IN, 64);
	CHECK(s_Ctrlr.XferCnt == 2 && LastXfer()->EpAddr == EP0_IN &&
		LastXfer()->Length == 0);
	Complete(EP0_IN, 0);
	CHECK(s_Ctrlr.XferCnt == 3 && LastXfer()->EpAddr == EP0_OUT &&
		LastXfer()->Length == 0);
	Complete(EP0_OUT, 0);
	return true;
}

static bool TestControlChunks(void)
{
	for (int limit : {64, 256})
	for (uint16_t length : {256, 257, 283, 512, 513, 1024})
	for (int extra : {0, 1})
	{
		CHECK(Fixture());
		CHECK(SetAddress(2) && SetConfig(1));
		ClearCtrlrLog();
		s_Class.StageCnt = 0;
		s_Ep0Limit = limit;
		s_LongLength = length;
		for (int i = 0; i < length; ++i)
			s_LongResponse[i] = (uint8_t)(i * 17 + (i >> 8));
		Setup(0xA1U, 0x42U, 0, 0, length + extra);
		int offset = 0;
		while (offset < length)
		{
			const int copied = length - offset < limit ? length - offset : limit;
			CHECK(LastXfer()->EpAddr == EP0_IN && LastXfer()->Length == copied);
			CHECK(LastXfer()->pBuffer == s_LongResponse + offset);
			CHECK(LastXfer()->Data[0] == s_LongResponse[offset]);
			CHECK(s_Class.StageCnt == 1);
			Complete(EP0_IN, 0); // IN progress comes from Send, not this notification.
			offset += copied;
		}
		CHECK(s_Class.StageCnt == 2 && s_Class.Stage[1] == USB_CTRL_DATA);
		CHECK(s_Class.StageLen[1] == length);
		if (extra && (length % 64U) == 0U)
		{
			CHECK(LastXfer()->EpAddr == EP0_IN && LastXfer()->Length == 0);
			Complete(EP0_IN, 0);
		}
		CHECK(LastXfer()->EpAddr == EP0_OUT && LastXfer()->Length == 0);
		Complete(EP0_OUT, 0);
		CHECK(!s_Ctrlr.StallCnt && s_Class.StageCnt == 3);
		CHECK(s_Class.Stage[2] == USB_CTRL_COMPLETE && s_Class.StageLen[2] == length);
	}
	s_Ep0Limit = 65535;

	for (uint16_t length : {1, 64, 65, 129})
	for (bool shortPacket : {false, true})
	{
		CHECK(Fixture());
		CHECK(SetAddress(2) && SetConfig(1));
		ClearCtrlrLog();s_Class.StageCnt = 0;s_LongLength = length;
		memset(s_LongResponse, 0, sizeof(s_LongResponse));
		Setup(CLASS_IF_OUT, 0x42U, 0, 0, length);
		const int total = shortPacket ? length - 1 : length;
		int offset = 0;
		do
		{
			const int received = total - offset < 64 ? total - offset : 64;
			for (int i = 0; i < received; ++i)s_OutPacket[i] = (uint8_t)(offset + i);
			CHECK(s_Class.StageCnt == 1);
			Complete(EP0_OUT, received);
			memset(s_OutPacket, 0xFF, sizeof(s_OutPacket));
			offset += received;
			if (received < 64 || offset == length)
				break;
		} while (true);
		CHECK(s_Class.StageCnt == 2 && s_Class.StageLen[1] == total);
		for (int i = 0; i < total; ++i)CHECK(s_LongResponse[i] == (uint8_t)i);
		CHECK(LastXfer()->EpAddr == EP0_IN && LastXfer()->Length == 0);
		Complete(EP0_IN, 0);
		CHECK(s_Class.StageCnt == 3 && s_Class.Stage[2] == USB_CTRL_COMPLETE);
	}
	for (uint16_t length : {1, 65})
	{
		CHECK(Fixture());
		CHECK(SetAddress(2) && SetConfig(1));
		ClearCtrlrLog();s_Class.StageCnt = 0;s_LongLength = length;
		memset(s_LongResponse, 0xCC, sizeof(s_LongResponse));
		Setup(CLASS_IF_OUT, 0x42U, 0, 0, length);
		memset(s_OutPacket, 0x55, sizeof(s_OutPacket));
		if (length > 64)
			Complete(EP0_OUT, 64);
		Complete(EP0_OUT, 2);
		CHECK(s_Ctrlr.StallCnt == 1 && s_Class.StageCnt == 2);
		CHECK(s_Class.Stage[1] == USB_CTRL_ABORT);
		for (unsigned n = length - 1; n < sizeof(s_LongResponse); ++n)
			CHECK(s_LongResponse[n] == 0xCC);
	}

	return true;
}

static bool TestAddress(void)
{
	CHECK(Fixture());
	ClearCtrlrLog();
	CHECK(SetAddress(7));
	CHECK(s_Ctrlr.SetAddressCnt == 1 && s_Ctrlr.LastAddress == 7);

	Setup(STD_DEV_OUT, USB_REQ_SET_ADDRESS, 9, 0, 0);
	CHECK(UsbGetAddress(TEST_DEVNO) == 7);
	Setup(STD_DEV_IN, USB_REQ_GET_DESCRIPTOR,
		  (uint16_t)(USB_DESCTYPE_DEVICE << 8), 0, 8);
	Complete(EP0_IN, 8);
	Complete(EP0_OUT, 0);
	CHECK(UsbGetAddress(TEST_DEVNO) == 7);

	Setup(STD_DEV_OUT, USB_REQ_SET_ADDRESS, 11, 0, 0);
	Event(USB_CTRLR_EVT_RESET);
	CHECK(UsbGetAddress(TEST_DEVNO) == 0);
	int calls = s_Ctrlr.SetAddressCnt;
	int stalls = s_Ctrlr.StallCnt;
	Setup(STD_DEV_OUT, USB_REQ_SET_ADDRESS, 128, 0, 0);
	CHECK(s_Ctrlr.SetAddressCnt == calls && s_Ctrlr.StallCnt == stalls + 1);
	UsbCtrlrEvt_t evt = {};
	evt.Type = USB_CTRLR_EVT_ADDRESS;
	evt.Address = UINT8_MAX;
	UsbDevProcessEvent(TEST_DEVNO, &evt);
	CHECK(UsbGetAddress(TEST_DEVNO) == 0);
	CHECK(SetConfig(1));
	Event(USB_CTRLR_EVT_RESET);
	CHECK(!UsbConfigured(TEST_DEVNO));
	return true;
}

static bool TestConfiguration(void)
{
	CHECK(Fixture());
	ClearCtrlrLog();
	Setup(STD_DEV_OUT, USB_REQ_SET_CONFIGURATION, 1, 0, 0);
	CHECK(s_Ctrlr.StallCnt == 1 && UsbGetConfiguration(TEST_DEVNO) == 0);
	CHECK(SetAddress(5));
	CHECK(SetConfig(1));
	CHECK(UsbConfigured(TEST_DEVNO) && s_Class.LastConfig == 1);
	Setup(STD_DEV_IN, USB_REQ_GET_CONFIGURATION, 0, 0, 1);
	CHECK(LastXfer()->Length == 1 && LastXfer()->Data[0] == 1);
	Complete(EP0_IN, 1);
	Complete(EP0_OUT, 0);

	CHECK(SetConfig(0));
	CHECK(!UsbConfigured(TEST_DEVNO) && s_Class.LastConfig == 0);
	int stalls = s_Ctrlr.StallCnt;
	Setup(STD_DEV_OUT, USB_REQ_SET_CONFIGURATION, 2, 0, 0);
	CHECK(s_Ctrlr.StallCnt == stalls + 1 && UsbGetConfiguration(TEST_DEVNO) == 0);
	return true;
}

static bool TestStandardRequestTypes(void)
{
	const struct {
		uint8_t request;
		uint8_t type;
		uint16_t value;
		uint16_t length;
	} requests[] = {
		{ USB_REQ_GET_DESCRIPTOR, STD_DEV_IN, USB_DESCTYPE_DEVICE << 8, 18 },
		{ USB_REQ_SET_ADDRESS, STD_DEV_OUT, 5, 0 },
		{ USB_REQ_GET_CONFIGURATION, STD_DEV_IN, 0, 1 },
		{ USB_REQ_SET_CONFIGURATION, STD_DEV_OUT, 1, 0 },
		{ USB_REQ_GET_INTERFACE, STD_IF_IN, 0, 1 },
		{ USB_REQ_SET_INTERFACE, STD_IF_OUT, 0, 0 },
	};

	for (const auto &request : requests)
	{
		for (unsigned type = 0; type < 256U; ++type)
		{
			if ((type & USB_REQTYPE_MASK_TYPE) != USB_REQTYPE_STANDARD)
				continue;
			CHECK(Fixture());
			CHECK(SetAddress(3));
			if (request.request != USB_REQ_SET_ADDRESS)
				CHECK(SetConfig(1));
			ClearCtrlrLog();
			Setup((uint8_t)type, request.request, request.value, 0, request.length);
			CHECK(s_Ctrlr.StallCnt == (type == request.type ? 0 : 1));
		}
	}
	return true;
}

static bool TestInterfaceAndHalt(void)
{
	CHECK(Fixture());
	ClearCtrlrLog();
	CHECK(SetAddress(3) && SetConfig(1));

	Setup(STD_IF_IN, USB_REQ_GET_INTERFACE, 0, 0, 1);
	CHECK(LastXfer()->Length == 1 && LastXfer()->Data[0] == 0);
	Complete(EP0_IN, 1);
	Complete(EP0_OUT, 0);

	int stalls = s_Ctrlr.StallCnt;
	Setup(STD_EP_IN, USB_REQ_GET_STATUS, 0, EP2_IN, 2);
	CHECK(s_Ctrlr.StallCnt == stalls + 1);

	Setup(STD_EP_OUT, USB_REQ_SET_FEATURE,
		  USB_FEATSEL_ENDPOINT_HALT, EP1_IN, 0);
	CHECK(s_Ctrlr.LastStallEp == EP1_IN);
	CHECK(UsbEpHalted(TEST_DEVNO, 1U, true));
	CHECK(!UsbEpHalted(TEST_DEVNO, 2U, true));
	Complete(EP0_IN, 0);
	Setup(STD_EP_IN, USB_REQ_GET_STATUS, 0, EP1_IN, 2);
	CHECK((LastXfer()->Data[0] & USB_ENDPSTATUS_HALT) != 0);
	Complete(EP0_IN, 2);
	Complete(EP0_OUT, 0);

	CHECK(UsbEpSetHalt(TEST_DEVNO, 1U, false, true));
	CHECK(UsbEpHalted(TEST_DEVNO, 1U, false));
	CHECK(s_Ctrlr.LastStallEp == EP1_OUT);
	CHECK(UsbEpSetHalt(TEST_DEVNO, 1U, false, false));
	CHECK(!UsbEpHalted(TEST_DEVNO, 1U, false));
	CHECK(s_Ctrlr.LastClearStallEp == EP1_OUT);
	CHECK(!UsbEpSetHalt(TEST_DEVNO, 2U, true, true));

	Setup(STD_IF_OUT, USB_REQ_SET_INTERFACE, 1, 0, 0);
	CHECK(s_Class.SetIfCnt == 1 && s_Class.LastAlt == 1);
	CHECK(UsbGetAlternate(TEST_DEVNO, 0) == 1);
	Complete(EP0_IN, 0);

	Setup(STD_EP_IN, USB_REQ_GET_STATUS, 0, EP2_IN, 2);
	CHECK(LastXfer()->Length == 2 && LastXfer()->Data[0] == 0);
	Complete(EP0_IN, 2);
	Complete(EP0_OUT, 0);

	stalls = s_Ctrlr.StallCnt;
	Setup(STD_EP_IN, USB_REQ_GET_STATUS, 0, EP1_IN, 2);
	CHECK(s_Ctrlr.StallCnt == stalls + 1);

	Setup(STD_IF_OUT, USB_REQ_SET_INTERFACE, 0, 0, 0);
	CHECK(s_Class.SetIfCnt == 2 && s_Class.LastAlt == 0);
	CHECK(UsbGetAlternate(TEST_DEVNO, 0) == 0);
	Complete(EP0_IN, 0);

	Setup(STD_EP_IN, USB_REQ_GET_STATUS, 0, EP1_IN, 2);
	CHECK(LastXfer()->Length == 2 && LastXfer()->Data[0] == 0);
	Complete(EP0_IN, 2);
	Complete(EP0_OUT, 0);

	Setup(STD_EP_OUT, USB_REQ_SET_FEATURE,
		  USB_FEATSEL_ENDPOINT_HALT, EP1_IN, 0);
	CHECK(s_Ctrlr.LastStallEp == EP1_IN);
	Complete(EP0_IN, 0);
	Setup(STD_IF_OUT, USB_REQ_SET_INTERFACE, 0, 0, 0);
	CHECK(s_Class.SetIfCnt == 3 && UsbGetAlternate(TEST_DEVNO, 0) == 0);
	Complete(EP0_IN, 0);

	Setup(STD_EP_IN, USB_REQ_GET_STATUS, 0, EP1_IN, 2);
	CHECK(LastXfer()->Length == 2 && LastXfer()->Data[0] == 0);
	Complete(EP0_IN, 2);
	Complete(EP0_OUT, 0);
	return true;
}

static bool TestInterfaceRequiresHandler(void)
{
	CHECK(Fixture(false));
	ClearCtrlrLog();
	CHECK(SetAddress(6) && SetConfig(1));

	const int stalls = s_Ctrlr.StallCnt;
	Setup(STD_IF_OUT, USB_REQ_SET_INTERFACE, 0, 0, 0);
	CHECK(s_Ctrlr.StallCnt == stalls + 1);
	CHECK(s_Class.SetIfCnt == 0 && UsbGetAlternate(TEST_DEVNO, 0) == 0);
	return true;
}

static bool TestClassControl(void)
{
	CHECK(Fixture());
	ClearCtrlrLog();
	CHECK(SetAddress(2));

	s_Class.StageCnt = 0;
	int stalls = s_Ctrlr.StallCnt;
	Setup(CLASS_IF_OUT, CLASS_NO_DATA, 0, 0, 0);
	CHECK(s_Ctrlr.StallCnt == stalls + 1 && s_Class.StageCnt == 0);

	stalls = s_Ctrlr.StallCnt;
	Setup(CLASS_EP_OUT, CLASS_NO_DATA, 0, EP1_OUT, 0);
	CHECK(s_Ctrlr.StallCnt == stalls + 1 && s_Class.StageCnt == 0);

	CHECK(SetConfig(1));
	s_Class.StageCnt = 0;

	Setup(STD_IF_IN, USB_REQ_GET_DESCRIPTOR,
		(uint16_t)(USB_DESCTYPE_HID_REPORT << 8), 0, 3);
	CHECK(s_Class.StageCnt == 1 && s_Class.Stage[0] == USB_CTRL_SETUP);
	CHECK(LastXfer()->EpAddr == EP0_IN && LastXfer()->Length == 3);
	CHECK(LastXfer()->Data[0] == 0x05U && LastXfer()->Data[1] == 0x01U &&
		LastXfer()->Data[2] == 0x09U);
	Complete(EP0_IN, 3);
	Complete(EP0_OUT, 0);
	CHECK(s_Class.StageCnt == 3 && s_Class.Stage[1] == USB_CTRL_DATA &&
		s_Class.Stage[2] == USB_CTRL_COMPLETE);
	s_Class.StageCnt = 0;

	Setup(CLASS_IF_OUT, CLASS_NO_DATA, 0, 0, 0);
	CHECK(s_Class.StageCnt == 1 && s_Class.Stage[0] == USB_CTRL_SETUP);
	Complete(EP0_IN, 0);
	CHECK(s_Class.StageCnt == 2 &&
		s_Class.Stage[1] == USB_CTRL_COMPLETE);

	s_Class.StageCnt = 0;
	Setup(CLASS_EP_OUT, CLASS_NO_DATA, 0, EP1_OUT, 0);
	CHECK(s_Class.StageCnt == 1 && s_Class.Stage[0] == USB_CTRL_SETUP);
	Complete(EP0_IN, 0);
	CHECK(s_Class.StageCnt == 2 &&
		s_Class.Stage[1] == USB_CTRL_COMPLETE);

	s_Class.StageCnt = 0;
	stalls = s_Ctrlr.StallCnt;
	Setup(CLASS_EP_OUT, CLASS_NO_DATA, 0, EP2_IN, 0);
	CHECK(s_Ctrlr.StallCnt == stalls + 1 && s_Class.StageCnt == 0);

	// Keep the class registered for interface 0, but remove interface 0
	// from the active descriptor. Dispatch must follow the descriptor.
	s_Desc.Config[2] = 1;
	s_Desc.Config[25] = 1;
	s_Class.StageCnt = 0;
	stalls = s_Ctrlr.StallCnt;
	Setup(CLASS_IF_OUT, CLASS_NO_DATA, 0, 0, 0);
	CHECK(s_Ctrlr.StallCnt == stalls + 1 && s_Class.StageCnt == 0);
	s_Desc.Config[2] = 0;
	s_Desc.Config[25] = 0;

	s_Class.StageCnt = 0;
	Setup(CLASS_IF_OUT, CLASS_OUT_DATA, 0, 0, 4);
	CHECK(LastXfer()->EpAddr == EP0_OUT && LastXfer()->Length == 4);
	Complete(EP0_OUT, 4);
	CHECK(s_Class.StageCnt == 2 && s_Class.Stage[1] == USB_CTRL_DATA &&
		s_Class.StageLen[1] == 4);
	Complete(EP0_IN, 0);
	CHECK(s_Class.StageCnt == 3 &&
		s_Class.Stage[2] == USB_CTRL_COMPLETE && s_Class.StageLen[2] == 4);

	s_Class.StageCnt = 0;
	Setup(CLASS_IF_OUT, CLASS_NO_DATA, 0, 0, 0);
	Setup(STD_DEV_IN, USB_REQ_GET_DESCRIPTOR,
		  (uint16_t)(USB_DESCTYPE_DEVICE << 8), 0, 8);
	CHECK(s_Class.StageCnt == 2 && s_Class.Stage[1] == USB_CTRL_ABORT);
	Complete(EP0_IN, 8);
	Complete(EP0_OUT, 0);

	s_Class.StageCnt = 0;
	Setup(CLASS_IF_OUT, CLASS_NO_DATA, 0, 0, 0);
	UsbDisable(TEST_DEVNO);
	CHECK(s_Class.StageCnt == 2 && s_Class.Stage[1] == USB_CTRL_ABORT);
	CHECK(s_Ctrlr.DisconnectCnt == 1 && s_Ctrlr.IntDisableCnt == 1);
	return true;
}

class TestUsbDeviceClass : public UsbDeviceClass {
public:
	void Detach() override { DetachCnt++; }
	void Reset() override { ResetCnt++; }
	void Process() override { ProcessCnt++; }
	bool Control(const UsbSetupData_t *pSetup, UsbCtrlStage_t Stage,
				 uint8_t **ppData, uint16_t *pLength) override {
		ControlCnt++;
		LastStage = Stage;
		if (Stage == USB_CTRL_SETUP && pSetup->wLength != 0)
		{
			*ppData = ControlData;
			*pLength = sizeof(ControlData);
		}
		return true;
	}
	bool SelectConfig(uint8_t ConfigValue) override {
		ConfigCnt++;
		ConfigurationValue = ConfigValue;
		return ConfigValue == 0 || !RejectConfig;
	}
	bool SelectInterface(uint8_t InterfaceNo, uint8_t OptionValue) override {
		Interface = InterfaceNo;
		Option = OptionValue;
		return true;
	}
	int ResetCnt = 0;
	int DetachCnt = 0;
	int ProcessCnt = 0;
	int ControlCnt = 0;
	int ConfigCnt = 0;
	bool RejectConfig = false;
	UsbCtrlStage_t LastStage = USB_CTRL_ABORT;
	uint8_t ConfigurationValue = 0;
	uint8_t Interface = 0;
	uint8_t Option = 0;
	uint8_t ControlData[4] = {};
};

class EmptyUsbDeviceClass : public UsbDeviceClass {};

class TestUsbHostClass : public UsbHostClass {
public:
	void Reset() override { ResetCnt++; }
	void Process() override { ProcessCnt++; }

	int ResetCnt = 0;
	int ProcessCnt = 0;
};

static bool TestEndpointAllocatorExhaustion(void)
{
	memset(&s_Ctrlr, 0, sizeof(s_Ctrlr));

	UsbCfg_t core = {};
	core.DevNo = TEST_DEVNO;
	core.Vid = 0x1209;
	core.Pid = 0x0001;
	CHECK(UsbInit(&core));

	TestUsbDeviceClass device[9];
	UsbdEpAllocReq_t req = {};
	req.InterfaceCount = 1U;
	req.BidirectionalCount = 1U;

	for (uint8_t i = 0U; i < 7U; i++)
	{
		UsbdEpAllocRes_t alloc = {};
		CHECK(UsbdEpAlloc(TEST_DEVNO, &req, &device[i], &alloc));
		CHECK(alloc.FirstInterface == i);
		CHECK(alloc.Bidirectional[0] == (uint8_t)(i + 1U));
	}

	UsbdEpAllocRes_t alloc = {};
	CHECK(!UsbdEpAlloc(TEST_DEVNO, &req, &device[7], &alloc));

	// The target's fixed ISO endpoint is outside the ordinary EP1..EP7
	// allocator range but still participates in core ownership checking.
	req = {};
	req.InterfaceCount = 1U;
	req.FixedInMask = (uint16_t)(1U << 8);
	req.FixedOutMask = (uint16_t)(1U << 8);
	CHECK(UsbdEpAlloc(TEST_DEVNO, &req, &device[7], &alloc));
	CHECK(alloc.FirstInterface == 7U);
	CHECK(!UsbdEpAlloc(TEST_DEVNO, &req, &device[8], &alloc));

	// Eight endpoint-owning device classes are registered. Even an otherwise
	// free interface cannot exceed the target-sized class object table.
	req = {};
	req.InterfaceCount = 1U;
	CHECK(!UsbdEpAlloc(TEST_DEVNO, &req, &device[8], &alloc));
	return true;
}

static bool TestEndpointAllocatorBacktracking(void)
{
	UsbCfg_t cfg = {};
	cfg.Vid = 0x1209U;
	cfg.Pid = 1U;
	CHECK(UsbInit(&cfg));
	TestUsbDeviceClass reserved, device;
	CHECK(UsbClassRegister(TEST_DEVNO, &reserved, 0U, 1U, 1U << 1, 1U << 2));
	UsbdEpAllocReq_t req = {};
	req.InterfaceCount = 1U;
	req.InCount = 1U;
	req.BidirectionalCount = 1U;
	req.OutCount = 1U;
	req.FixedInMask = 1U << 8;
	req.FixedOutMask = 1U << 8;
	UsbdEpAllocRes_t alloc = {};
	CHECK(UsbdEpAlloc(TEST_DEVNO, &req, &device, &alloc));
	CHECK(alloc.FirstInterface == 1U);
	CHECK(alloc.In[0] == 2U);
	CHECK(alloc.Bidirectional[0] == 3U);
	CHECK(alloc.Out[0] == 1U);
	CHECK(device.EpInMask() == ((1U << 2) | (1U << 3) | (1U << 8)));
	CHECK(device.EpOutMask() == ((1U << 1) | (1U << 3) | (1U << 8)));
	return true;
}

static bool TestCommonClassBase(void)
{
	TestUsbDeviceClass device;
	EmptyUsbDeviceClass emptyDevice;
	TestUsbHostClass host;
	UsbClass *classes[] = { &device, &host };

	for (UsbClass *pClass : classes)
	{
		pClass->Reset();
		pClass->Process();
	}
	device.Detach();

	CHECK(device.ResetCnt == 1);
	CHECK(device.DetachCnt == 1);
	CHECK(device.ProcessCnt == 1);
	CHECK(host.ResetCnt == 1);
	CHECK(host.ProcessCnt == 1);

	UsbDeviceClass *pDevice = &device;
	UsbSetupData_t setup = {};
	uint8_t *pData = nullptr;
	uint16_t length = 0;
	CHECK(pDevice->Control(&setup, USB_CTRL_SETUP, &pData, &length));
	CHECK(device.LastStage == USB_CTRL_SETUP);
	CHECK(pDevice->SelectConfig(2));
	CHECK(device.ConfigurationValue == 2);
	CHECK(pDevice->SelectInterface(3, 4));
	CHECK(device.Interface == 3 && device.Option == 4);
	pDevice = &emptyDevice;
	CHECK(!pDevice->Control(&setup, USB_CTRL_SETUP, &pData, &length));
	CHECK(pDevice->SelectConfig(1));
	CHECK(!pDevice->SelectInterface(0, 1));
	return true;
}

static bool TestClassObjectRegistry(void)
{
	static TestUsbDeviceClass device;
	device.ResetCnt = 0;
	device.DetachCnt = 0;
	device.ProcessCnt = 0;
	device.ControlCnt = 0;
	device.ConfigCnt = 0;
	device.ConfigurationValue = 0;
	device.RejectConfig = false;

	CHECK(Fixture(false, &device));
	CHECK(SetAddress(5) && SetConfig(1));
	CHECK(device.ConfigCnt == 1 && device.ConfigurationValue == 1);
	Setup(STD_IF_OUT, USB_REQ_SET_INTERFACE, 1, 0, 0);
	CHECK(device.Interface == 0 && device.Option == 1);
	Complete(EP0_IN, 0);
	Setup(CLASS_IF_OUT, CLASS_NO_DATA, 0, 0, 0);
	CHECK(device.ControlCnt == 1 && device.LastStage == USB_CTRL_SETUP);
	Complete(EP0_IN, 0);
	CHECK(device.ControlCnt == 2 && device.LastStage == USB_CTRL_COMPLETE);
	Setup(CLASS_IF_OUT, CLASS_OUT_DATA, 0, 0, 4);
	CHECK(device.ControlCnt == 3 && device.LastStage == USB_CTRL_SETUP);
	CHECK(LastXfer()->EpAddr == EP0_OUT && LastXfer()->Length == 4);
	Complete(EP0_OUT, 4);
	CHECK(device.ControlCnt == 4 && device.LastStage == USB_CTRL_DATA);
	Complete(EP0_IN, 0);
	CHECK(device.ControlCnt == 5 && device.LastStage == USB_CTRL_COMPLETE);
	Setup(CLASS_IF_OUT, CLASS_NO_DATA, 0, 0, 0);
	Setup(STD_DEV_IN, USB_REQ_GET_DESCRIPTOR,
		  (uint16_t)(USB_DESCTYPE_DEVICE << 8), 0, 8);
	CHECK(device.ControlCnt == 7 && device.LastStage == USB_CTRL_ABORT);
	Complete(EP0_IN, 8);
	Complete(EP0_OUT, 0);
	UsbProcess(TEST_DEVNO);
	CHECK(device.ProcessCnt == 1);
	s_VbusDetected = false;
	UsbProcess(TEST_DEVNO);
	CHECK(device.DetachCnt == 1);
	UsbProcess(TEST_DEVNO);
	CHECK(device.DetachCnt == 1);
	s_VbusDetected = true;
	UsbProcess(TEST_DEVNO);
	CHECK(device.DetachCnt == 1);
	CHECK(s_Class.ProcessCnt == 0);
	CHECK(!UsbClassRegister(TEST_DEVNO, &device, 0, 0, 0, 0));
	CHECK(SetConfig(0));
	CHECK(device.ConfigCnt == 2 && device.ConfigurationValue == 0);

	Event(USB_CTRLR_EVT_RESET);
	CHECK(device.ResetCnt == 1);
	CHECK(s_Class.StageCnt == 0 && s_Class.ConfigCnt == 0 &&
		s_Class.SetIfCnt == 0 && s_Class.ResetCnt == 0 &&
		s_Class.ProcessCnt == 0);
	return true;
}

static bool TestClassObjectConfigRollback(void)
{
	TestUsbDeviceClass device;
	device.RejectConfig = true;

	CHECK(Fixture(true, &device));
	CHECK(SetAddress(5));
	const int stalls = s_Ctrlr.StallCnt;
	Setup(STD_DEV_OUT, USB_REQ_SET_CONFIGURATION, 1, 0, 0);
	CHECK(s_Ctrlr.StallCnt == stalls + 1);
	CHECK(UsbGetConfiguration(TEST_DEVNO) == 0);
	CHECK(s_Class.ConfigCnt == 0);
	CHECK(device.ConfigCnt == 2 && device.ConfigurationValue == 0);
	return true;
}

static bool TestIsoSofScheduling(void)
{
	memset(&s_Ctrlr, 0, sizeof(s_Ctrlr));
	memset(&s_Class, 0, sizeof(s_Class));
	memset(&s_Desc, 0, sizeof(s_Desc));
	s_VbusDetected = true;

	UsbCfg_t cfg = {};
	cfg.DevNo = TEST_DEVNO;
	cfg.Vid = 0x1209;
	cfg.Pid = 0x0001;
	CHECK(UsbInit(&cfg));

	// The class also owns the ISO capable pair 9, which no alternate setting
	// declares as ISO: SOF goes to the endpoints in use only.
	s_FixtureClass.vWithSetInterface = true;
	CHECK(UsbClassRegister(TEST_DEVNO, &s_FixtureClass, 0, 1,
		(uint16_t)((1U << 8) | (1U << 9)), (uint16_t)((1U << 8) | (1U << 9))));
	CHECK(UsbDescRegister(TEST_DEVNO, &s_FixtureClass,
		s_IsoConfigDesc, sizeof(s_IsoConfigDesc), nullptr));
	CHECK(UsbEnable(TEST_DEVNO));
	// SET_CONFIGURATION is refused in the Default state (USB 2.0 9.4.7).
	CHECK(SetAddress(5));
	CHECK(SetConfig(1));
	CHECK(!s_Ctrlr.SofEnabled);

	Setup(STD_IF_OUT, USB_REQ_SET_INTERFACE, 1, 0, 0);
	CHECK(s_Ctrlr.SofEnabled);
	Complete(EP0_IN, 0);

	Sof(10U);
	CHECK(s_Ctrlr.IsoServiceCnt == 1 && s_Ctrlr.LastIsoServiceValue == 10U);
	Sof(11U);
	CHECK(s_Ctrlr.IsoServiceCnt == 2 && s_Ctrlr.LastIsoServiceValue == 11U);
	CHECK(s_Ctrlr.SofEpCnt == 2);

	Event(USB_CTRLR_EVT_SUSPEND);
	CHECK(!s_Ctrlr.SofEnabled);
	Sof(12U);
	CHECK(s_Ctrlr.IsoServiceCnt == 2);
	Event(USB_CTRLR_EVT_RESUME);
	CHECK(s_Ctrlr.SofEnabled);
	Sof(13U);
	CHECK(s_Ctrlr.IsoServiceCnt == 3 && s_Ctrlr.LastIsoServiceValue == 13U);

	Setup(STD_IF_OUT, USB_REQ_SET_INTERFACE, 0, 0, 0);
	CHECK(!s_Ctrlr.SofEnabled);
	Complete(EP0_IN, 0);
	// A SOF already raised when alternate 0 was selected reaches no endpoint
	Sof(14U);
	CHECK(s_Ctrlr.IsoServiceCnt == 3 && s_Ctrlr.SofEpCnt == 3);
	return true;
}

static bool TestResetSuspendAndDispatch(void)
{
	CHECK(Fixture());
	ClearCtrlrLog();
	CHECK(SetAddress(4) && SetConfig(1));
	Setup(STD_DEV_OUT, USB_REQ_SET_FEATURE,
		  USB_FEATSEL_DEVICE_REMOTE_WAKEUP, 0, 0);
	CHECK(UsbRemoteWakeupEnabled(TEST_DEVNO));
	Complete(EP0_IN, 0);

	Event(USB_CTRLR_EVT_SUSPEND);
	CHECK(UsbSuspended(TEST_DEVNO) && UsbRemoteWakeup(TEST_DEVNO));
	CHECK(s_Ctrlr.RemoteWakeCnt == 1);
	Event(USB_CTRLR_EVT_RESUME);
	CHECK(!UsbSuspended(TEST_DEVNO) && !UsbRemoteWakeup(TEST_DEVNO));

	// Non-control endpoint events are delivered by UsbCtrlrEpHandler_t,
	// not through the global controller event handler. A stray global data
	// completion therefore has no class-level dispatch path.
	Complete(EP1_IN, 37);
	CHECK(s_Class.ResetCnt == 0);
	UsbProcess(TEST_DEVNO);
	CHECK(s_Class.ProcessCnt == 1);

	Event(USB_CTRLR_EVT_RESET);
	CHECK(UsbGetAddress(TEST_DEVNO) == 0 && UsbGetConfiguration(TEST_DEVNO) == 0);
	CHECK(!UsbRemoteWakeupEnabled(TEST_DEVNO) && UsbGetAlternate(TEST_DEVNO, 0) == 0);
	CHECK(s_Class.ResetCnt == 1);
	return true;
}

//
// Fake controller. Every port entry point takes the controller number.
//
extern "C" bool UsbCtrlrInit(int DevNo, const UsbCtrlrCfg_t *pCfg)
{
	return DevNo == TEST_DEVNO && pCfg != nullptr;
}
extern "C" bool UsbCtrlrStart(int) { return true; }
extern "C" void UsbCtrlrStop(int) {}
extern "C" void UsbCtrlrProcess(int) {}
extern "C" bool UsbCtrlrVbusDetected(int) { return s_VbusDetected; }
extern "C" bool UsbCtrlrHighSpeed(int) { return false; }
extern "C" void UsbCtrlrIntEnable(int) { s_Ctrlr.IntEnableCnt++; }
extern "C" void UsbCtrlrIntDisable(int) { s_Ctrlr.IntDisableCnt++; }
extern "C" void UsbCtrlrConnect(int) { s_Ctrlr.ConnectCnt++; }
extern "C" void UsbCtrlrDisconnect(int) { s_Ctrlr.DisconnectCnt++; }
extern "C" void UsbCtrlrRemoteWakeup(int) { s_Ctrlr.RemoteWakeCnt++; }
extern "C" void UsbCtrlrSofEnable(int, bool Enable)
{
	s_Ctrlr.SofEnableCnt++;
	s_Ctrlr.SofEnabled = Enable;
}
extern "C" void UsbCtrlrSetAddress(int, uint8_t Address)
{
	s_Ctrlr.SetAddressCnt++;
	s_Ctrlr.LastAddress = Address;
}
extern "C" bool UsbCtrlrEpOpen(int, const UsbEndPointDesc_t *) { return true; }
extern "C" void UsbCtrlrEpClose(int, uint8_t, bool) {}
extern "C" void UsbCtrlrEpCloseAll(int) { s_Ctrlr.CloseAllCnt++; }
extern "C" void UsbCtrlrEpBind(int, uint8_t, bool, bool,
									 UsbCtrlrEpHandler_t, void *)
{
	return;
}

extern "C" bool UsbCtrlrEpReceive(int, uint8_t, uint8_t *, uint16_t)
{ return false; }
extern "C" void UsbCtrlrEpProcessEvent(int, uint8_t EpNo, bool bIn,
	UsbCtrlrEvtType_t Event, uint16_t Value)
{
	if (Event == USB_CTRLR_EVT_SOF)
	{
		s_Ctrlr.SofEpCnt++;
	}
	if (EpNo == 8U && bIn && Event == USB_CTRLR_EVT_SOF)
	{
		s_Ctrlr.IsoServiceCnt++;
		s_Ctrlr.LastIsoServiceValue = Value;
	}
}
extern "C" bool UsbCtrlrEpSend(int, uint8_t, uint8_t *, uint16_t) { return true; }
extern "C" bool UsbCtrlrIsoSend(int, uint8_t, uint8_t *, uint16_t)
{
	return true;
}
static bool RecordEp0(uint8_t EpAddr, uint8_t *pBuffer, uint16_t Length)
{
	if (s_Ctrlr.XferCnt >= XFER_LOG_CNT)
	{
		return false;
	}
	XferLog_t *p = &s_Ctrlr.Xfer[s_Ctrlr.XferCnt++];
	memset(p, 0, sizeof(*p));
	p->EpAddr = EpAddr;
	p->pBuffer = pBuffer;
	p->Length = Length;
	if (pBuffer != nullptr && Length != 0)
	{
		uint16_t n = Length < sizeof(p->Data) ? Length : sizeof(p->Data);
		memcpy(p->Data, pBuffer, n);
	}
	return true;
}
extern "C" int UsbCtrlrEp0Send(int, uint8_t *pBuffer, int Length)
{
	const int copied = Length < s_Ep0Limit ? Length : s_Ep0Limit;
	return RecordEp0(EP0_IN, pBuffer, copied) ? copied : -1;
}
extern "C" bool UsbCtrlrEp0Status(int, uint8_t EpAddr)
{
	return RecordEp0(EpAddr, nullptr, 0);
}
extern "C" void UsbCtrlrEpStall(int, uint8_t EpNo, bool bIn)
{
	s_Ctrlr.StallCnt++;
	s_Ctrlr.LastStallEp = (uint8_t)(EpNo |
		(bIn ? USB_ENDPADDR_DIR_IN : 0U));
}
extern "C" void UsbCtrlrEpClearStall(int, uint8_t EpNo, bool bIn)
{
	s_Ctrlr.ClearStallCnt++;
	s_Ctrlr.LastClearStallEp = (uint8_t)(EpNo |
		(bIn ? USB_ENDPADDR_DIR_IN : 0U));
}
extern "C" size_t UsbCtrlrGetSerial(int, char *pBuff, size_t BuffLen)
{
	if (pBuff != nullptr && BuffLen != 0)
	{
		pBuff[0] = 0;
	}
	return 0;
}

typedef bool (*TestHandler_t)(void);
typedef struct { const char *pName; TestHandler_t Handler; } TestCase_t;

int main(void)
{
	static const TestCase_t tests[] = {
		{ "USB uses the application event queue, 16 events from the application", TestAppEvtQueue },
		{ "bus state changes queue one process event, SOF none", TestProcessEvent },
		{ "enable requires descriptor", TestEnableRequiresDescriptor },
		{ "descriptors", TestDescriptors },
		{ "string descriptor bounds", TestStringDescriptorBounds },
		{ "descriptor validation", TestDescriptorValidation },
		{ "control terminating ZLP", TestControlZlp },
		{ "control chunks and direct OUT data", TestControlChunks },
		{ "SET_ADDRESS", TestAddress },
		{ "configuration", TestConfiguration },
		{ "alternate interface and halt", TestInterfaceAndHalt },
		{ "standard request directions and recipients", TestStandardRequestTypes },
		{ "SET_INTERFACE requires handler", TestInterfaceRequiresHandler },
		{ "class control lifecycle", TestClassControl },
		{ "endpoint allocator exhaustion", TestEndpointAllocatorExhaustion },
		{ "endpoint allocator backtracking", TestEndpointAllocatorBacktracking },
		{ "common class base", TestCommonClassBase },
		{ "class object registry", TestClassObjectRegistry },
		{ "class object configuration rollback", TestClassObjectConfigRollback },
		{ "ISO SOF scheduling", TestIsoSofScheduling },
		{ "reset suspend and dispatch", TestResetSuspendAndDispatch },
	};

	for (unsigned i = 0; i < sizeof(tests) / sizeof(tests[0]); i++)
	{
		printf("RUN  %s\n", tests[i].pName);
		if (!tests[i].Handler())
		{
			printf("Result: FAIL (%u/%zu passed)\n", i,
				   sizeof(tests) / sizeof(tests[0]));
			return 1;
		}
		printf("PASS %s\n", tests[i].pName);
	}
	printf("Result: PASS (%zu/%zu)\n", sizeof(tests) / sizeof(tests[0]),
		   sizeof(tests) / sizeof(tests[0]));
	return 0;
}
