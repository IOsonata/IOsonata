// TimerTest USB CDC console. The terminal's DTR starts the test.
#ifdef TIMER_TEST_USB_CDC
#include "app_evt_handler.h"
#include "coredev/interrupt.h"
#include "syslog.h"
#include "usb/usbd_cdc.h"

static UsbdCdc s_Cdc;
alignas(4) static uint8_t s_Rx[USB_INTRF_RXMEM_SIZE(2, USB_CTRLR_PKT_LEN_MAX(0, BULK))];
alignas(4) static uint8_t s_Tx[CFIFO_MEMSIZE(1024)];
alignas(4) static uint8_t s_Log[SYSLOG_MEMSIZE(16, 128)];
alignas(4) static uint8_t s_Events[APPEVT_HANDLER_QUE_MEMSIZE(16)];

static const UsbdCdcCfg_t s_CdcCfg = {
	.DevNo = 0,
	.bBlocking = true,
	.RxFifoMemSize = sizeof(s_Rx),
	.pRxFifoMem = s_Rx,
	.TxFifoMemSize = sizeof(s_Tx),
	.pTxFifoMem = s_Tx,
};

static const UsbCfg_t s_UsbCfg = {
	.DevNo = 0,
	.Mode = USB_MODE_DEVICE,
	.Vid = 0x1209,
	.Pid = 0x0001,
	.DevVer = 0x0100,
	.pManufacturer = "I-SYST",
	.pProduct = "IOsonata TimerTest",
	.pFuncName = "SysLog",
	.IntPrio = IRQ_PRIO_LOW,
	.DeviceClass = USB_DEVCLASS_MISC,
	.DeviceSubClass = 2,
	.DeviceProtocol = 1,
	.MaxPower = 100,
};

static const SysLogCfg_t s_LogCfg = {
	.pMem = s_Log,
	.MemSize = sizeof(s_Log),
	.RecordLen = 128,
	.bBlocking = true,
};

void TimerTestUsbProcess(void)
{
	UsbCheckStatus();
	AppEvtHandlerExec();
	SysLogFlush(SysLogGet());
}

bool TimerTestUsbInit(void)
{
	if (!AppEvtHandlerInit(s_Events, sizeof(s_Events)) ||
		!UsbInit(&s_UsbCfg) || !s_Cdc.Init(s_CdcCfg) ||
		!SysLogInitNoTimer(SysLogGet(), &s_LogCfg, s_Cdc, 0, 0) || !UsbEnable(0))
	{
		return false;
	}
	while (!s_Cdc.IsPortOpen())
	{
		TimerTestUsbProcess();
	}
	return true;
}
#endif
