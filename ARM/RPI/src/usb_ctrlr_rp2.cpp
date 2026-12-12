// RP2040 and RP2350 USB device controller, single-buffered full-speed endpoints.
#include <string.h>
#include "rp2.h"
#include "hardware/regs/clocks.h"
#include "hardware/regs/intctrl.h"
#include "hardware/regs/pll.h"
#include "hardware/regs/sysinfo.h"
#include "hardware/regs/usb.h"
#include "hardware/regs/usb_device_dpram.h"
#include "coredev/interrupt.h"
#include "coredev/system_core_clock.h"
#include "usb/usb.h"

struct RpUsbEp {
	UsbCtrlrEpHandler_t Handler;
	void *Context;
	uint8_t *Rx;
	uint16_t Length;
	uint8_t Mps;
	bool Active;
	bool Data1;
	bool Halted;
};

static RpUsbEp s_Ep[32]; // Hardware buffer-status order: IN, OUT for each endpoint
static int s_Priority;
static bool s_Started;
static bool s_RemoteResume;
static int s_Address = -1;
static uint16_t s_ControlOut;
static uint8_t s_ControlData[64];
static const uint32_t s_Interrupts = USB_INTE_BUS_RESET_BITS | USB_INTE_SETUP_REQ_BITS |
	USB_INTE_BUFF_STATUS_BITS | USB_INTE_DEV_SUSPEND_BITS | USB_INTE_DEV_RESUME_FROM_HOST_BITS;
static const uint32_t s_Available = USB_DEVICE_DPRAM_EP0_IN_BUFFER_CONTROL_AVAILABLE_0_BITS;
static const uint32_t s_Stall = USB_DEVICE_DPRAM_EP0_IN_BUFFER_CONTROL_STALL_BITS;

static volatile uint32_t &Buf(unsigned idx)
{
	return RP_REG(USBCTRL_DPRAM_BASE, USB_DEVICE_DPRAM_EP0_IN_BUFFER_CONTROL_OFFSET + 4 * idx);
}

static volatile uint32_t &EpCtrl(unsigned idx)
{
	return RP_REG(USBCTRL_DPRAM_BASE, USB_DEVICE_DPRAM_EP1_IN_CONTROL_OFFSET + 4 * (idx - 2));
}

static unsigned DataOffset(unsigned idx)
{
	// EP0 uses its fixed buffer A in either direction. Data endpoints each have 64 bytes.
	return idx < 2 ? 0x100 : 0x180 + 64 * (idx - 2);
}

static void Arm(unsigned idx)
{
	RpUsbEp &ep = s_Ep[idx];
	uint32_t flags = ep.Length | USB_DEVICE_DPRAM_EP0_IN_BUFFER_CONTROL_LAST_0_BITS;

	if (!(idx & 1U))
	{
		flags |= USB_DEVICE_DPRAM_EP0_IN_BUFFER_CONTROL_FULL_0_BITS;
	}
	if (ep.Data1)
	{
		flags |= USB_DEVICE_DPRAM_EP0_IN_BUFFER_CONTROL_PID_0_BITS;
	}
	ep.Active = true;
	// Order the packet bytes before transferring ownership to the SIE.
#ifdef __riscv
	__asm volatile ("fence iorw, iorw" ::: "memory");
#else
	__asm volatile ("dmb" ::: "memory");
#endif
	Buf(idx) = flags;
	// DPRAM and SIE cross clock domains. Publish AVAIL at least two clk_usb
	// cycles after the other fields (48 MHz USB, up to 150 MHz system clock).
	__asm volatile ("nop\nnop\nnop\nnop\nnop\nnop\nnop\nnop" ::: "memory");
	Buf(idx) = flags | s_Available;
}

static void Revoke(unsigned idx)
{
	uint32_t bit = 1UL << idx;
	bool abort = s_Ep[idx].Active;
#ifdef RP2040
	// RP2040-E2: ABORT_DONE is unavailable on B0/B1.
	abort = abort && (RP_REG(SYSINFO_BASE, SYSINFO_CHIP_ID_OFFSET) >> SYSINFO_CHIP_ID_REVISION_LSB) >= 2;
#endif
	if (abort)
	{
		RP_SET(USBCTRL_REGS_BASE, USB_EP_ABORT_OFFSET) = bit;
		while (!(RP_REG(USBCTRL_REGS_BASE, USB_EP_ABORT_DONE_OFFSET) & bit))
		{
		}
	}
	Buf(idx) = 0;
	RP_CLR(USBCTRL_REGS_BASE, USB_BUFF_STATUS_OFFSET) = bit;
	if (abort)
	{
		RP_CLR(USBCTRL_REGS_BASE, USB_EP_ABORT_DONE_OFFSET) = bit;
		RP_CLR(USBCTRL_REGS_BASE, USB_EP_ABORT_OFFSET) = bit;
	}
}

static void ControlReset(bool data1)
{
	for (unsigned i = 0; i < 2; i++)
	{
		Revoke(i);
		s_Ep[i] = {};
		s_Ep[i].Mps = 64;
		s_Ep[i].Data1 = data1;
	}
	RP_REG(USBCTRL_REGS_BASE, USB_EP_STALL_ARM_OFFSET) = 0;
	s_Address = -1;
	s_ControlOut = 0;
}

static void Notify(unsigned idx, UsbCtrlrEvtType_t evt, unsigned length)
{
	RpUsbEp &ep = s_Ep[idx];

	if (ep.Handler)
	{
		ep.Handler(evt, length, ep.Context);
	}
}

static void BusEvent(UsbCtrlrEvtType_t type)
{
	UsbCtrlrEvt_t evt = {};

	evt.Type = type;
	UsbDevProcessEvent(0, &evt);
}

static void Complete(unsigned idx)
{
	RpUsbEp &ep = s_Ep[idx];
	unsigned length = Buf(idx) & USB_DEVICE_DPRAM_EP0_IN_BUFFER_CONTROL_LENGTH_0_BITS;
	bool out = idx & 1U;
	UsbCtrlrEvt_t evt = {};
	bool valid = length <= ep.Length;

	if (!ep.Active || ep.Halted)
	{
		return;
	}
	ep.Active = false;
	ep.Data1 = !ep.Data1;
	if (out && valid && length)
	{
		memcpy(ep.Rx, (const void *)(uintptr_t)(USBCTRL_DPRAM_BASE + DataOffset(idx)), length);
	}
	if (idx >= 2)
	{
		Notify(idx, valid ? USB_CTRLR_EVT_XFER_CMPL : USB_CTRLR_EVT_XFER_FAILED, valid ? length : 0);
		if (out && ep.Mps && !ep.Active && !ep.Halted)
		{
			Notify(idx, USB_CTRLR_EVT_DRDY, 0);
		}
		return;
	}
	if (!out && s_Address >= 0)
	{
		RP_REG(USBCTRL_REGS_BASE, USB_ADDR_ENDP_OFFSET) = s_Address;
		s_Address = -1;
	}
	if (out && s_ControlOut)
	{
		s_ControlOut = valid && length == 64 && s_ControlOut > length ? s_ControlOut - length : 0;
	}
	evt.Type = USB_CTRLR_EVT_XFER_CMPL;
	evt.Xfer.EpAddr = out ? 0 : USB_ENDPADDR_DIR_IN;
	evt.Xfer.Result = valid ? USB_CTRLR_XFER_SUCCESS : USB_CTRLR_XFER_FAILED;
	evt.Xfer.Length = valid ? length : 0;
	evt.Xfer.pBuffer = out ? s_ControlData : nullptr;
	UsbDevProcessEvent(0, &evt);
	if (out && s_ControlOut && !ep.Halted)
	{
		ep.Length = s_ControlOut < 64 ? s_ControlOut : 64;
		Arm(idx);
	}
}

extern "C" void RpUsbIrq(void)
{
	uint32_t status;
	uint32_t bits;
	unsigned idx;
	UsbCtrlrEvt_t evt = {};

	if (!s_Started)
	{
		return;
	}
	status = RP_REG(USBCTRL_REGS_BASE, USB_INTS_OFFSET);
	if (status & USB_INTS_BUS_RESET_BITS)
	{
		s_RemoteResume = false;
		RP_CLR(USBCTRL_REGS_BASE, USB_SIE_STATUS_OFFSET) = USB_SIE_STATUS_BUS_RESET_BITS;
		RP_REG(USBCTRL_REGS_BASE, USB_ADDR_ENDP_OFFSET) = 0;
		ControlReset(false);
		UsbCtrlrEpCloseAll(0);
		BusEvent(USB_CTRLR_EVT_RESET);
		return;
	}
	// Retire an ACKed status packet before a following SETUP supersedes EP0.
	bits = RP_REG(USBCTRL_REGS_BASE, USB_BUFF_STATUS_OFFSET);
	while (bits)
	{
		idx = __builtin_ctz(bits);
		bits &= bits - 1;
		if (RP_REG(USBCTRL_REGS_BASE, USB_BUFF_STATUS_OFFSET) & (1UL << idx))
		{
			RP_CLR(USBCTRL_REGS_BASE, USB_BUFF_STATUS_OFFSET) = 1UL << idx;
			Complete(idx);
		}
	}
	if (status & USB_INTS_SETUP_REQ_BITS)
	{
		ControlReset(true);
		memcpy(&evt.Setup, (const void *)USBCTRL_DPRAM_BASE, sizeof(evt.Setup));
		RP_CLR(USBCTRL_REGS_BASE, USB_SIE_STATUS_OFFSET) = USB_SIE_STATUS_SETUP_REC_BITS;
		evt.Type = USB_CTRLR_EVT_SETUP;
		UsbDevProcessEvent(0, &evt);
		if (!(evt.Setup.bmRequestType & USB_REQTYPE_DIRHOST) && evt.Setup.wLength && !s_Ep[1].Halted)
		{
			s_ControlOut = evt.Setup.wLength;
			s_Ep[1].Rx = s_ControlData;
			s_Ep[1].Length = s_ControlOut < 64 ? s_ControlOut : 64;
			Arm(1);
		}
	}
	if (status & USB_INTS_DEV_SUSPEND_BITS)
	{
		RP_CLR(USBCTRL_REGS_BASE, USB_SIE_STATUS_OFFSET) = USB_SIE_STATUS_SUSPENDED_BITS;
		BusEvent(USB_CTRLR_EVT_SUSPEND);
	}
	if (status & USB_INTS_DEV_RESUME_FROM_HOST_BITS)
	{
		RP_CLR(USBCTRL_REGS_BASE, USB_SIE_STATUS_OFFSET) = USB_SIE_STATUS_RESUME_BITS;
		s_RemoteResume = false;
		BusEvent(USB_CTRLR_EVT_RESUME);
	}
	if (status & USB_INTS_DEV_SOF_BITS)
	{
		evt.Type = USB_CTRLR_EVT_SOF;
		evt.FrameNo = RP_REG(USBCTRL_REGS_BASE, USB_SOF_RD_OFFSET) & USB_SOF_RD_COUNT_BITS;
		// After a device-initiated resume the first SOF confirms bus activity.
		if (s_RemoteResume)
		{
			s_RemoteResume = false;
			BusEvent(USB_CTRLR_EVT_RESUME);
		}
		UsbDevProcessEvent(0, &evt);
	}
}

bool UsbCtrlrInit(int dev, const UsbCtrlrCfg_t *cfg)
{
	if (dev || !cfg || s_Started || cfg->NbIOPins || cfg->bLowPowerSuspend)
	{
		return false;
	}
	s_Priority = cfg->IntPrio;
	memset(s_Ep, 0, sizeof(s_Ep));
	return true;
}

bool UsbCtrlrStart(int dev)
{
	if (dev || s_Started || !SystemHighFreqClockEnable())
	{
		return false;
	}
	// 12 MHz XOSC * 120 / 6 / 5 = 48 MHz, independent of clk_sys.
	RP_REG(CLOCKS_BASE, CLOCKS_CLK_USB_CTRL_OFFSET) = 0;
	RP_SET(RESETS_BASE, RESETS_RESET_OFFSET) = RESETS_RESET_PLL_USB_BITS | RESETS_RESET_USBCTRL_BITS;
	RpReleaseReset(RESETS_RESET_PLL_USB_BITS);
	RP_REG(PLL_USB_BASE, PLL_CS_OFFSET) = 1;
	RP_REG(PLL_USB_BASE, PLL_FBDIV_INT_OFFSET) = 120;
	RP_CLR(PLL_USB_BASE, PLL_PWR_OFFSET) = PLL_PWR_PD_BITS | PLL_PWR_VCOPD_BITS;
	while (!(RP_REG(PLL_USB_BASE, PLL_CS_OFFSET) & PLL_CS_LOCK_BITS))
	{
	}
	RP_REG(PLL_USB_BASE, PLL_PRIM_OFFSET) = (6U << PLL_PRIM_POSTDIV1_LSB) | (5U << PLL_PRIM_POSTDIV2_LSB);
	RP_CLR(PLL_USB_BASE, PLL_PWR_OFFSET) = PLL_PWR_POSTDIVPD_BITS;
	RP_REG(CLOCKS_BASE, CLOCKS_CLK_USB_DIV_OFFSET) = 1U << CLOCKS_CLK_USB_DIV_INT_LSB;
	RP_REG(CLOCKS_BASE, CLOCKS_CLK_USB_CTRL_OFFSET) = CLOCKS_CLK_USB_CTRL_ENABLE_BITS;
	RpReleaseReset(RESETS_RESET_USBCTRL_BITS);
	for (unsigned off = 0; off < 0x100; off += 4)
	{
		RP_REG(USBCTRL_DPRAM_BASE, off) = 0;
	}
	RP_REG(USBCTRL_REGS_BASE, USB_USB_MUXING_OFFSET) = USB_USB_MUXING_TO_PHY_BITS | USB_USB_MUXING_SOFTCON_BITS;
	RP_REG(USBCTRL_REGS_BASE, USB_USB_PWR_OFFSET) = USB_USB_PWR_VBUS_DETECT_BITS | USB_USB_PWR_VBUS_DETECT_OVERRIDE_EN_BITS;
	RP_REG(USBCTRL_REGS_BASE, USB_MAIN_CTRL_OFFSET) = USB_MAIN_CTRL_CONTROLLER_EN_BITS;
	RP_REG(USBCTRL_REGS_BASE, USB_SIE_CTRL_OFFSET) = USB_SIE_CTRL_EP0_INT_1BUF_BITS;
	ControlReset(false);
	s_Started = true;
	return true;
}

void UsbCtrlrStop(int dev)
{
	if (dev || !s_Started)
	{
		return;
	}
	UsbCtrlrIntDisable(dev);
	UsbCtrlrDisconnect(dev);
	RP_SET(RESETS_BASE, RESETS_RESET_OFFSET) = RESETS_RESET_USBCTRL_BITS;
	RP_REG(CLOCKS_BASE, CLOCKS_CLK_USB_CTRL_OFFSET) = 0;
	RP_SET(RESETS_BASE, RESETS_RESET_OFFSET) = RESETS_RESET_PLL_USB_BITS;
	s_RemoteResume = false;
	s_Ep[0].Active = false;
	s_Ep[1].Active = false;
	s_Started = false;
	SystemHighFreqClockDisable();
}

void UsbCtrlrIntEnable(int dev)
{
	if (!dev && s_Started)
	{
		RpEnableIrq(USBCTRL_IRQ, s_Priority);
		RP_REG(USBCTRL_REGS_BASE, USB_INTE_OFFSET) = s_Interrupts;
	}
}

void UsbCtrlrIntDisable(int dev)
{
	if (!dev && s_Started)
	{
		RP_REG(USBCTRL_REGS_BASE, USB_INTE_OFFSET) = 0;
	}
}

void UsbCtrlrConnect(int dev)
{
	if (!dev && s_Started)
	{
		RP_SET(USBCTRL_REGS_BASE, USB_SIE_CTRL_OFFSET) = USB_SIE_CTRL_PULLUP_EN_BITS;
	}
}

void UsbCtrlrDisconnect(int dev)
{
	if (!dev && s_Started)
	{
		RP_CLR(USBCTRL_REGS_BASE, USB_SIE_CTRL_OFFSET) = USB_SIE_CTRL_PULLUP_EN_BITS;
	}
}

// On a bus-powered Pico the cable powers the MCU.
bool UsbCtrlrVbusDetected(int dev) { return dev == 0; }
bool UsbCtrlrHighSpeed(int) { return false; }
void UsbCtrlrProcess(int) {}

void UsbCtrlrRemoteWakeup(int dev)
{
	if (!dev && s_Started)
	{
		uint32_t state = DisableInterrupt();

		(void)RP_REG(USBCTRL_REGS_BASE, USB_SOF_RD_OFFSET);
		s_RemoteResume = true;
		RP_SET(USBCTRL_REGS_BASE, USB_SIE_CTRL_OFFSET) = USB_SIE_CTRL_RESUME_BITS;
		RP_SET(USBCTRL_REGS_BASE, USB_INTE_OFFSET) = USB_INTE_DEV_SOF_BITS;
		EnableInterrupt(state);
	}
}

void UsbCtrlrSofEnable(int dev, bool enable)
{
	if (!dev && s_Started)
	{
		if (enable || s_RemoteResume)
		{
			RP_SET(USBCTRL_REGS_BASE, USB_INTE_OFFSET) = USB_INTE_DEV_SOF_BITS;
		}
		else
		{
			RP_CLR(USBCTRL_REGS_BASE, USB_INTE_OFFSET) = USB_INTE_DEV_SOF_BITS;
		}
	}
}

void UsbCtrlrSetAddress(int dev, uint8_t address)
{
	if (!dev && address < 128)
	{
		s_Address = address;
	}
}

void UsbCtrlrEpBind(int dev, uint8_t num, bool in, bool, UsbCtrlrEpHandler_t handler, void *ctx)
{
	uint32_t state;
	unsigned idx = 2U * num + !in;

	if (!dev && num && idx < 32)
	{
		state = DisableInterrupt();
		s_Ep[idx].Handler = handler;
		s_Ep[idx].Context = ctx;
		EnableInterrupt(state);
	}
}

bool UsbCtrlrEpOpenData(int dev, uint8_t num, bool in, uint8_t type, uint16_t mps)
{
	unsigned idx = 2U * num + !in;
	uint32_t state;

	if (dev || !s_Started || !num || idx >= 32 || !mps || mps > 64 || (type != BULK && type != INT))
	{
		return false;
	}
	state = DisableInterrupt();
	UsbCtrlrEpClose(dev, num, in);
	s_Ep[idx].Mps = mps;
	s_Ep[idx].Data1 = false;
	s_Ep[idx].Halted = false;
	EpCtrl(idx) = USB_DEVICE_DPRAM_EP1_IN_CONTROL_ENABLE_BITS |
		USB_DEVICE_DPRAM_EP1_IN_CONTROL_INTERRUPT_PER_BUFF_BITS |
		((uint32_t)type << USB_DEVICE_DPRAM_EP1_IN_CONTROL_ENDPOINT_TYPE_LSB) | DataOffset(idx);
	if (!in)
	{
		Notify(idx, USB_CTRLR_EVT_DRDY, 0);
	}
	EnableInterrupt(state);
	return true;
}

bool UsbCtrlrEpOpen(int dev, const UsbEndPointDesc_t *desc)
{
	return desc && !(desc->bEndpointAddress & 0x70U) && UsbCtrlrEpOpenData(dev,
		USB_ENDPADDR_NUM(desc->bEndpointAddress), USB_ENDPADDR_IS_IN(desc->bEndpointAddress),
		desc->bmAttributes & 3U, desc->wMaxPacketSize);
}

void UsbCtrlrEpClose(int dev, uint8_t num, bool in)
{
	unsigned idx = 2U * num + !in;
	uint32_t state;
	bool active;

	if (dev || !num || idx >= 32 || !s_Ep[idx].Mps || !s_Started)
	{
		return;
	}
	state = DisableInterrupt();
	active = s_Ep[idx].Active;
	Revoke(idx);
	EpCtrl(idx) = 0;
	s_Ep[idx].Mps = 0;
	s_Ep[idx].Active = false;
	if (active)
	{
		Notify(idx, USB_CTRLR_EVT_CANCEL, 0);
	}
	EnableInterrupt(state);
}

void UsbCtrlrEpCloseAll(int dev)
{
	for (unsigned num = 1; num < 16; num++)
	{
		UsbCtrlrEpClose(dev, num, true);
		UsbCtrlrEpClose(dev, num, false);
	}
}

void UsbCtrlrEpProcessEvent(int dev, uint8_t num, bool in, UsbCtrlrEvtType_t evt, uint16_t length)
{
	unsigned idx = 2U * num + !in;

	if (!dev && num && idx < 32 && s_Ep[idx].Mps)
	{
		Notify(idx, evt, length);
	}
}

static bool Submit(unsigned idx, uint8_t *data, uint16_t len)
{
	RpUsbEp &ep = s_Ep[idx];
	uint32_t state = DisableInterrupt();
	bool ok = s_Started && ep.Mps && !ep.Active && !ep.Halted && len <= ep.Mps && (!len || data);

	if (ok)
	{
		ep.Length = len;
		if (idx & 1U)
		{
			ep.Rx = data;
		}
		else if (len)
		{
			memcpy((void *)(uintptr_t)(USBCTRL_DPRAM_BASE + DataOffset(idx)), data, len);
		}
		Arm(idx);
	}
	EnableInterrupt(state);
	return ok;
}

bool UsbCtrlrEpReceive(int dev, uint8_t num, uint8_t *data, uint16_t capacity)
{
	unsigned idx = 2U * num + 1;

	return !dev && num && idx < 32 && capacity >= s_Ep[idx].Mps && Submit(idx, data, s_Ep[idx].Mps);
}

bool UsbCtrlrEpSend(int dev, uint8_t num, uint8_t *data, uint16_t length)
{
	return !dev && num && num < 16 && Submit(2U * num, data, length);
}

int UsbCtrlrEp0Send(int dev, uint8_t *data, int length)
{
	int n = length < 64 ? length : 64;

	return !dev && n >= 0 && Submit(0, data, n) ? n : -1;
}

bool UsbCtrlrEp0Status(int dev, uint8_t addr)
{
	return !dev && (addr == USB_ENDPADDR_DIR_IN ? Submit(0, nullptr, 0) :
		addr == 0 && Submit(1, s_ControlData, 0));
}

void UsbCtrlrEpStall(int dev, uint8_t num, bool in)
{
	unsigned idx = 2U * num + !in;
	uint32_t state;

	if (dev || idx >= 32 || !s_Started)
	{
		return;
	}
	state = DisableInterrupt();
	if (!num)
	{
		ControlReset(true);
		RP_REG(USBCTRL_REGS_BASE, USB_EP_STALL_ARM_OFFSET) = USB_EP_STALL_ARM_EP0_IN_BITS | USB_EP_STALL_ARM_EP0_OUT_BITS;
		s_Ep[0].Halted = true;
		Buf(0) = s_Stall;
		idx = 1;
	}
	else
	{
		Revoke(idx);
	}
	s_Ep[idx].Halted = true;
	Buf(idx) = s_Stall;
	EnableInterrupt(state);
}

void UsbCtrlrEpClearStall(int dev, uint8_t num, bool in)
{
	unsigned idx = 2U * num + !in;
	uint32_t state;

	if (dev || !num || idx >= 32 || !s_Started)
	{
		return;
	}
	state = DisableInterrupt();
	Revoke(idx);
	s_Ep[idx].Halted = false;
	s_Ep[idx].Data1 = false;
	if (s_Ep[idx].Active)
	{
		Arm(idx);
	}
	EnableInterrupt(state);
}

size_t UsbCtrlrGetSerial(int dev, char *dst, size_t size)
{
	if (dev || !dst || !size)
	{
		return 0;
	}
#ifdef RP2350
	if (size >= 17)
	{
		const volatile uint16_t *id = (const volatile uint16_t *)OTP_DATA_BASE;
		static const char hex[] = "0123456789ABCDEF";
		uint16_t word;

		for (unsigned i = 0; i < 4; i++)
		{
			word = id[3 - i];
			for (unsigned j = 0; j < 4; j++)
			{
				*dst++ = hex[(word >> (12 - 4 * j)) & 15];
			}
		}
		*dst = 0;
		return 16;
	}
#endif
	*dst = 0;
	return 0;
}
