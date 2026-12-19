// MIT License. Copyright (c) 2026, I-SYST inc. See LICENSE.
// Included by check_radio_progress.py around unmodified production functions.
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include "nrf_radio_trace.h"

using IRQn_Type = int;
static constexpr int SWI00_IRQn = 10;
static constexpr int MPSL_LOW_PRIO_IRQn = 10;
#define MPSL_LOW_PRIO_IRQHandler SWI5_EGU5_IRQHandler
#define __NVIC_PRIO_BITS 3
#define DEBUG_PRINTF(...) ((void)0)
#define HCI_MSG_BUFFER_MAX_SIZE 260
#define SDC_HCI_MSG_TYPE_NONE 0
#define SDC_HCI_MSG_TYPE_EVT 1
#define BT_HCI_ERR_COMMAND_DISALLOWED 12

struct BtHciCtlrDev_t {
	void (*RxHandler)(BtHciCtlrDev_t *, bool, uint8_t *);
	void (*OnWake)(void);
};
struct BtHciDevice_t {};
static BtHciCtlrDev_t *s_pBtHciCtlrSdc;
static volatile nRFRadioTrace_t *s_pRadioTrace;
static volatile uint32_t s_MpslLowIrqCount;
static volatile uint32_t s_MpslRadioIrqCount;
static volatile uint32_t s_MpslClockIrqCount;
static volatile uint32_t s_MpslRtcIrqCount;
static volatile uint32_t s_MpslTimerIrqCount;
static nRFRadioTrace_t trace;
static unsigned primask;
static unsigned basepri;
static unsigned exception;
static unsigned lowPriority = 4;
static unsigned vendorCalls[5];
static unsigned received;
static unsigned gets;
static unsigned commands;
static unsigned maskWrites;
static unsigned calibrationCalls;
static bool probe;
static bool nested;
static bool driveSdc;

static uint32_t __get_PRIMASK() { return primask; }
static uint32_t __get_BASEPRI() { return basepri; }
static uint32_t __get_IPSR() { return exception; }
static uint32_t NVIC_GetPriority(IRQn_Type irq) { return irq == 10 ? lowPriority : 0; }
static void __set_BASEPRI_MAX(uint32_t v)
{
	maskWrites++;
	if (basepri == 0 || (v != 0 && v < basepri))
	{
		basepri = v;
	}
}
static void __set_BASEPRI(uint32_t v)
{
	maskWrites++;
	basepri = v;
}
static void __DSB() {}
static void __ISB() {}
#ifdef NRF52_SERIES
static void MpslLfCalibrationIrq() { calibrationCalls++; }
#endif
static void mpsl_low_priority_process();
static void MPSL_IRQ_RADIO_Handler();
static void MPSL_IRQ_CLOCK_Handler();
static void MPSL_IRQ_RTC0_Handler();
static void MPSL_IRQ_TIMER0_Handler();
static int32_t sdc_hci_get(uint8_t *, uint8_t *);
static uint8_t BtHciSdcCommand(BtHciDevice_t *, uint16_t, const void *, uint8_t, void *, uint8_t);

// PRODUCTION_FUNCTIONS

#ifdef NRF54L_SERIES
#define LOW_IRQ SWI00_IRQHandler
#define RADIO_IRQ RADIO_0_IRQHandler
#define CLOCK_IRQ CLOCK_POWER_IRQHandler
#define RTC_IRQ GRTC_3_IRQHandler
#define TIMER_IRQ TIMER10_IRQHandler
#else
#define LOW_IRQ SWI5_EGU5_IRQHandler
#define RADIO_IRQ RADIO_IRQHandler
#define CLOCK_IRQ nRFClockIrqHandler
#define RTC_IRQ RTC0_IRQHandler
#define TIMER_IRQ TIMER0_IRQHandler
#endif

static void mpsl_low_priority_process()
{
	vendorCalls[0]++;
	if (probe) assert(uint32_t(trace.LowEnter - trace.LowExit) == 1);
	if (nested)
	{
		RADIO_IRQ();
		assert(uint32_t(trace.LowEnter - trace.LowExit) == 1);
		assert(trace.RadioEnter == trace.RadioExit);
	}
	if (driveSdc) BtStackSdcCB();
}
static void MPSL_IRQ_RADIO_Handler()
{
	vendorCalls[1]++;
	if (probe) assert(uint32_t(trace.RadioEnter - trace.RadioExit) == 1);
}
static void MPSL_IRQ_CLOCK_Handler()
{
	vendorCalls[2]++;
	if (probe) assert(uint32_t(trace.ClockEnter - trace.ClockExit) == 1);
}
static void MPSL_IRQ_RTC0_Handler()
{
	vendorCalls[3]++;
	if (probe) assert(uint32_t(trace.RtcEnter - trace.RtcExit) == 1);
}
static void MPSL_IRQ_TIMER0_Handler()
{
	vendorCalls[4]++;
	if (probe) assert(uint32_t(trace.TimerEnter - trace.TimerExit) == 1);
}
static int32_t sdc_hci_get(uint8_t *buf, uint8_t *type)
{
	gets++;
	assert(basepri == 128 || basepri == 64);
	if (probe)
	{
		assert(trace.SdcProcessStage == NRF_RADIO_TRACE_SDC_GET);
		assert(trace.SdcGetResult == INT32_MIN);
	}
	if (received == 2) return -11;
	*type = received == 0 ? SDC_HCI_MSG_TYPE_EVT : 2;
	buf[0] = 0x3e;
	return 0;
}
static uint8_t BtHciSdcCommand(BtHciDevice_t *, uint16_t opcode,
	const void *, uint8_t, void *, uint8_t)
{
	commands++;
	assert(basepri == 128 || basepri == 64);
	if (probe)
	{
		assert(trace.SdcCommandActive == 1);
		assert(trace.SdcCommandOpcode == opcode);
		assert(trace.SdcCommandResult == INT32_MIN);
	}
	RADIO_IRQ();
	return 0x12;
}
static void receive(BtHciCtlrDev_t *, bool event, uint8_t *buf)
{
	assert(buf[0] == 0x3e);
	assert(event == (received == 0));
	if (probe)
	{
		assert(trace.SdcProcessStage == NRF_RADIO_TRACE_SDC_DISPATCH);
		assert(trace.SdcEvent == (event ? 0x3eU : 0U));
		assert(trace.SdcMessages == received + 1);
	}
	received++;
	assert(BtHciCtlrCommand(nullptr, 0x2039, nullptr, 0, nullptr, 0) == 0x12);
	if (probe) assert(trace.SdcProcessStage == NRF_RADIO_TRACE_SDC_DISPATCH);
}
static void wake()
{
	if (probe)
	{
		assert(trace.SdcCallbackActive == 1);
		assert(trace.SdcProcessStage == NRF_RADIO_TRACE_SDC_IDLE);
	}
}

int main()
{
	BtHciCtlrDev_t dev = {receive, wake};
	nRFRadioTrace_t zero = {};
	const bool traceCases[] = {false, true};
	const unsigned masks[] = {0U, 64U};
	bool enabled;
	unsigned initialMask;
	unsigned i;
	unsigned j;
	unsigned k;

	s_pBtHciCtlrSdc = &dev;
	for (i = 0; i < 2; i++)
	{
		enabled = traceCases[i];
		trace = {};
		probe = enabled;
		nRFxRadioTraceSet(enabled ? &trace : nullptr);
		nested = false;
		driveSdc = false;
		std::memset(vendorCalls, 0, sizeof(vendorCalls));
		maskWrites = 0;
		primask = 0;
		basepri = 0;
		LOW_IRQ();
		RADIO_IRQ();
		CLOCK_IRQ();
		RTC_IRQ();
		TIMER_IRQ();
		for (k = 0; k < 5; k++)
		{
			assert(vendorCalls[k] == 1);
		}
		assert(maskWrites == 0);
		assert(primask == 0 && basepri == 0);
		assert(trace.LowEnter == unsigned(enabled));
		assert(trace.LowExit == trace.LowEnter);
		assert(trace.RadioExit == trace.RadioEnter);
		assert(trace.ClockExit == trace.ClockEnter);
		assert(trace.RtcExit == trace.RtcEnter);
		assert(trace.TimerExit == trace.TimerEnter);
		for (j = 0; j < 2; j++)
		{
			initialMask = masks[j];
			trace = {};
			basepri = initialMask;
			exception = 26;
			received = 0;
			gets = 0;
			commands = 0;
			maskWrites = 0;
			nested = enabled;
			driveSdc = true;
			LOW_IRQ();
			assert(received == 2 && gets == 3 && commands == 2);
			assert(maskWrites == 10 && basepri == initialMask && primask == 0);
			if (enabled)
			{
				assert(trace.LowEnter == trace.LowExit);
				assert(trace.SdcCallbackCalls == 1 && trace.SdcCallbackActive == 0);
				assert(trace.SdcProcessStage == NRF_RADIO_TRACE_SDC_IDLE);
				assert(trace.SdcGetResult == -11);
				assert(trace.SdcCommandActive == 0 && trace.SdcCommandResult == 0x12);
				assert(trace.SdcCommandCalls == 2 && trace.SdcCommandIpsr == 26);
				assert(trace.SdcCommandBasepri == initialMask);
			}
			else
			{
				assert(std::memcmp(&trace, &zero, sizeof(trace)) == 0);
			}
		}
		exception = 3;
		maskWrites = 0;
		assert(BtHciCtlrCommand(nullptr, 1, nullptr, 0, nullptr, 0) == 12);
		BtHciCtlrProcess(&dev);
		assert(maskWrites == 0);
		assert(trace.SdcProcessStage == 0 && trace.SdcCommandActive == 0);
	}
	probe = true;
	driveSdc = false;
	nested = false;
	nRFxRadioTraceSet(&trace);
	trace.LowEnter = UINT32_MAX;
	trace.LowExit = UINT32_MAX;
	LOW_IRQ();
	assert(trace.LowEnter == 0 && trace.LowExit == 0);
#ifdef NRF52_SERIES
	assert(calibrationCalls == 2);
#else
	assert(calibrationCalls == 0);
#endif
	std::puts("Radio progress: null trace, nested IRQ, receive/command probes, masks, refusal and wrap PASS");
}
