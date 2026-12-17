// Exercise the production arbiter through its registration with NvmMcuIntrf.
// The model enforces mpsl_timeslot.h: low-priority signals return NONE,
// EARLIEST is requested outside a slot, and requests require session IDLE.
#include <assert.h>
#include <errno.h>
#include <stdio.h>
#include "host_mpsl.h"
#include "mpsl_timeslot.h"
#include "nrf_mpsl.h"
#include "nvm_timeslot_op.h"
#include "storage/nvm_mcu_intrf.h"
#include "syslog.h"

enum SessionState { IDLE, REQUESTED, ENDING };
static SessionState s_State = IDLE;
static mpsl_timeslot_callback_t s_Callback;
static NvmMcuIntrfArb_t s_Arbiter;
static unsigned s_Ticks;
static unsigned s_IdleAt;
static unsigned s_Requests;
static unsigned s_Steps;
static unsigned s_StepsNeeded = 1;
static unsigned s_Completed;
static int s_Result;
static unsigned s_Ipsr;
static unsigned s_Block;
static unsigned s_Cancel;
static int s_Refuse;
static bool s_bLost;
static bool s_bPending;
static bool s_bInProcess;
static bool s_bInCallback;
static unsigned s_Logs;
HostRegs g_Regs = {};

#if defined(NRF52_SERIES)
// ASan retains the clock callback tables even when MpslInit is not linked.
// Clock behavior is outside this timeslot test.
void nRFxMpslLfclkCalibrationStart(void)
{
}

bool nRFxMpslLfclkCalibrationIsEnabled(void)
{
	return false;
}

void nRFxMpslHfclkRequest(void)
{
}

void nRFxMpslHfclkRelease(void)
{
}

bool nRFxMpslHfclkIsRunning(void)
{
	return true;
}

int32_t nRFxMpslLfclkWait(void)
{
	return 0;
}

int32_t nRFxMpslLfclkRequest(void)
{
	return 0;
}

int32_t nRFxMpslLfclkRelease(void)
{
	return 0;
}
#endif

#if defined(NRF54L_SERIES)
extern "C" void SWI00_IRQHandler(void);
#define LOW_HANDLER SWI00_IRQHandler
#define LOW_IRQ SWI00_IRQn
#else
extern "C" void MPSL_LOW_PRIO_IRQHandler(void);
#define LOW_HANDLER MPSL_LOW_PRIO_IRQHandler
#define LOW_IRQ MPSL_LOW_PRIO_IRQn
#endif

uint32_t __get_IPSR(void)
{
	return s_Ipsr;
}

void NVIC_SetPendingIRQ(int Irq)
{
	assert(Irq == LOW_IRQ);
	s_bPending = true;
}

SysLog_t *SysLogGet(void)
{
	return nullptr;
}

int SysLogPrintf(SysLog_t *, const char *, ...)
{
	assert(s_Ipsr == 0);
	s_Logs++;
	return 0;
}

void NvmMcuIntrfSetArbiter(NvmMcuIntrfArb_t Arbiter)
{
	s_Arbiter = Arbiter;
}

int32_t mpsl_timeslot_session_count_set(void *, uint8_t Count)
{
	assert(Count == 1);
	return 0;
}

int32_t mpsl_timeslot_session_open(mpsl_timeslot_callback_t Callback,
		mpsl_timeslot_session_id_t *pId)
{
	s_Callback = Callback;
	*pId = 0;
	return 0;
}

int32_t mpsl_timeslot_session_close(mpsl_timeslot_session_id_t Id)
{
	assert(Id == 0);
	return 0;
}

int32_t mpsl_timeslot_request(mpsl_timeslot_session_id_t Id,
		const mpsl_timeslot_request_t *pRequest)
{
	assert(Id == 0);
	assert(s_bInCallback == false && s_bInProcess == false);
	assert(pRequest->request_type == MPSL_TIMESLOT_REQ_TYPE_EARLIEST);
	assert(pRequest->params.earliest.length_us >= MPSL_TIMESLOT_LENGTH_MIN_US);
	assert(pRequest->params.earliest.length_us <= MPSL_TIMESLOT_LENGTH_MAX_US);
	if (s_State != IDLE)
	{
		return -NRF_EAGAIN;
	}
	if (s_Refuse != 0)
	{
		return s_Refuse;
	}
	s_Requests++;
	s_State = REQUESTED;
	return 0;
}

static void Signal(uint32_t Event)
{
	mpsl_timeslot_signal_return_param_t *p;

	s_bInCallback = true;
	p = s_Callback(0, Event);
	s_bInCallback = false;
	assert(p != nullptr);
	if (Event == MPSL_TIMESLOT_SIGNAL_START)
	{
		// A bounded step ends its slot. An EARLIEST continuation cannot
		// be returned from inside that slot.
		assert(p->callback_action == MPSL_TIMESLOT_SIGNAL_ACTION_END);
	}
	else
	{
		assert(p->callback_action == MPSL_TIMESLOT_SIGNAL_ACTION_NONE);
	}
}

void mpsl_low_priority_process(void)
{
	assert(s_Ipsr != 0);
	s_bInProcess = true;
	if (s_State == REQUESTED && !s_bLost && (s_Block != 0 || s_Cancel != 0))
	{
		s_State = ENDING;
		s_IdleAt = s_Ticks + 3;
		if (s_Block != 0)
		{
			s_Block--;
			Signal(MPSL_TIMESLOT_SIGNAL_BLOCKED);
		}
		else
		{
			s_Cancel--;
			Signal(MPSL_TIMESLOT_SIGNAL_CANCELLED);
		}
	}
	if (s_State == ENDING && s_Ticks >= s_IdleAt)
	{
		s_State = IDLE;
		Signal(MPSL_TIMESLOT_SIGNAL_SESSION_IDLE);
	}
	s_bInProcess = false;
}

static void Tick(void)
{
	s_Ticks++;
	if (s_State == REQUESTED && !s_bLost && s_Block == 0 && s_Cancel == 0)
	{
		s_Ipsr = 16;
		Signal(MPSL_TIMESLOT_SIGNAL_START);
		s_State = ENDING;
		s_IdleAt = s_Ticks + 3;
		s_Ipsr = 0;
	}
	if (s_bPending || s_State != IDLE)
	{
		s_bPending = false;
		s_Ipsr = 20;
		LOW_HANDLER();
		s_Ipsr = 0;
	}
}

void usDelay(uint32_t Us)
{
	assert(Us == 100 && s_Ipsr == 0);
	Tick();
}

static uint32_t Step(void *)
{
	assert(s_State == REQUESTED && s_Ipsr == 16);
	s_Steps++;
	return s_Steps < s_StepsNeeded ? 2000 : 0;
}

static void Done(void *, int Result)
{
	assert(s_State == IDLE);
	s_Completed++;
	s_Result = Result;
}

static void Reset(void)
{
	assert(s_State == IDLE);
	s_Steps = 0;
	s_StepsNeeded = 1;
	s_Completed = 0;
	s_Result = 0;
	s_Block = 0;
	s_Cancel = 0;
	s_Refuse = 0;
	s_bLost = false;
}

int main(void)
{
	NvmTimeslotOp_t op = {Step, 3000, nullptr, nullptr};
	unsigned requests;
	unsigned ticks;
	unsigned logs;
	unsigned i;

	assert(MpslNvmArbiterStart() == 0 && s_Arbiter != nullptr);
	// Consecutive chunks of a snapshot write. The old arbiter returns
	// after START and submits the next chunk while the session is ENDING.
	for (i = 0; i < 32; i++)
	{
		Reset();
		assert(s_Arbiter(&op) == 0);
		assert(s_State == IDLE);
		assert(s_Steps == 1);
	}
	Reset();
	s_Block = 2;
	s_Cancel = 1;
	requests = s_Requests;
	assert(s_Arbiter(&op) == 0);
	assert(s_Requests == requests + 4 && s_Steps == 1);
	Reset();
	s_StepsNeeded = 3;
	requests = s_Requests;
	assert(s_Arbiter(&op) == 0);
	assert(s_Requests == requests + 3 && s_Steps == 3);
	Reset();
	op.Done = Done;
	ticks = s_Ticks;
	assert(s_Arbiter(&op) == NVM_INTRF_OP_STARTED);
	assert(s_Ticks == ticks && s_Completed == 0);
	for (i = 0; i < 20 && s_Completed == 0; i++)
	{
		Tick();
	}
	assert(s_Completed == 1 && s_Result == 0 && s_Steps == 1);
	Reset();
	op.Done = nullptr;
	s_Refuse = -NRF_EINVAL;
	logs = s_Logs;
	assert(s_Arbiter(&op) < 0);
	assert(s_Steps == 0 && s_Logs > logs);
	Reset();
	s_bLost = true;
	assert(s_Arbiter(&op) == -ETIMEDOUT);
	assert(s_Steps == 0);
	// A late grant after the timeout must not touch the caller's context.
	s_bLost = false;
	for (i = 0; i < 10; i++)
	{
		Tick();
	}
	assert(s_State == IDLE && s_Steps == 0);
	Reset();
	assert(s_Arbiter(&op) == 0 && s_Steps == 1);
	MpslNvmArbiterStop();
	assert(s_Arbiter == nullptr);
	puts("PASS MPSL NVM: consecutive chunks, idle completion, blocked/cancelled requests, continuation, async and timeout");
	return 0;
}
