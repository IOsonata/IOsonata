// MIT License. Copyright (c) 2026 I-SYST inc.
#include <cassert>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include "mpsl_timeslot.h"
#include "nvm_timeslot_op.h"

using NvmMcuIntrfArb_t = int (*)(void *);
#define NVM_INTRF_OP_STARTED 1
#define DEBUG_PRINTF(...) ((void)0)
#define __DMB() ((void)0)
#define __SEV() ((void)0)

static mpsl_timeslot_callback_t callback;
static NvmMcuIntrfArb_t arbiter;
static int requestResult;
static unsigned requests;
static unsigned steps;
static unsigned completions;
static int completionResult;
static uint32_t nextStep;
static uint32_t lastLength;
static int lowSignal = -1;
static bool inCallback;
static bool synchronous;
static bool inLowIrq;

static uint8_t Deliver(uint32_t signal);
static void RunLowIrq(void);
static void Pump(void);
static void mpsl_low_priority_process(void);
static void usDelay(uint32_t);
void NvmMcuIntrfSetArbiter(NvmMcuIntrfArb_t);

#include "mpsl_timeslot_impl.inc"

void NvmMcuIntrfSetArbiter(NvmMcuIntrfArb_t fn)
{
	arbiter = fn;
}

int32_t mpsl_timeslot_session_count_set(void *, uint8_t count)
{
	assert(count == 1);
	return 0;
}

int32_t mpsl_timeslot_session_open(mpsl_timeslot_callback_t fn,
	mpsl_timeslot_session_id_t *id)
{
	callback = fn;
	*id = 0;
	return 0;
}

int32_t mpsl_timeslot_session_close(mpsl_timeslot_session_id_t)
{
	return 0;
}

int32_t mpsl_timeslot_request(mpsl_timeslot_session_id_t,
	const mpsl_timeslot_request_t *request)
{
	assert(!inCallback);
	if (requests != 0)
	{
		assert(inLowIrq);
	}
	assert(request->request_type == MPSL_TIMESLOT_REQ_TYPE_EARLIEST);
	assert(request->params.earliest.length_us >= MPSL_TIMESLOT_LENGTH_MIN_US);
	assert(request->params.earliest.length_us <= MPSL_TIMESLOT_LENGTH_MAX_US);
	lastLength = request->params.earliest.length_us;
	requests++;
	return requestResult;
}

static uint8_t Deliver(uint32_t signal)
{
	mpsl_timeslot_signal_return_param_t *result;
	uint8_t action;

	inCallback = true;
	result = callback(0, signal);
	action = result->callback_action;
	inCallback = false;
	// Nordic explicitly requires NONE for every low-priority signal.
	if (signal == MPSL_TIMESLOT_SIGNAL_BLOCKED ||
		signal == MPSL_TIMESLOT_SIGNAL_CANCELLED ||
		signal == MPSL_TIMESLOT_SIGNAL_SESSION_IDLE ||
		signal == MPSL_TIMESLOT_SIGNAL_SESSION_CLOSED)
	{
		assert(action == MPSL_TIMESLOT_SIGNAL_ACTION_NONE);
	}
	return action;
}

static void mpsl_low_priority_process(void)
{
	int signal = lowSignal;

	lowSignal = -1;
	if (signal >= 0)
	{
		Deliver((uint32_t)signal);
	}
}

static void Pump(void)
{
	inLowIrq = true;
	RunLowIrq();
	inLowIrq = false;
}

static void usDelay(uint32_t)
{
	if (synchronous)
	{
		lowSignal = MPSL_TIMESLOT_SIGNAL_BLOCKED;
		Pump();
		assert(Deliver(MPSL_TIMESLOT_SIGNAL_START) == MPSL_TIMESLOT_SIGNAL_ACTION_END);
		synchronous = false;
	}
}

static uint32_t Step(void *)
{
	uint32_t remaining = nextStep;

	steps++;
	nextStep = 0;
	return remaining;
}

static void Done(void *, int result)
{
	completions++;
	completionResult = result;
}

static void Reset(void)
{
	MpslNvmArbiterStop();
	requestResult = 0;
	requests = 0;
	steps = 0;
	completions = 0;
	completionResult = 99;
	nextStep = 0;
	lowSignal = -1;
	synchronous = false;
	assert(MpslNvmArbiterStart() == 0);
	assert(arbiter != nullptr);
}

int main(void)
{
	NvmTimeslotOp_t op = {Step, 3000, nullptr, Done};
	const uint32_t retrySignals[] = {
		MPSL_TIMESLOT_SIGNAL_BLOCKED, MPSL_TIMESLOT_SIGNAL_CANCELLED
	};

	for (uint32_t signal : retrySignals)
	{
		Reset();
		assert(arbiter(&op) == NVM_INTRF_OP_STARTED);
		assert(requests == 1 && steps == 0);
		lowSignal = (int)signal;
		Pump();
		assert(requests == 2 && steps == 0 && completions == 0);
		assert(Deliver(MPSL_TIMESLOT_SIGNAL_START) == MPSL_TIMESLOT_SIGNAL_ACTION_END);
		assert(steps == 1 && completions == 1 && completionResult == 0);
	}

	Reset();
	nextStep = 500;
	assert(arbiter(&op) == NVM_INTRF_OP_STARTED);
	assert(Deliver(MPSL_TIMESLOT_SIGNAL_START) == MPSL_TIMESLOT_SIGNAL_ACTION_END);
	assert(requests == 1 && steps == 1 && completions == 0);
	lowSignal = MPSL_TIMESLOT_SIGNAL_SESSION_IDLE;
	Pump();
	assert(requests == 2 && lastLength == 500);
	assert(Deliver(MPSL_TIMESLOT_SIGNAL_START) == MPSL_TIMESLOT_SIGNAL_ACTION_END);
	assert(steps == 2 && completions == 1 && completionResult == 0);

	Reset();
	assert(arbiter(&op) == NVM_INTRF_OP_STARTED);
	requestResult = -1;
	lowSignal = MPSL_TIMESLOT_SIGNAL_BLOCKED;
	Pump();
	assert(requests == 2 && steps == 0 && completions == 1 && completionResult == -EIO);

	Reset();
	assert(arbiter(&op) == NVM_INTRF_OP_STARTED);
	assert(Deliver(MPSL_TIMESLOT_SIGNAL_INVALID_RETURN) == MPSL_TIMESLOT_SIGNAL_ACTION_NONE);
	assert(completions == 1 && completionResult == -EIO);

	Reset();
	assert(arbiter(&op) == NVM_INTRF_OP_STARTED);
	MpslNvmArbiterStop();
	lowSignal = MPSL_TIMESLOT_SIGNAL_CANCELLED;
	Pump();
	assert(requests == 1 && completions == 1 && completionResult == -ECANCELED);

	Reset();
	op.Done = nullptr;
	synchronous = true;
	assert(arbiter(&op) == 0);
	assert(requests == 2 && steps == 1);

	Reset();
	assert(arbiter(&op) == -ETIMEDOUT);
	lowSignal = MPSL_TIMESLOT_SIGNAL_BLOCKED;
	Pump();
	assert(requests == 1 && steps == 0);
	std::puts("Blocked/cancelled retry, multi-step operation, failure, stop and timeout PASS");
}
