/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 I-SYST inc.
 * Actual generic MQTT/CoAP setup with the C6's single-alarm capability.
 */
#define NET_DEMO_TEST_TRIGGERS 1
#define main MultipleTriggerTests
#include "net_demo_setup_test.cpp"
#undef main

static unsigned s_IpTicks;
static void IpTick(TimerDev_t *, int, void *) { s_IpTicks++; }

int main()
{
	s_TestNow = 0;
	s_TestInitDuration = 0;
	s_TestProcessDuration = 0;
	s_TestRng.Works = true;
	s_TestTriggerWorks = true;
	assert(NetDemoInit());
	assert(NetDemoStart(Application));
	assert(s_TestTimerActive[0] && s_TestPeriod == 20000000U);
	assert(msTimerEnableTrigger(&s_Timer, 1, 20, TIMER_TRIG_TYPE_CONTINUOUS, nullptr, nullptr) == 0);
	s_TestNow = 19;
	Tick();
	assert(!s_TestQueued);
	s_TestNow = 20;
	Tick();
	assert(!s_TestQueued);
	s_TestQueueWorks = true;
	Tick();
	Tick();
	Dispatch();
	assert(s_TestPumps == 1);
	// A failed medium start must keep its 30-second retry alive.
	s_TestInitWorks = true;
	PumpAt(30000);
	assert(s_TestInits == 2 && s_MediumStarted);
	// IP replaces the alarm's trigger callback; device events still queue work.
	assert(msTimerEnableTrigger(&s_Timer, 0, 10, TIMER_TRIG_TYPE_CONTINUOUS, IpTick, nullptr));
	s_TestNow = 30010;
	Tick();
	assert(s_IpTicks == 1 && !s_TestQueued);
	s_TestNow = 30020;
	Tick();
	assert(s_IpTicks == 2);
	Dispatch();
	assert(s_TestPeriod == 10000000U && s_TestTick == IpTick);
	// IP close during recovery releases alarm 0. The application resumes it.
	s_TestReleaseTimer = true;
	PumpAt(30040);
	assert(s_IpTicks == 3 && s_TestTimerActive[0]);
	assert(s_TestPeriod == 20000000U && !s_TestTick);
	PumpAt(30060);
	assert(s_IpTicks == 3);
	// Millisecond wrap does not stall the application callback.
	PumpAt(0xfffffff5U);
	PumpAt(9);
	puts("single-alarm network setup: startup, IP sharing, close recovery, queue retry and wrap PASS");
	return 0;
}
