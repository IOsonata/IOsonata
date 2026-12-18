/**-------------------------------------------------------------------------
@file nrf_radio_trace.h
@brief Optional caller-owned Nordic radio diagnostic records.
MIT License. Copyright (c) 2026, I-SYST inc. See LICENSE.
----------------------------------------------------------------------------*/
#ifndef __NRF_RADIO_TRACE_H__
#define __NRF_RADIO_TRACE_H__

#include <stdint.h>

#define NRF_RADIO_TRACE_ASSERT_MPSL 1U
#define NRF_RADIO_TRACE_ASSERT_SDC 2U

// No key material or random bytes are recorded. Values are written separately;
// a live reader can observe an interrupt between fields.
typedef struct {
	uint32_t RngActive;
	uint32_t RngCalls;
	uint32_t RngAttempts;
	uint32_t RngBusy;
	int32_t RngResult;
	uint32_t RngLength;
	uint32_t RngIpsr;
	uint32_t RngPrimask;
	uint32_t RngBasepri;
	uint32_t AssertSource;
	uint32_t AssertLine;
	uint32_t AssertIpsr;
	uint32_t AssertPrimask;
	uint32_t AssertBasepri;
	char AssertFile[48];
} nRFRadioTrace_t;

// Optional diagnostics, not required by the controller. Set once, before
// MpslInit/BtAppInit; the zeroed buffer must remain valid while the radio runs.
// The application owns printing and may place the buffer in retained RAM.
// Recording performs no logging, allocation, waiting or interrupt masking.
void nRFxRadioTraceSet(volatile nRFRadioTrace_t *pTrace);
volatile nRFRadioTrace_t *nRFxRadioTraceGet(void);

// Internal radio-port helper. File must be the assertion's basename.
void nRFxRadioTraceAssert(uint32_t Source, const char *pFile, uint32_t Line);

#endif
