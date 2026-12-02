// SPDX-License-Identifier: MIT
// Copyright (c) 2026 I-SYST inc.
// Internal CPU clock selection used by the MCU startup code.
#ifndef IOSONATA_CLOCK_RATE_SELECT_H
#define IOSONATA_CLOCK_RATE_SELECT_H

#include <stdbool.h>
#include <stdint.h>

// Best == 0 means no candidate yet. Equal errors select the lower rate.
static inline bool ClockRateCloser(uint32_t Rate, uint32_t Best, uint32_t Request)
{
	uint32_t error;
	uint32_t bestError;

	if (Best == 0U || Request == 0U || Request == UINT32_MAX)
	{
		return Rate > Best;
	}
	error = Rate > Request ? Rate - Request : Request - Rate;
	bestError = Best > Request ? Best - Request : Request - Best;
	return error < bestError || (error == bestError && Rate < Best);
}

// Select the multiplier bracket around Request. Min and Max include the
// PLL and CPU limits. The rate uses the same integer readback as the port.
static inline uint32_t ClockPllMultiplier(uint32_t Source, uint32_t Divider,
	uint32_t Request, uint32_t Min, uint32_t Max)
{
	uint64_t n = (uint64_t)Request * Divider / Source;
	uint32_t lower;
	uint32_t upper;

	if (Min > Max)
	{
		return 0U;
	}
	if (n < Min)
	{
		return Min;
	}
	if (n >= Max)
	{
		return Max;
	}
	lower = (uint32_t)((uint64_t)Source * n / Divider);
	upper = (uint32_t)((uint64_t)Source * (n + 1U) / Divider);
	return (uint32_t)n + ClockRateCloser(upper, lower, Request);
}

// Select a power-of-two divider within the range allowed by the port.
static inline unsigned ClockDividerShift(uint32_t Source, uint32_t Request,
	unsigned MinShift, unsigned MaxShift)
{
	unsigned shift = MinShift;

	while (shift < MaxShift && ClockRateCloser(Source >> (shift + 1U), Source >> shift, Request))
	{
		shift++;
	}
	return shift;
}

#endif
