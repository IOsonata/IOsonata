// Host stand-in for the delay functions: the test advances its model time
#ifndef __IDELAY_H__
#define __IDELAY_H__
#include <stdint.h>
#include "coredev/system_core_clock.h"

void ModelDelayUs(uint32_t Us);
static inline void usDelay(uint32_t Us) { ModelDelayUs(Us); }
static inline void nsDelay(uint32_t Ns) { ModelDelayUs(Ns / 1000U); }
static inline void msDelay(uint32_t Ms) { ModelDelayUs(Ms * 1000U); }

extern uint32_t SystemMicroSecLoopCnt;
extern uint32_t SystemnsDelayFactor;

// The delay factor conversions of ARM/include/idelay.h
static inline uint32_t UsDelayFactor(uint32_t LoopsPerSecond)
{
	return (uint32_t)(((uint64_t)LoopsPerSecond * 281474977U) >> 32);
}

static inline uint32_t NsDelayFactor(uint32_t LoopsPerSecond)
{
	return (uint32_t)(((uint64_t)LoopsPerSecond * 281475U) >> 32);
}

#endif
