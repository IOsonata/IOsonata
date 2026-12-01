#pragma once
#include <stdint.h>
#define __IO volatile
#define __I volatile const
#define __O volatile
#define __STATIC_INLINE static inline
#define __STATIC_FORCEINLINE static inline
#define __WEAK __attribute__((weak))
static inline void __DMB(void) { __asm__ volatile("" ::: "memory"); }
static inline void NVIC_ClearPendingIRQ(IRQn_Type n) {(void)n;}
static inline void NVIC_SetPriority(IRQn_Type n, uint32_t p) {(void)n;(void)p;}
static inline void NVIC_EnableIRQ(IRQn_Type n) {(void)n;}
static inline void NVIC_DisableIRQ(IRQn_Type n) {(void)n;}
#if defined(STM32F030x8)
struct TestScb { uint32_t SCR; };
extern struct TestScb g_TestScb;
#define SCB (&g_TestScb)
#define SCB_SCR_SLEEPDEEP_Msk (1U << 2)
static inline void __DSB(void) {}
void __WFI(void);
#endif
