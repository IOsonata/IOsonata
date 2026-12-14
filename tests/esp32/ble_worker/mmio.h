/* SPDX-License-Identifier: MIT */
/* QEMU user mode runs the real RV32 worker switch. Model the privileged
 * CSRs and the chip register addresses used by the board probe. */
#ifndef ESP_BT_TEST_MMIO_H
#define ESP_BT_TEST_MMIO_H
#include <stdint.h>
#define __INTERRUPT_H__
#ifdef __cplusplus
extern "C" {
#endif
uintptr_t DisableInterrupt(void);
void EnableInterrupt(uintptr_t state);
volatile uint32_t *TestReg(uint32_t address);
void TestWfi(void);
#ifdef __cplusplus
}
#endif
#define __WFE() TestWfi()
#define __WFI() TestWfi()
#define ESP32_REG32(addr) (*TestReg(addr))
#endif
