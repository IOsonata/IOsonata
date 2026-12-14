/* SPDX-License-Identifier: MIT */
#ifndef IOSONATA_RNG_ESP32C6_H
#define IOSONATA_RNG_ESP32C6_H

#include <stdint.h>

#ifndef ESP32_RNG_REG
#define ESP32_RNG_REG(Addr) (*(volatile uint32_t *)(uintptr_t)(Addr))
#endif
#define RNG_DATA 0x600B2808U

/* The radio and SAR entropy sources use different sample intervals.
 * Read only the new byte. The caller supplies the required pacing. */
static inline uint8_t Esp32C6RngByte(void)
{
	return (uint8_t)ESP32_RNG_REG(RNG_DATA);
}

#endif
