/* SPDX-License-Identifier: MIT */
#ifndef IOSONATA_SYSTEM_MODEM_ESP32C6_H
#define IOSONATA_SYSTEM_MODEM_ESP32C6_H

#include <stdint.h>
#include <stdbool.h>

/* C6 System Core services used during foreground modem startup. */
uint32_t Esp32C6Revision(void);
bool Esp32C6ModemRamEnable(uintptr_t Start, uint32_t Size);
void Esp32C6ModemRamDisable(void);
void Esp32C6ModemClockEnable(void);
void Esp32C6ModemClockDisable(void);
void Esp32C6ModemCalibrationEnd(void);
void Esp32C6ModemReset(bool ColdStart);

#endif
