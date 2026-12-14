/* SPDX-License-Identifier: MIT */
#ifndef IOSONATA_SYSTEM_MODEM_ESP32C6_H
#define IOSONATA_SYSTEM_MODEM_ESP32C6_H

#include <stdint.h>
#include <stdbool.h>

/* C6 System Core services used during foreground modem startup. */
uint32_t Esp32C6Revision(void);
void Esp32C6ModemClockEnable(void);
void Esp32C6ModemClockDisable(void);
void Esp32C6ModemCalibrationEnd(void);
void Esp32C6ModemReset(bool ColdStart);

#endif
