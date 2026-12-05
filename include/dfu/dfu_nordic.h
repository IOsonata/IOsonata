// IOsonata partition shared by the application and the Nordic Secure DFU bootloader.
// SPDX-License-Identifier: MIT
#ifndef IOSONATA_DFU_NORDIC_H
#define IOSONATA_DFU_NORDIC_H

#include <stdint.h>

/// Reset-readable package partition used by the Nordic Secure DFU profile.
#define DFU_NORDIC_STAGE_MAGIC      0x474b504eUL
#define DFU_NORDIC_INIT_MAX         512

typedef struct {
	uint32_t InitSize;
	uint32_t DataOff;
	uint32_t DataSize;
	uint32_t Magic;
} DfuNordicStage_t;

// The second 16-byte unit is programmed once when the package is consumed.
#define DFU_NORDIC_FILES_OFF 32U

#endif
