// SPDX-License-Identifier: MIT
#ifndef QSPI_RE01_H
#define QSPI_RE01_H

#include "coredev/spi.h"

// QSPI direct communication with a serial NOR in SPI or quad SDR mode.
#define RE01_QSPI_DEVNO 2

bool Re01QspiInit(SPIDev_t *pDev, const SPICfg_t *pCfg);
bool Re01QspiOwns(const SPIDev_t *pDev);
#endif
