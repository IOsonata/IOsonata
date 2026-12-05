// IOsonata coordinated application and companion firmware release.
// SPDX-License-Identifier: MIT
#ifndef IOSONATA_DFU_GROUP_H
#define IOSONATA_DFU_GROUP_H

#include "dfu/dfu_writer.h"

#define DFU_GROUP_MAGIC 0x52474f49U

typedef struct {
	uint32_t Id;
	const DfuStore_t *pStore;
} DfuGroupTarget_t;

/// Call from early signed application startup with companion cores held in
/// reset. Provide board-owned, nonoverlapping and erase-aligned partitions,
/// in increasing target-ID order. Release the cores only after success.
/// Repeating the call repairs interrupted writes and skips matching images.
int DfuGroupInstall(const DfuBootCfg_t &Cfg, const DfuGroupTarget_t *pTargets, uint32_t Count);

#endif
