// Private staging helpers shared by package and object transfers.
#pragma once
#include "dfu/dfu_mgr.h"

int DfuNordicBegin(const DfuStore_t &Store, const DfuSource_t &Init, uint32_t BinSize, DfuNordicStage_t &Header);
bool DfuNordicWriteData(const DfuStore_t &Store, uint32_t Offset, const DfuSource_t &Source);
