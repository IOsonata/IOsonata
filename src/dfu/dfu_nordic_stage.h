// Private staging helpers shared by package and object transfers.
#pragma once
#include "dfu/dfu_mgr.h"

int DfuNordicBegin(const DfuStore_t &Store, uint32_t InitSize, uint32_t BinSize, DfuNordicStage_t &Header);
bool DfuNordicWrite(const DfuStore_t &Store, uint32_t Offset, const DfuSource_t &Source);
