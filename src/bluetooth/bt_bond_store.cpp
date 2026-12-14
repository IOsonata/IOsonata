/**-------------------------------------------------------------------------
@file	bt_bond_store.cpp

@brief	Bluetooth peer store backed by NvmRecord.

@author	Hoang Nguyen Hoan
@date	Jul 2026

@license MIT, (c) 2016-2026 I-SYST inc.
----------------------------------------------------------------------------*/
#include "bluetooth/bt_bond_store.h"

static NvmRecord s_BondRecords;

int BtBondStoreInit(Nvm *pMem)
{
	return s_BondRecords.Init(pMem);
}

ssize_t BtBondStoreRead(uint32_t Id, void *pBuf, size_t Len)
{
	return s_BondRecords.Read(Id, pBuf, Len);
}

ssize_t BtBondStoreWrite(uint32_t Id, const void *pData, size_t Len)
{
	return s_BondRecords.Write(Id, pData, Len);
}

int BtBondStoreDelete(uint32_t Id)
{
	return s_BondRecords.Delete(Id);
}

int BtBondStoreClear(void)
{
	return s_BondRecords.Clear();
}
