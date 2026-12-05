// Nordic Secure DFU object protocol, for the Nordic package profile.
// SPDX-License-Identifier: MIT
#ifndef IOSONATA_DFU_NORDIC_OBJECTS_H
#define IOSONATA_DFU_NORDIC_OBJECTS_H

#include "dfu/dfu_mgr.h"
#include "slip_intrf.h"

class DfuNordicObjects {
public:
	/// The packet buffer holds one data object. Choose a multiple of the store
	/// program unit, normally 4096 bytes. Mtu is the serial transport MTU.
	bool Init(const DfuStore_t &Store, const DfuBootCfg_t &Keys,
			  uint8_t *pObject, uint32_t Capacity, uint16_t Mtu);
	/// Handle one decoded Nordic request. Reply has room for 15 bytes.
	/// Return the number of response bytes. Zero means no response is due.
	uint32_t Request(const uint8_t *pFrame, uint32_t Size, uint8_t Reply[15]);
	/// The signed package is complete. Reset after delivering the final reply.
	uint16_t Mtu(void) const { return vMtu; }
	bool Pending(void) const { return vbPending; }
private:
	int Execute(void);
	const DfuStore_t *vpStore = nullptr;
	const DfuBootCfg_t *vpKeys = nullptr;
	uint8_t *vpObject = nullptr;
	uint32_t vCapacity = 0;
	uint16_t vMtu = 0;
	uint16_t vPrn = 0;
	uint16_t vPackets = 0;
	uint8_t vType = 0;
	uint8_t vOpen = 0;
	uint32_t vExpected = 0;
	uint32_t vUsed = 0;
	uint32_t vInitSize = 0;
	uint32_t vInitCrc = 0;
	uint32_t vOffset = 0;
	uint32_t vCrc = 0;
	uint32_t vObjectCrc = 0;
	uint8_t vDigest[32] = {};
	DfuNordicStage_t vHeader = {};
	bool vbPending = false;
};
// Serial transport for the object protocol. The receive buffer holds the
// advertised decoded MTU plus one byte for the SLIP decoder state.
class DfuNordicSerial {
public:
	bool Init(DfuNordicObjects &Objects, DeviceIntrf &Port, uint8_t *pFrame, uint16_t Size);
	bool Poll(void);
private:
	Slip vSlip;
	DfuNordicObjects *vpObjects = nullptr;
	uint8_t *vpFrame = nullptr;
	uint16_t vSize = 0;
	uint16_t vUsed = 0;
	bool vbDrop = false;
};
#endif
