// SPDX-License-Identifier: MIT
// Copyright (c) 2026, I-SYST inc.
#ifndef IOSONATA_DISPLAY_X_NUCLEO_53L0A1_H
#define IOSONATA_DISPLAY_X_NUCLEO_53L0A1_H

#include "display/display_7seg.h"

// X-NUCLEO-53L0A1 four-digit common-anode display. DevAddr selects the
// right-hand STMPE1600 (normally 0x42), the left-hand one is at DevAddr + 1.
class DisplayXnucleo53l0a1 : public Display7Seg {
public:
	DisplayXnucleo53l0a1() : Display7Seg(vDigits, sizeof(vDigits)) {}
	bool Init(const DisplayCfg_t &Cfg, DeviceIntrf *pIntrf) override;
	void Reset() override;

protected:
	bool WriteDigits(const uint8_t *pDigits) override;

private:
	bool WritePins(uint32_t Addr, uint8_t Reg, uint16_t Values);
	uint8_t vDigits[4] = {};
};

#endif
