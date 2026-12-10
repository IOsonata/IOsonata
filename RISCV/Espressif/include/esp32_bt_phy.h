/* SPDX-License-Identifier: MIT */
#ifndef IOSONATA_ESP32_BT_PHY_H
#define IOSONATA_ESP32_BT_PHY_H

#ifdef __cplusplus
extern "C" {
#endif

/* Cold boot, called from the foreground before enabling the BLE controller.
 * Performs full RF calibration and leaves the PHY and baseband powered. */
int Esp32BtPhyInit(void);
const char *Esp32BtPhyVersion(void);

#ifdef __cplusplus
}
#endif
#endif
