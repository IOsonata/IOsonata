/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 I-SYST inc.
 * Wi-Fi setup for the generic network examples. Application code only.
 */
#ifndef __WIFI_NET_DEMO_H__
#define __WIFI_NET_DEMO_H__

#include "crypto/icrypto.h"

// Static Crypto device selected by the target library; NetDemoInit enables it.
RngEngine *WifiNetDemoRng();

#endif
