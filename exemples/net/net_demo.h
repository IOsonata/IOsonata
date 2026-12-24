/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 I-SYST inc.
 * Setup services for the generic protocol examples, not a library interface.
 */
#ifndef __NET_DEMO_H__
#define __NET_DEMO_H__

#include "crypto/icrypto.h"

// LTE: the sockets of the modem. LAN: IP over the network interface board.h
// picks, the Wi-Fi station with WIFI_DEVNO or Ethernet with ETHERNET_PINS.
#define NET_DEMO_MEDIUM_LTE		1
#define NET_DEMO_MEDIUM_LAN		2

// Prepare the console, event queue, timer and RNG. Does not start a network.
bool NetDemoInit();
// Start the selected medium and a deferred 20 ms foreground application pump.
// A failed medium initialization is retried after 30 seconds.
bool NetDemoStart(void (*pHandler)(uint32_t Now));
uint32_t NetDemoNow();
// NET_DEMO_RNG() of board.h, or the Crypto engine of the MCU without it
RngEngine *NetDemoRng();
// Name of the medium: LTE, Wi-Fi or Ethernet
const char *NetDemoMediumName();
// Security description for an endpoint after NetDemoConnected() is true.
const char *NetDemoSecurityName();
bool NetDemoReady();

// Select and open the concrete interface outside the protocol application.
// Datagram=false supplies a byte stream; true supplies connected UDP semantics.
// The returned DeviceIntrf is caller-owned and MaxRetry=0. Wait for
// NetDemoConnected() before starting the protocol; NetDemoOpening() reports
// an unfinished native TLS handshake. The foreground pump services that layer.
// NET_DEMO_MODEM_TLS selects a verified LTE TLS stream and rejects datagrams.
// NET_DEMO_NATIVE_TLS selects the shared TLS certificate client over TCP.
// Open may block; read NetDemoNow() afterward before starting deadlines.
DeviceIntrf *NetDemoOpen(bool Datagram, const char *pHost, uint16_t Port);
bool NetDemoOpening();
bool NetDemoConnected();
void NetDemoClose();

#endif
