/**-------------------------------------------------------------------------
@file	wifi_mac_packet_test.cpp

@brief	C6 autonomous beacon RX, DMA recycle and probe-request TX bench.

@author	Hoang Nguyen Hoan
@date	Dec. 20, 2026

@license

MIT License

Copyright (c) 2026, I-SYST inc., all rights reserved

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.

----------------------------------------------------------------------------*/

#include <string.h>
#include "app_evt_handler.h"
#include "coredev/system_core_clock.h"
#include "coredev/uart.h"
#include "phy_esp32.h"
#include "system_modem_esp32c6.h"
#include "syslog.h"
#include "wifi_mac_packet_esp32c6.h"
#include "board.h"

#define SCAN_DWELL_MS       750U
#define RX_HOLD_MS          1500U
#define RX_RECOVERY_MS      1000U
#define TX_RESPONSE_MS      1500U
#define TX_ATTEMPTS         3U

typedef enum {
	TEST_SCAN,
	TEST_HOLD,
	TEST_RECOVERY,
	TEST_TX,
	TEST_DONE,
} PacketTestPhase_t;

static UARTDev_t s_Uart;
static const IOPinCfg_t s_UartPins[] = UART_PINS;
alignas(4) static uint8_t s_UartTx[CFIFO_MEMSIZE(1024)];
static const UARTCfg_t s_UartCfg = {
	.DevNo = UART_DEVNO,
	.pIOPinMap = s_UartPins,
	.NbIOPins = sizeof(s_UartPins) / sizeof(s_UartPins[0]),
	.Rate = 1000000,
	.DataBits = 8,
	.Parity = UART_PARITY_NONE,
	.StopBits = 1,
	.FlowControl = UART_FLWCTRL_NONE,
	.bIntMode = true,
	.bFifoBlocking = true,
	.TxMemSize = sizeof(s_UartTx),
	.pTxMem = s_UartTx,
};
alignas(4) static uint8_t s_LogMem[SYSLOG_MEMSIZE(8, 160)];
static const SysLogCfg_t s_LogCfg = {
	.pMem = s_LogMem,
	.MemSize = sizeof(s_LogMem),
	.RecordLen = 160,
	.bBlocking = true,
};
alignas(4) static uint8_t s_EventMem[APPEVT_HANDLER_QUE_MEMSIZE(8)];
static PacketTestPhase_t s_Phase = TEST_DONE;
static WifiMacAdvertisement_t s_Ap;
static uint8_t s_Mac[6];
static uint8_t s_Channel;
static uint8_t s_BestChannel;
static int s_BestRssi = -128;
static uint32_t s_PhaseStart;
static uint32_t s_CyclesPerMs;
static uint32_t s_Beacons;
static uint32_t s_BadFrames;
static uint32_t s_Responses;
static uint32_t s_Acks;
static uint32_t s_BroadcastDone;
static uint32_t s_RecoveryStart;
static uint32_t s_RecoveryRecycled;
static uint32_t s_ChannelBeacons;
static unsigned s_Attempt;
static bool s_bFault;
static bool s_bResumed;
static bool s_bRecoveryBaseline;
static bool s_bRadio;

static bool Elapsed(unsigned Milliseconds)
{
	return (uint32_t)(WifiMacPacketCycles() - s_PhaseStart) >=
		Milliseconds * s_CyclesPerMs;
}

static void PacketRx(const WifiMacRxView_t *pView)
{
	WifiMacAdvertisement_t info;
	WifiMacFrameResult_t result;
	char ssid[33];
	unsigned i;

	result = WifiMacAdvertisement(pView->pFrame, pView->Length, &info);
	if (result == WIFI_MAC_FRAME_OTHER)
	{
		return;
	}
	if (result != WIFI_MAC_FRAME_VALID)
	{
		s_BadFrames++;
		if (s_BadFrames <= 3)
		{
			SysLogPrintf(SysLogGet(), "RX rejected advertisement reason=%u len=%u\r\n",
				(unsigned)result, (unsigned)pView->Length);
		}
		return;
	}
	if (info.Channel != 0 && info.Channel != s_Channel)
	{
		return; // An adjacent-channel beacon is not our TX-channel evidence.
	}
	if (!info.bProbeResponse)
	{
		s_Beacons++;
		s_ChannelBeacons++;
		if (s_Phase == TEST_SCAN && pView->Rssi > s_BestRssi)
		{
			s_Ap = info;
			s_BestChannel = s_Channel;
			s_BestRssi = pView->Rssi;
		}
		if (s_ChannelBeacons <= 2)
		{
			for (i = 0; i < info.SsidLength; i++)
			{
				ssid[i] = info.Ssid[i] >= 32 && info.Ssid[i] <= 126 ? info.Ssid[i] : '.';
			}
			ssid[info.SsidLength] = 0;
			SysLogPrintf(SysLogGet(), "BEACON ch=%u RSSI=%d BSSID=%02x:%02x:%02x:%02x:%02x:%02x SSID=%s RX-state=0\r\n",
				s_Channel, pView->Rssi, info.Bssid[0], info.Bssid[1], info.Bssid[2],
				info.Bssid[3], info.Bssid[4], info.Bssid[5], ssid);
		}
	}
	else if (s_Phase == TEST_TX && s_Attempt > 0 &&
		memcmp(info.Receiver, s_Mac, 6) == 0 && memcmp(info.Bssid, s_Ap.Bssid, 6) == 0)
	{
		s_Responses++;
		if (s_Responses <= TX_ATTEMPTS)
		{
			SysLogPrintf(SysLogGet(), "PROBE RESPONSE to factory MAC from selected AP; RSSI=%d RX-state=0\r\n",
				pView->Rssi);
		}
	}
}

static void PacketTx(uint32_t Result, bool bAckRequested)
{
	unsigned reason;

	reason = (Result >> 12) & 15U;
	if (reason == 0)
	{
		if (bAckRequested)
		{
			s_Acks++;
		}
		else
		{
			s_BroadcastDone++;
		}
	}
	SysLogPrintf(SysLogGet(), "TX COMPLETE attempt=%u raw=%08lx reason=%u ack-requested=%u %s\r\n",
		s_Attempt, (unsigned long)Result, reason, (unsigned)bAckRequested,
		reason != 0 ? "FAILED" : (bAckRequested ? "ACK received" : "broadcast complete"));
}

static void PacketFault(const char *pReason)
{
	(void)pReason;
	s_bFault = true;
}

static const WifiMacPacketCfg_t s_PacketCfg = {
	.Rx = PacketRx,
	.Tx = PacketTx,
	.Fault = PacketFault,
};

static bool BeginChannel(uint8_t Channel)
{
	s_Channel = Channel;
	s_ChannelBeacons = 0;
	if (!WifiMacPacketChannel(Channel))
	{
		return false;
	}
	s_PhaseStart = WifiMacPacketCycles();
	return true;
}

static void Finish(void)
{
	const WifiMacPacketStats_t *stats;
	bool release;
	bool complete;

	s_Phase = TEST_DONE;
	stats = WifiMacPacketStats();
	WifiMacPacketDump("FINAL");
	release = s_bRadio && WifiMacPacketPowerOff();
	s_bRadio = false;
	SysLogPrintf(SysLogGet(), "RX frames=%lu beacons=%lu bad-header=%lu bad-state=%lu oversize=%lu bad-advertisement=%lu\r\n",
		(unsigned long)stats->RxFrames, (unsigned long)s_Beacons,
		(unsigned long)stats->RxBadHeader, (unsigned long)stats->RxBadState,
		(unsigned long)stats->RxOversize, (unsigned long)s_BadFrames);
	SysLogPrintf(SysLogGet(), "RX recycled=%lu reloads=%lu exhausted=%lu restarts=%lu resumed=%u\r\n",
		(unsigned long)stats->RxRecycled, (unsigned long)stats->RxReloads,
		(unsigned long)stats->RxExhaustions, (unsigned long)stats->RxRestarts,
		(unsigned)s_bResumed);
	SysLogPrintf(SysLogGet(), "TX submitted=%lu completed=%lu failed=%lu broadcast=%lu ACK=%lu responses=%lu\r\n",
		(unsigned long)stats->TxSubmitted, (unsigned long)stats->TxCompleted,
		(unsigned long)stats->TxFailed, (unsigned long)s_BroadcastDone,
		(unsigned long)s_Acks, (unsigned long)s_Responses);
	SysLogPrintf(SysLogGet(), "IRQ RX=%lu TX=%lu queue-retries=%lu\r\n",
		(unsigned long)stats->RxIrqs, (unsigned long)stats->TxIrqs,
		(unsigned long)stats->QueueRetries);
	SysLogPrintf(SysLogGet(), "%s beacon RX; %s RX exhaustion; %s RX recovery\r\n",
		s_Beacons ? "PASS" : "NOT OBSERVED",
		stats->RxExhaustions ? "PASS" : "NOT OBSERVED",
		s_bResumed ? "PASS" : "NOT OBSERVED");
	SysLogPrintf(SysLogGet(), "%s broadcast completion; %s directed ACK; %s probe-response round trip\r\n",
		s_BroadcastDone ? "PASS" : "NOT OBSERVED", s_Acks ? "PASS" : "NOT OBSERVED",
		s_Responses ? "PASS" : "NOT OBSERVED");
	complete = s_Beacons && stats->RxExhaustions && s_bResumed && s_BroadcastDone &&
		s_Acks && s_Responses && stats->RxIrqs && stats->TxIrqs &&
		stats->TxSubmitted == TX_ATTEMPTS && stats->TxCompleted == TX_ATTEMPTS;
	SysLogPrintf(SysLogGet(), "PACKET BLOCK %s\r\n", s_bFault || !release ? "FAIL" :
		(complete ? "PASS" : "INCOMPLETE - required radio evidence not observed"));
	SysLogPrintf(SysLogGet(), "Capture the complete log. Power-cycle to repeat; UART requires no commands.\r\n");
}

static bool BeginTx(void)
{
	uint8_t frame[96];
	size_t length;
	bool directed;

	directed = s_Attempt != 0;
	length = WifiMacProbeRequest(frame, sizeof(frame), s_Mac, s_Ap.Bssid,
		s_Ap.Ssid, s_Ap.SsidLength, s_Attempt, directed);
	if (!length)
	{
		return false;
	}
	s_Attempt++;
	SysLogPrintf(SysLogGet(), "TX SUBMIT attempt=%u %s probe request len=%u channel=%u rate=1 Mbps\r\n",
		s_Attempt, directed ? "directed" : "broadcast", (unsigned)length, s_Channel);
	s_PhaseStart = WifiMacPacketCycles();
	return WifiMacPacketTx(frame, length, directed, false, WIFI_MAC_RATE_1M);
}

bool AppCheckStatus(void)
{
	const WifiMacPacketStats_t *stats;

	if (s_Phase == TEST_DONE)
	{
		return true;
	}
	WifiMacPacketCheckStatus();
	if (s_bFault)
	{
		Finish();
		return true;
	}
	stats = WifiMacPacketStats();
	if (s_Phase == TEST_RECOVERY && !s_bRecoveryBaseline &&
		stats->RxRecycled > s_RecoveryRecycled)
	{
		// Exclude the held frames: recovery requires a later, newly received
		// beacon after foreground processing returned those buffers to DMA.
		s_RecoveryStart = s_Beacons;
		s_bRecoveryBaseline = true;
	}
	if (s_Phase == TEST_SCAN && Elapsed(SCAN_DWELL_MS))
	{
		SysLogPrintf(SysLogGet(), "SCAN channel=%u beacons=%lu RX IRQ=%lu\r\n",
			s_Channel, (unsigned long)s_ChannelBeacons, (unsigned long)stats->RxIrqs);
		if (WIFI_MAC_TEST_CHANNEL == 0 && s_Channel < 11)
		{
			if (!BeginChannel(s_Channel + 1))
			{
				s_bFault = true;
				Finish();
			}
		}
		else if (s_BestChannel == 0)
		{
			SysLogPrintf(SysLogGet(), "No valid beacon. TX skipped: no AP/channel evidence.\r\n");
			Finish();
		}
		else if (!BeginChannel(s_BestChannel))
		{
			s_bFault = true;
			Finish();
		}
		else
		{
			s_Phase = TEST_HOLD;
			WifiMacPacketHoldRx(true);
			SysLogPrintf(SysLogGet(), "BEGIN RX recycle test: hold foreground RX for %u ms; IRQs remain enabled\r\n",
				RX_HOLD_MS);
		}
	}
	else if (s_Phase == TEST_HOLD && Elapsed(RX_HOLD_MS))
	{
		WifiMacPacketDump("HELD");
		WifiMacPacketHoldRx(false);
		s_Phase = TEST_RECOVERY;
		s_PhaseStart = WifiMacPacketCycles();
		s_RecoveryStart = s_Beacons;
		s_RecoveryRecycled = stats->RxRecycled;
		s_bRecoveryBaseline = false;
		SysLogPrintf(SysLogGet(), "BEGIN RX recovery; releasing queued completions\r\n");
	}
	else if (s_Phase == TEST_RECOVERY && Elapsed(RX_RECOVERY_MS))
	{
		s_bResumed = s_bRecoveryBaseline && s_Beacons > s_RecoveryStart;
		SysLogPrintf(SysLogGet(), "%s RX after recycle; exhausted=%lu recycled=%lu\r\n",
			s_bResumed ? "PASS" : "NOT OBSERVED", (unsigned long)stats->RxExhaustions,
			(unsigned long)stats->RxRecycled);
		s_Phase = TEST_TX;
		if (!BeginTx())
		{
			s_bFault = true;
			Finish();
		}
	}
	else if (s_Phase == TEST_TX && Elapsed(TX_RESPONSE_MS))
	{
		if (s_Attempt == TX_ATTEMPTS)
		{
			Finish();
		}
		else if (!BeginTx())
		{
			s_bFault = true;
			Finish();
		}
	}
	// Finite bench deadlines use the existing CPU counter, no timer callback.
	// Returning false keeps this test awake; AppRun still owns event dispatch.
	return s_Phase == TEST_DONE;
}

int main(void)
{
	if (!UARTInit(&s_Uart, &s_UartCfg))
	{
		return 1;
	}
	if (!SysLogInitNoTimer(SysLogGet(), &s_LogCfg, &s_Uart.DevIntrf, 0, 0))
	{
		UARTprintf(&s_Uart, "WifiMacPacketTest: log initialization failed\r\n");
		return 1;
	}
	SysLogPrintf(SysLogGet(), "WifiMacPacketTest C6; independent beacon RX and frame TX\r\n");
	SysLogPrintf(SysLogGet(), "C6 revision=%lu CPU=%lu Hz; no vendor MAC, no timeout timer\r\n",
		(unsigned long)Esp32C6Revision(), (unsigned long)SystemCoreClockGet());
	Esp32PhyMac(s_Mac);
	SysLogPrintf(SysLogGet(), "Factory MAC=%02x:%02x:%02x:%02x:%02x:%02x\r\n",
		s_Mac[0], s_Mac[1], s_Mac[2], s_Mac[3], s_Mac[4], s_Mac[5]);
	s_CyclesPerMs = SystemCoreClockGet() / 1000U;
	if (!AppEvtHandlerInit(s_EventMem, sizeof(s_EventMem)) || WIFI_MAC_TEST_CHANNEL > 11)
	{
		SysLogPrintf(SysLogGet(), "FAIL application queue or test channel configuration\r\n");
		return 1;
	}
	s_bRadio = true;
	if (!WifiMacPacketInit(&s_PacketCfg) ||
		!BeginChannel(WIFI_MAC_TEST_CHANNEL ? WIFI_MAC_TEST_CHANNEL : 1))
	{
		s_bFault = true;
		Finish();
	}
	else
	{
		s_Phase = TEST_SCAN;
	}
	AppRun();
	return 0;
}
