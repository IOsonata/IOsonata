/**-------------------------------------------------------------------------
@file	wifi_mac_packet_test.cpp

@brief	C6, C61 and C5 autonomous beacon RX, DMA recycle and probe-request TX bench.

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

// Board crystal when board.h gives one, as the Bluetooth examples do. The
// ESP32-C5 modules carry a 48 MHz crystal; the library default is 40 MHz.
#ifdef MCU_OSC
McuOsc_t g_McuOsc = MCU_OSC;
#endif

#define SCAN_DWELL_MS       750U
#define RX_HOLD_MS          1500U
#define RX_RECOVERY_MS      1000U
#define TX_RESPONSE_MS      1500U
#define TX_ATTEMPTS         3U
// Rate sweep: directed requests per rate, and the time given to each. It
// exceeds the 100 TU queue lifetime and the engine's 500 ms TX deadline.
#define RATE_PROBES         2U
#define RATE_WAIT_MS        600U

typedef enum {
	TEST_SCAN,
	TEST_HOLD,
	TEST_RECOVERY,
	TEST_TX,
	TEST_RATES,
	TEST_RTS,
	TEST_DONE,
} PacketTestPhase_t;

typedef struct {
	WIFI_MAC_RATE Rate;
	const char *pName;
} PacketTestRate_t;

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
static volatile uint32_t s_PhaseStart;	// Also read by the transmit callback
static uint32_t s_CyclesPerMs;
static uint32_t s_Beacons;
static uint32_t s_BadFrames;
static uint32_t s_Responses;
static volatile uint32_t s_Acks;
static volatile uint32_t s_BroadcastDone;
// Last completion, from the MAC interrupt, printed by the foreground
static volatile uint32_t s_TxResult;
static volatile bool s_TxAckRequested;
static volatile bool s_TxReport;
static uint32_t s_RecoveryStart;
static uint32_t s_RecoveryRecycled;
static uint32_t s_ChannelBeacons;
static unsigned s_Attempt;
static bool s_bFault;
static bool s_bResumed;
static bool s_bRecoveryBaseline;
static bool s_bRadio;
static uint32_t s_TxSubmitted;
static uint32_t s_TxCompleted;
static unsigned s_RateIndex;
static unsigned s_RateProbe;
// RTS check: a frame at 12 Mbps to an address no station has, after an RTS
// (step 0), then without (step 1). Nobody answers either: the RTS ends as
// reason 1 or 2 (no CTS), the frame alone as reason 5 (no ACK). A MAC that
// left out the RTS would give 5 both times.
static const uint8_t s_Absent[6] = {0x02, 0x49, 0x4F, 0x53, 0x4E, 0x01};
static unsigned s_RtsStep;
static volatile uint32_t s_RtsResult[2];
static const PacketTestRate_t s_Rates[] = {
	{WIFI_MAC_RATE_1M, "1"}, {WIFI_MAC_RATE_2M, "2"}, {WIFI_MAC_RATE_5M5, "5.5"},
	{WIFI_MAC_RATE_11M, "11"}, {WIFI_MAC_RATE_2M_SHORT, "2 short"},
	{WIFI_MAC_RATE_5M5_SHORT, "5.5 short"}, {WIFI_MAC_RATE_11M_SHORT, "11 short"},
	{WIFI_MAC_RATE_6M, "6"}, {WIFI_MAC_RATE_9M, "9"}, {WIFI_MAC_RATE_12M, "12"},
	{WIFI_MAC_RATE_18M, "18"}, {WIFI_MAC_RATE_24M, "24"}, {WIFI_MAC_RATE_36M, "36"},
	{WIFI_MAC_RATE_48M, "48"}, {WIFI_MAC_RATE_54M, "54"},
	{WIFI_MAC_RATE_MCS0, "MCS0 6.5"}, {WIFI_MAC_RATE_MCS1, "MCS1 13"},
	{WIFI_MAC_RATE_MCS2, "MCS2 19.5"}, {WIFI_MAC_RATE_MCS3, "MCS3 26"},
	{WIFI_MAC_RATE_MCS4, "MCS4 39"}, {WIFI_MAC_RATE_MCS5, "MCS5 52"},
	{WIFI_MAC_RATE_MCS6, "MCS6 58.5"}, {WIFI_MAC_RATE_MCS7, "MCS7 65"},
	{WIFI_MAC_RATE_MCS0_SGI, "MCS0 SGI 7.2"}, {WIFI_MAC_RATE_MCS1_SGI, "MCS1 SGI 14.4"},
	{WIFI_MAC_RATE_MCS2_SGI, "MCS2 SGI 21.7"}, {WIFI_MAC_RATE_MCS3_SGI, "MCS3 SGI 28.9"},
	{WIFI_MAC_RATE_MCS4_SGI, "MCS4 SGI 43.3"}, {WIFI_MAC_RATE_MCS5_SGI, "MCS5 SGI 57.8"},
	{WIFI_MAC_RATE_MCS6_SGI, "MCS6 SGI 65"}, {WIFI_MAC_RATE_MCS7_SGI, "MCS7 SGI 72.2"},
	// The last RATE_RTS_COUNT go after an RTS at 1 Mbps
	// (WifiMacPacketProtection); an ACK there also means the AP answered it
	// with a CTS
	{WIFI_MAC_RATE_12M, "12 after RTS"}, {WIFI_MAC_RATE_54M, "54 after RTS"},
	{WIFI_MAC_RATE_MCS3_SGI, "MCS3 SGI 28.9 after RTS"},
	{WIFI_MAC_RATE_MCS7_SGI, "MCS7 SGI 72.2 after RTS"},
};
#define RATE_COUNT			(sizeof(s_Rates) / sizeof(s_Rates[0]))
#define RATE_RTS_COUNT		4U
static volatile uint8_t s_RateAcks[sizeof(s_Rates) / sizeof(s_Rates[0])];
static uint8_t s_RateResponses[sizeof(s_Rates) / sizeof(s_Rates[0])];
// Shortest time from submission to an ACKed completion, in cycles: an RTS at
// 1 Mbps and the CTS add about 0.6 ms
static volatile uint32_t s_RateCycles[sizeof(s_Rates) / sizeof(s_Rates[0])];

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
	else if (s_Phase == TEST_RATES && memcmp(info.Receiver, s_Mac, 6) == 0 &&
		memcmp(info.Bssid, s_Ap.Bssid, 6) == 0)
	{
		s_RateResponses[s_RateIndex]++;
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

// Called by the packet engine in the MAC interrupt: counts, the line is
// printed by the foreground (TxReport)
static void PacketTx(uint32_t Result, bool bAckRequested)
{
	unsigned reason;
	uint32_t cycles;

	reason = (Result >> 12) & 15U;
	if (s_Phase == TEST_RTS)
	{
		s_RtsResult[s_RtsStep] = Result;
		return;
	}
	if (s_Phase == TEST_RATES)
	{
		if (reason == 0 && bAckRequested)
		{
			cycles = WifiMacPacketCycles() - s_PhaseStart;
			s_RateAcks[s_RateIndex] += 1;
			if (s_RateCycles[s_RateIndex] == 0 || cycles < s_RateCycles[s_RateIndex])
			{
				s_RateCycles[s_RateIndex] = cycles;
			}
		}
		return;
	}
	if (reason == 0)
	{
		if (bAckRequested)
		{
			s_Acks += 1;
		}
		else
		{
			s_BroadcastDone += 1;
		}
	}
	s_TxResult = Result;
	s_TxAckRequested = bAckRequested;
	s_TxReport = true;
}

static void TxReport(void)
{
	uint32_t result;
	unsigned reason;
	bool ack;

	if (!s_TxReport)
	{
		return;
	}
	s_TxReport = false;
	result = s_TxResult;
	ack = s_TxAckRequested;
	reason = (result >> 12) & 15U;
	SysLogPrintf(SysLogGet(), "TX COMPLETE attempt=%u raw=%08lx reason=%u ack-requested=%u %s\r\n",
		s_Attempt, (unsigned long)result, reason, (unsigned)ack,
		reason != 0 ? "FAILED" : (ack ? "ACK received" : "broadcast complete"));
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
	SysLogPrintf(SysLogGet(), "TX 1 Mbps submitted=%lu completed=%lu broadcast=%lu ACK=%lu responses=%lu\r\n",
		(unsigned long)s_TxSubmitted, (unsigned long)s_TxCompleted,
		(unsigned long)s_BroadcastDone, (unsigned long)s_Acks, (unsigned long)s_Responses);
	SysLogPrintf(SysLogGet(), "TX all submitted=%lu completed=%lu failed=%lu\r\n",
		(unsigned long)stats->TxSubmitted, (unsigned long)stats->TxCompleted,
		(unsigned long)stats->TxFailed);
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
	// The 1 Mbps transfers decide the result; the rate sweep only reports
	complete = s_Beacons && stats->RxExhaustions && s_bResumed && s_BroadcastDone &&
		s_Acks && s_Responses && stats->RxIrqs && stats->TxIrqs &&
		s_TxSubmitted == TX_ATTEMPTS && s_TxCompleted == TX_ATTEMPTS;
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
	return WifiMacPacketTx(frame, length, directed, false, WIFI_MAC_RATE_1M, 7, 2);
}

// One directed probe request at the current sweep rate
static bool BeginRate(void)
{
	uint8_t frame[96];
	size_t length;
	uint16_t duration;
	WIFI_MAC_RATE rate;

	rate = s_Rates[s_RateIndex].Rate;
	length = WifiMacProbeRequest(frame, sizeof(frame), s_Mac, s_Ap.Bssid,
		s_Ap.Ssid, s_Ap.SsidLength, 16 + s_RateIndex * RATE_PROBES + s_RateProbe, true);
	if (!length)
	{
		return false;
	}
	duration = WifiMacAckDuration(rate);
	frame[2] = (uint8_t)duration;
	frame[3] = (uint8_t)(duration >> 8);
	s_PhaseStart = WifiMacPacketCycles();
	WifiMacPacketProtection(s_RateIndex >= RATE_COUNT - RATE_RTS_COUNT, WIFI_MAC_RATE_1M);
	return WifiMacPacketTx(frame, length, true, false, rate, 7, 2);
}

// One frame of the RTS check to the absent address at 12 Mbps
static bool BeginRts(void)
{
	uint8_t frame[96];
	size_t length;
	uint16_t duration;

	length = WifiMacProbeRequest(frame, sizeof(frame), s_Mac, s_Absent,
		s_Ap.Ssid, s_Ap.SsidLength, 100 + s_RtsStep, true);
	if (!length)
	{
		return false;
	}
	duration = WifiMacAckDuration(WIFI_MAC_RATE_12M);
	frame[2] = (uint8_t)duration;
	frame[3] = (uint8_t)(duration >> 8);
	s_RtsResult[s_RtsStep] = 0xFFFFFFFFU;
	s_PhaseStart = WifiMacPacketCycles();
	WifiMacPacketProtection(s_RtsStep == 0, WIFI_MAC_RATE_1M);
	return WifiMacPacketTx(frame, length, true, false, WIFI_MAC_RATE_12M, 7, 2);
}

// One line per rate, printed when its requests are done
static void PrintRate(unsigned Index)
{
	SysLogPrintf(SysLogGet(), "RATE %s Mbps code=%02x duration=%u ACK %u/%u responses=%u time=%u us\r\n",
		s_Rates[Index].pName, (unsigned)s_Rates[Index].Rate,
		(unsigned)WifiMacAckDuration(s_Rates[Index].Rate), s_RateAcks[Index], RATE_PROBES,
		s_RateResponses[Index], (unsigned)(s_RateCycles[Index] / (s_CyclesPerMs / 1000U)));
}

bool AppCheckStatus(void)
{
	const WifiMacPacketStats_t *stats;
	unsigned i;
	unsigned acked = 0;
	unsigned protectedReason;
	unsigned aloneReason;

	if (s_Phase == TEST_DONE)
	{
		return true;
	}
	WifiMacPacketCheckStatus();
	TxReport();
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
			s_TxSubmitted = stats->TxSubmitted;
			s_TxCompleted = stats->TxCompleted;
			SysLogPrintf(SysLogGet(), "BEGIN rate sweep: %u directed requests at each rate\r\n",
				RATE_PROBES);
			s_Phase = TEST_RATES;
			s_RateIndex = 0;
			s_RateProbe = 0;
			if (!BeginRate())
			{
				s_bFault = true;
				Finish();
			}
		}
		else if (!BeginTx())
		{
			s_bFault = true;
			Finish();
		}
	}
	else if (s_Phase == TEST_RATES && Elapsed(RATE_WAIT_MS))
	{
		if (++s_RateProbe == RATE_PROBES)
		{
			PrintRate(s_RateIndex);
			s_RateProbe = 0;
			s_RateIndex++;
		}
		if (s_RateIndex == sizeof(s_Rates) / sizeof(s_Rates[0]))
		{
			for (i = 0; i < s_RateIndex; i++)
			{
				acked += s_RateAcks[i] != 0;
			}
			SysLogPrintf(SysLogGet(), "RATE SWEEP ACK at %u of %u rates\r\n", acked, s_RateIndex);
			s_Phase = TEST_RTS;
			s_RtsStep = 0;
			if (!BeginRts())
			{
				s_bFault = true;
				Finish();
			}
		}
		else if (!BeginRate())
		{
			s_bFault = true;
			Finish();
		}
	}
	else if (s_Phase == TEST_RTS && Elapsed(RATE_WAIT_MS))
	{
		if (++s_RtsStep < 2)
		{
			if (!BeginRts())
			{
				s_bFault = true;
				Finish();
			}
		}
		else
		{
			WifiMacPacketProtection(false, WIFI_MAC_RATE_1M);
			protectedReason = (s_RtsResult[0] >> 12) & 15U;
			aloneReason = (s_RtsResult[1] >> 12) & 15U;
			SysLogPrintf(SysLogGet(), "RTS CHECK to an absent address at 12 Mbps: after RTS result=%08lx "
				"reason=%u; without RTS result=%08lx reason=%u\r\n",
				(unsigned long)s_RtsResult[0], protectedReason,
				(unsigned long)s_RtsResult[1], aloneReason);
			if ((protectedReason == 1 || protectedReason == 2) && aloneReason == 5)
			{
				SysLogPrintf(SysLogGet(), "PASS RTS sent: no CTS after RTS, no ACK without\r\n");
			}
			else
			{
				SysLogPrintf(SysLogGet(), "FAIL RTS check: expected reason 1 or 2 after RTS and 5 without\r\n");
			}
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
#if defined(ESP32C6)
	SysLogPrintf(SysLogGet(), "WifiMacPacketTest C6; independent beacon RX and frame TX\r\n");
	SysLogPrintf(SysLogGet(), "C6 revision=%lu CPU=%lu Hz; no vendor MAC, no timeout timer\r\n",
		(unsigned long)Esp32C6Revision(), (unsigned long)SystemCoreClockGet());
#else
	SysLogPrintf(SysLogGet(), "WifiMacPacketTest %s; independent beacon RX and frame TX\r\n",
#if defined(ESP32C5)
		"C5");
#else
		"C61");
#endif
	SysLogPrintf(SysLogGet(), "CPU=%lu Hz; no vendor MAC, no timeout timer\r\n",
		(unsigned long)SystemCoreClockGet());
#endif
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
