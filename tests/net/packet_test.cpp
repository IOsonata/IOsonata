/**-------------------------------------------------------------------------
@file	packet_test.cpp

@brief	Real lwIP raw API with an independent ARP/UDP/TCP packet peer.

@author	Hoang Nguyen Hoan
@date	Oct. 20, 2026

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
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include "net/ip.h"
#include "net/sock_intrf.h"
#include "app_evt_handler.h"

uint64_t g_NetTestMs;
static uint8_t s_Frames[32][1514];
static int s_Len[32];
static int s_Head;
static int s_Count;
static uint32_t s_Seq = 10000;
static bool s_Link = true;
static bool s_DropSyn;
static bool s_DropDns;
static uint8_t s_DnsQuery[1514];
static int s_DnsLen;
static int s_DhcpOffers;
static int s_DhcpAcks;
static bool s_DropDhcp;
static uint32_t s_DhcpLease = 3600;
static bool s_FailTrigger;
static bool s_FullQueue;
static int s_Events;
static int s_TcpBytes;
static int s_Resets;
static AppEvtHandler_t s_Queued;
static TimerTrigEvtHandler_t s_TimerHandler;
static TimerDev_t s_Timer;
static NetIntrfDev_t s_Lan;
static NetIntrfDev_t *s_pActive = &s_Lan;

// The interface handle identifies private hardware state, not NetIntrfDev_t.
static uint32_t s_HardwareContext;
static int s_Polls;
static int s_Checks;
static bool s_IcmpReply;
static bool s_InSocketCall;
static int s_NestedEvents;
static int s_CallbackBytes;
static uint8_t s_CallbackData[8192];
static const uint8_t s_Mac[6] = {2, 0, 0, 0, 0, 2};
static const uint8_t s_Ip[4] = {192,168,1,10};
static const IpCfg_t s_Cfg = {{192,168,1,50},{255,255,255,0},{192,168,1,1},{192,168,1,10},false};

#define CHECK(X) \
	do \
	{ \
		s_Checks++; \
		if (!(X)) \
		{ \
			printf("FAIL line %d: %s\n", __LINE__, #X); \
			return 1; \
		} \
	} while (0)

static uint16_t R16(const uint8_t *p)
{
	return ((uint16_t)p[0] << 8) | p[1];
}

static uint32_t R32(const uint8_t *p)
{
	return ((uint32_t)R16(p) << 16) | R16(p + 2);
}

static void W16(uint8_t *p, uint16_t v)
{
	p[0] = (uint8_t)(v >> 8);
	p[1] = (uint8_t)v;
}

static void W32(uint8_t *p, uint32_t v)
{
	W16(p, (uint16_t)(v >> 16));
	W16(p + 2, (uint16_t)v);
}

static uint16_t Sum(const uint8_t *p, int Len, uint32_t Seed = 0)
{
	uint32_t sum = Seed;

	while (Len > 1)
	{
		sum += R16(p);
		p += 2;
		Len -= 2;
	}
	if (Len)
	{
		sum += (uint16_t)*p << 8;
	}
	while (sum >> 16)
	{
		sum = (sum & 65535) + (sum >> 16);
	}

	return (uint16_t)~sum;
}

static void Enqueue(const uint8_t *p, int Len)
{
	int tail = (s_Head + s_Count) % 32;

	if (s_Count < 32)
	{
		memcpy(s_Frames[tail], p, Len);
		s_Len[tail] = Len;
		s_Count++;
	}
}

static void IpHeader(uint8_t *p, int Len, int Proto)
{
	memset(p, 0, 34);
	memcpy(p, s_pActive->MacAddr, 6);
	memcpy(p + 6, s_Mac, 6);
	W16(p + 12, 0x0800);
	p[14] = 0x45;
	W16(p + 16, (uint16_t)(Len - 14));
	p[22] = 64;
	p[23] = (uint8_t)Proto;
	memcpy(p + 26, s_Ip, 4);
	memcpy(p + 30, s_Cfg.Addr, 4);
	W16(p + 24, Sum(p + 14, 20));
}

static void UdpReply(const uint8_t *p, int Len)
{
	uint8_t reply[1514];

	IpHeader(reply, Len, 17);
	W16(reply + 34, R16(p + 36));
	W16(reply + 36, R16(p + 34));
	W16(reply + 38, (uint16_t)(Len - 34));
	W16(reply + 40, 0);
	memcpy(reply + 42, p + 42, Len - 42);
	Enqueue(reply, Len);
}

static void TcpReply(const uint8_t *p, int Len, uint8_t Flags)
{
	uint8_t reply[1514] = {};
	int hdr = (p[46] >> 4) * 4;
	int data = Len - 34 - hdr;
	int copy = Flags == 0x18 ? data : 0;
	int tcpHdr = Flags == 0x12 ? 24 : 20;
	uint32_t ack = R32(p + 38) + (uint32_t)data + ((p[47] & 3) ? 1 : 0);
	uint32_t pseudo;

	IpHeader(reply, 34 + tcpHdr + copy, 6);
	W16(reply + 34, R16(p + 36));
	W16(reply + 36, R16(p + 34));
	W32(reply + 38, s_Seq);
	W32(reply + 42, ack);
	reply[46] = (uint8_t)((tcpHdr / 4) << 4);
	if (tcpHdr == 24)
	{
		reply[54] = 2;
		reply[55] = 4;
		W16(reply + 56, 1460);
	}
	reply[47] = Flags;
	W16(reply + 48, 8192);
	if (copy)
	{
		memcpy(reply + 34 + tcpHdr, p + 34 + hdr, copy);
	}
	pseudo = R16(reply + 26) + R16(reply + 28) + R16(reply + 30) + R16(reply + 32) + 6 + tcpHdr + copy;
	W16(reply + 50, Sum(reply + 34, tcpHdr + copy, pseudo));
	Enqueue(reply, 34 + tcpHdr + copy);
	s_Seq += (uint32_t)copy + ((Flags & 3) ? 1 : 0);
}

static void DnsReply(const uint8_t *p, int Len)
{
	uint8_t reply[1514] = {};
	int size = Len + 16;

	IpHeader(reply, size, 17);
	W16(reply + 34, 53);
	W16(reply + 36, R16(p + 34));
	W16(reply + 38, (uint16_t)(size - 34));
	memcpy(reply + 42, p + 42, Len - 42);
	W16(reply + 44, 0x8180);
	W16(reply + 48, 1);
	W16(reply + 50, 0);
	W16(reply + 52, 0);
	W16(reply + Len, 0xC00C);
	W16(reply + Len + 2, 1);
	W16(reply + Len + 4, 1);
	W32(reply + Len + 6, 60);
	W16(reply + Len + 10, 4);
	memcpy(reply + Len + 12, s_Ip, 4);
	Enqueue(reply, size);
}

static void DhcpReply(const uint8_t *p, int Len)
{
	uint8_t reply[400] = {};
	uint8_t options[] = {53,1,2,54,4,192,168,1,10,51,4,0,0,14,16,
		1,4,255,255,255,0,3,4,192,168,1,1,6,4,192,168,1,10,255};
	int type = 0;
	int size = 42 + 240 + sizeof(options);

	if (s_DropDhcp)
	{
		return;
	}
	W32(options + 11, s_DhcpLease);
	for (int i = 282; i < Len && p[i] != 255;)
	{
		if (p[i] == 0)
		{
			i++;
			continue;
		}
		if (i + 2 >= Len || i + 2 + p[i + 1] > Len)
		{
			break;
		}
		if (p[i] == 53 && p[i + 1] == 1)
		{
			type = p[i + 2];
		}
		i += p[i + 1] + 2;
	}
	if (type != 1 && type != 3)
	{
		return;
	}
	if (type == 1)
	{
		s_DhcpOffers++;
	}
	else
	{
		s_DhcpAcks++;
		options[2] = 5;
	}
	IpHeader(reply, size, 17);
	memset(reply, 255, 6);
	memset(reply + 30, 255, 4);
	W16(reply + 24, 0);
	W16(reply + 24, Sum(reply + 14, 20));
	W16(reply + 34, 67);
	W16(reply + 36, 68);
	W16(reply + 38, (uint16_t)(size - 34));
	reply[42] = 2;
	reply[43] = 1;
	reply[44] = 6;
	memcpy(reply + 46, p + 46, 4);
	memcpy(reply + 58, s_Cfg.Addr, 4);
	memcpy(reply + 62, s_Ip, 4);
	memcpy(reply + 70, p + 70, 16);
	W32(reply + 278, 0x63825363);
	memcpy(reply + 282, options, sizeof(options));
	Enqueue(reply, size);
}

// TCP clients at the packet peer, connecting to a listening socket.
typedef struct {
	uint16_t Port;
	uint16_t SrvPort;
	uint32_t Seq;
	uint32_t Ack;
	int SynAcks;
	int Fins;
	int Resets;
	int RxLen;
	bool bMute;			// Gone without a word
	uint8_t Rx[32768];
} Client_t;

static Client_t s_Clients[4];

static void ClientSend(Client_t *pCli, uint8_t Flags, const void *pData = nullptr, int Len = 0)
{
	uint8_t frame[1514] = {};
	int tcpHdr = (Flags & 2) ? 24 : 20;
	uint32_t pseudo;

	IpHeader(frame, 34 + tcpHdr + Len, 6);
	W16(frame + 34, pCli->Port);
	W16(frame + 36, pCli->SrvPort);
	W32(frame + 38, pCli->Seq);
	W32(frame + 42, pCli->Ack);
	frame[46] = (uint8_t)((tcpHdr / 4) << 4);
	frame[47] = Flags;
	W16(frame + 48, 8192);
	if (Flags & 2)
	{
		frame[54] = 2;
		frame[55] = 4;
		W16(frame + 56, 1460);
	}
	if (Len != 0)
	{
		memcpy(frame + 34 + tcpHdr, pData, Len);
	}
	pseudo = R16(frame + 26) + R16(frame + 28) + R16(frame + 30) + R16(frame + 32) + 6 + tcpHdr + Len;
	W16(frame + 50, Sum(frame + 34, tcpHdr + Len, pseudo));
	Enqueue(frame, 34 + tcpHdr + Len);
	pCli->Seq += (uint32_t)Len + ((Flags & 3) ? 1 : 0);
}

static Client_t *ClientFind(uint16_t Port)
{
	for (int i = 0; i < 4; i++)
	{
		if (s_Clients[i].Port == Port)
		{
			return &s_Clients[i];
		}
	}

	return nullptr;
}

static void ClientInput(Client_t *pCli, const uint8_t *p, int Len)
{
	uint8_t flags = p[47];
	uint32_t seq = R32(p + 38);
	int hdr = (p[46] >> 4) * 4;
	int data = Len - 34 - hdr;

	if (pCli->bMute)
	{
		return;
	}
	if (flags & 4)
	{
		pCli->Resets++;

		return;
	}
	if (flags & 2)
	{
		pCli->SynAcks++;
		pCli->Ack = seq + 1;
		ClientSend(pCli, 0x10);

		return;
	}
	if (data > 0 && seq == pCli->Ack && pCli->RxLen + data <= (int)sizeof(pCli->Rx))
	{
		memcpy(pCli->Rx + pCli->RxLen, p + 34 + hdr, data);
		pCli->RxLen += data;
		pCli->Ack += (uint32_t)data;
		ClientSend(pCli, 0x10);
	}
	if ((flags & 1) && seq + (uint32_t)data == pCli->Ack)
	{
		pCli->Fins++;
		pCli->Ack++;
		ClientSend(pCli, 0x11);
	}
}

static int FrameTx(DevIntrf_t *pDev, const uint8_t *p, int Len)
{
	if (pDev != &s_pActive->DevIntrf || Len < 14 || memcmp(p + 6, s_pActive->MacAddr, 6))
	{
		return 0;
	}
	if (R16(p + 12) == 0x0800 && p[23] == 6 && ClientFind(R16(p + 36)) != nullptr)
	{
		ClientInput(ClientFind(R16(p + 36)), p, Len);

		return Len;
	}
	if (R16(p + 12) == 0x0806 && R16(p + 20) == 1 && memcmp(p + 38, s_Ip, 4) == 0)
	{
		uint8_t reply[42];

		memcpy(reply, p, sizeof(reply));
		memcpy(reply, p + 6, 6);
		memcpy(reply + 6, s_Mac, 6);
		W16(reply + 20, 2);
		memcpy(reply + 22, s_Mac, 6);
		memcpy(reply + 28, s_Ip, 4);
		memcpy(reply + 32, p + 22, 6);
		memcpy(reply + 38, p + 28, 4);
		Enqueue(reply, sizeof(reply));
	}
	if (R16(p + 12) == 0x0800 && p[23] == 1 && Len == 46)
	{
		s_IcmpReply = p[34] == 0 && Sum(p + 34, 12) == 0 &&
			R16(p + 38) == 0x1234 && R16(p + 40) == 1 && memcmp(p + 42, "ping", 4) == 0;
	}
	if (R16(p + 12) == 0x0800 && p[23] == 17 && R16(p + 36) == 2469)
	{
		UdpReply(p, Len);
	}
	if (R16(p + 12) == 0x0800 && p[23] == 17 && R16(p + 36) == 53)
	{
		memcpy(s_DnsQuery, p, Len);
		s_DnsLen = Len;
		if (s_DropDns == false)
		{
			DnsReply(p, Len);
		}
	}
	if (R16(p + 12) == 0x0800 && p[23] == 17 && R16(p + 36) == 67)
	{
		DhcpReply(p, Len);
	}
	if (R16(p + 12) == 0x0800 && p[23] == 6)
	{
		if (p[47] & 4)
		{
			s_Resets++;
		}
		else if ((p[47] & 2) && s_DropSyn == false)
		{
			s_Seq = 10000;
			TcpReply(p, Len, 0x12);
		}
		else if (p[47] & 1)
		{
			TcpReply(p, Len, 0x11);
		}
		else if (Len > 34 + (p[46] >> 4) * 4)
		{
			s_TcpBytes += Len - 34 - (p[46] >> 4) * 4;
			TcpReply(p, Len, 0x18);
		}
	}

	return Len;
}

static int FrameRx(DevIntrf_t *pDev, uint8_t *p, int Len)
{
	int n;

	if (pDev != &s_pActive->DevIntrf || s_Count == 0)
	{
		return 0;
	}
	n = s_Len[s_Head];
	if (n > Len)
	{
		return 0;
	}
	memcpy(p, s_Frames[s_Head], n);
	s_Head = (s_Head + 1) % 32;
	s_Count--;

	return n;
}

static bool Start(DevIntrf_t *, uint32_t)
{
	return true;
}

static void Stop(DevIntrf_t *)
{
}

static void *Handle(DevIntrf_t *pDev)
{
	return pDev->pDevData != nullptr ? &s_HardwareContext : nullptr;
}

static uint32_t Rate(DevIntrf_t *pDev)
{
	// An associated radio can have no current rate, or a stale rate after loss.
	if (pDev->Type == DEVINTRF_TYPE_WIFI)
	{
		return s_Link ? 0 : 54000000;
	}
	return s_Link ? 100000000 : 0;
}

static bool LinkUp(NetIntrfDev_t *)
{
	return s_Link;
}

static void PollLink(NetIntrfDev_t *)
{
	s_Polls++;
}

static uint64_t Tick(TimerDev_t *)
{
	return g_NetTestMs;
}

static int Triggers(TimerDev_t *)
{
	return 2;
}

static uint64_t Trigger(TimerDev_t *, int, uint64_t Period, TIMER_TRIG_TYPE, TimerTrigEvtHandler_t Handler, void *)
{
	s_TimerHandler = Handler;

	return s_FailTrigger ? 0 : Period;
}

static void TriggerOff(TimerDev_t *, int)
{
	s_TimerHandler = nullptr;
}

bool AppEvtHandlerQue(uint32_t, void *, AppEvtHandler_t Handler)
{
	if (s_FullQueue)
	{
		return false;
	}
	s_Queued = Handler;

	return true;
}

static int Event(DevIntrf_t *, DEVINTRF_EVT, uint8_t *, int)
{
	s_Events++;
	if (s_InSocketCall)
	{
		s_NestedEvents++;
	}

	return 0;
}

static int ReceiveEvent(DevIntrf_t *pDev, DEVINTRF_EVT Evt, uint8_t *, int)
{
	Event(pDev, Evt, nullptr, 0);
	if (Evt == DEVINTRF_EVT_RX_DATA)
	{
		s_CallbackBytes += DeviceIntrfRx(pDev, 0, s_CallbackData + s_CallbackBytes,
			sizeof(s_CallbackData) - s_CallbackBytes);
	}

	return 0;
}

static void Pump(int Count = 10)
{
	for (int i = 0; i < Count; i++)
	{
		g_NetTestMs += 10;
		IpProcess();
	}
}

// A client connecting to the port, with its three way handshake
static Client_t *ClientOpen(int Idx, uint16_t Port, uint16_t SrvPort)
{
	Client_t *cli = &s_Clients[Idx];

	memset(cli, 0, sizeof(*cli));
	cli->Port = Port;
	cli->SrvPort = SrvPort;
	cli->Seq = 70000U + Port;
	ClientSend(cli, 2);
	Pump(2);

	return cli;
}

static int TestListen()
{
	SockIntrfDev_t srv[4] = {};
	SockIntrfDev_t other = {};
	SockIntrfCfg_t cfg = {SOCKINTRF_PROTO_TCP, nullptr, 0, 8080, 0, false, 1, Event};
	uint8_t rx[4096];
	uint8_t tx[4096];
	Client_t *cli;
	Client_t *cli2;

	// Before the network service runs
	CHECK(!SockIntrfListen(&srv[0], &cfg));
	CHECK(IpInit(&s_Cfg, &s_Lan, &s_Timer, 0));
	Pump();

	cfg.Proto = SOCKINTRF_PROTO_UDP;
	CHECK(!SockIntrfListen(&srv[0], &cfg));
	cfg.Proto = SOCKINTRF_PROTO_TLS;
	CHECK(!SockIntrfListen(&srv[0], &cfg));
	cfg.Proto = SOCKINTRF_PROTO_TCP;
	cfg.LocalPort = 0;
	CHECK(!SockIntrfListen(&srv[0], &cfg));
	cfg.LocalPort = 8080;
	CHECK(!SockIntrfListen(nullptr, &cfg));
	CHECK(!SockIntrfListen(&srv[0], nullptr));
	CHECK(SockIntrfListen(&srv[0], &cfg));
	CHECK(SockIntrfListening(&srv[0]) && !SockIntrfConnected(&srv[0]));
	CHECK(SockIntrfRx(&srv[0], rx, sizeof(rx)) == 0);
	CHECK(SockIntrfTx(&srv[0], (const uint8_t *)"x", 1) == 0);
	SockIntrfClose(&srv[0]);
	CHECK(!SockIntrfListening(&srv[0]) && srv[0].Hdl == -1);
	CHECK(SockIntrfListen(&srv[0], &cfg));

	// A port nobody listens on is refused
	cli = ClientOpen(0, 41000, 8081);
	CHECK(cli->Resets == 1 && cli->SynAcks == 0);

	// A peer connects, data both ways, then the server closes
	cli = ClientOpen(0, 41001, 8080);
	CHECK(cli->SynAcks == 1 && cli->Resets == 0);
	Pump(2);
	CHECK(!SockIntrfListening(&srv[0]) && SockIntrfConnected(&srv[0]));
	CHECK(s_Events > 0);
	ClientSend(cli, 0x18, "hello", 5);
	Pump(2);
	CHECK(SockIntrfRx(&srv[0], rx, sizeof(rx)) == 5 && memcmp(rx, "hello", 5) == 0);
	for (int i = 0; i < (int)sizeof(tx); i++)
	{
		tx[i] = (uint8_t)(i * 13);
	}
	CHECK(SockIntrfTx(&srv[0], tx, sizeof(tx)) == (int)sizeof(tx));
	Pump(5);
	CHECK(cli->RxLen == (int)sizeof(tx) && memcmp(cli->Rx, tx, sizeof(tx)) == 0);
	SockIntrfClose(&srv[0]);
	CHECK(!SockIntrfConnected(&srv[0]) && !SockIntrfListening(&srv[0]));
	Pump(2);
	CHECK(cli->Fins == 1 && cli->Resets == 0);
	Pump(2);
	CHECK(cli->Resets == 0);

	// Many connections in turn on the same socket. TIME_WAIT must not use up the
	// connection pool, and the port stays open.
	for (int i = 0; i < 40; i++)
	{
		CHECK(SockIntrfListen(&srv[0], &cfg));
		cli = ClientOpen(0, (uint16_t)(42000 + i), 8080);
		CHECK(cli->SynAcks == 1);
		Pump(2);
		CHECK(SockIntrfConnected(&srv[0]));
		ClientSend(cli, 0x18, "ping", 4);
		Pump(2);
		CHECK(SockIntrfRx(&srv[0], rx, sizeof(rx)) == 4);
		CHECK(SockIntrfTx(&srv[0], (const uint8_t *)"pong", 4) == 4);
		Pump(2);
		CHECK(cli->RxLen == 4);
		SockIntrfClose(&srv[0]);
		Pump(2);
		CHECK(cli->Fins == 1 && cli->Resets == 0);
	}

	// Two sockets on one port take one peer each. A third peer gets no answer, not
	// a reset, and gets in with its next attempt once a socket is free.
	CHECK(SockIntrfListen(&srv[0], &cfg));
	CHECK(SockIntrfListen(&srv[1], &cfg));
	cli = ClientOpen(0, 43001, 8080);
	cli2 = ClientOpen(1, 43002, 8080);
	Pump(2);
	CHECK(cli->SynAcks == 1 && cli2->SynAcks == 1);
	CHECK(SockIntrfConnected(&srv[0]) && SockIntrfConnected(&srv[1]));
	Client_t *cli3 = ClientOpen(2, 43003, 8080);

	CHECK(cli3->SynAcks == 0 && cli3->Resets == 0);
	ClientSend(cli, 0x18, "one", 3);
	ClientSend(cli2, 0x18, "two", 3);
	Pump(2);
	CHECK(SockIntrfRx(&srv[0], rx, sizeof(rx)) == 3 && memcmp(rx, "one", 3) == 0);
	CHECK(SockIntrfRx(&srv[1], rx, sizeof(rx)) == 3 && memcmp(rx, "two", 3) == 0);
	SockIntrfClose(&srv[0]);
	CHECK(SockIntrfListen(&srv[0], &cfg));
	Pump(2);
	CHECK(cli->Fins == 1);
	cli3->Seq--;
	ClientSend(cli3, 2);
	Pump(2);
	CHECK(cli3->SynAcks == 1 && cli3->Resets == 0);
	Pump(2);
	CHECK(SockIntrfConnected(&srv[0]));
	SockIntrfClose(&srv[0]);
	SockIntrfClose(&srv[1]);
	Pump(4);
	memset(s_Clients, 0, sizeof(s_Clients));

	// One socket closed and listening again before the stack runs: the port stays
	// open with the backlog back to what it was.
	CHECK(SockIntrfListen(&srv[0], &cfg));
	for (int i = 0; i < 3; i++)
	{
		cli = ClientOpen(0, (uint16_t)(44000 + i), 8080);
		CHECK(cli->SynAcks == 1 && cli->Resets == 0);
		Pump(2);
		CHECK(SockIntrfListen(&srv[0], &cfg));
		Pump(2);
		CHECK(cli->Fins == 1 && cli->Resets == 0);
	}

	// Data arriving with the handshake ACK, and the peer leaving before the
	// application looks: the socket is no longer listening and not connected.
	cli = ClientOpen(0, 44100, 8080);
	ClientSend(cli, 0x18, "fast", 4);
	ClientSend(cli, 0x11);
	Pump(3);
	CHECK(!SockIntrfListening(&srv[0]) && !SockIntrfConnected(&srv[0]));
	CHECK(SockIntrfRx(&srv[0], rx, sizeof(rx)) == 4 && memcmp(rx, "fast", 4) == 0);
	CHECK(SockIntrfTx(&srv[0], (const uint8_t *)"late", 4) == 0);
	SockIntrfClose(&srv[0]);
	Pump(2);

	// A reset from the peer frees the place in the backlog
	CHECK(SockIntrfListen(&srv[0], &cfg));
	cli = ClientOpen(0, 44200, 8080);
	Pump(2);
	CHECK(SockIntrfConnected(&srv[0]));
	ClientSend(cli, 0x14);
	Pump(2);
	CHECK(!SockIntrfConnected(&srv[0]) && !SockIntrfListening(&srv[0]));
	CHECK(SockIntrfListen(&srv[0], &cfg));
	cli = ClientOpen(0, 44201, 8080);
	CHECK(cli->SynAcks == 1 && cli->Resets == 0);
	Pump(2);
	CHECK(SockIntrfConnected(&srv[0]));

	// Unread data at close resets the peer. Read first and it does not.
	ClientSend(cli, 0x18, "unread", 6);
	Pump(2);
	SockIntrfClose(&srv[0]);
	Pump(2);
	CHECK(cli->Resets == 1);
	CHECK(SockIntrfListen(&srv[0], &cfg));
	cli = ClientOpen(0, 44202, 8080);
	Pump(2);
	ClientSend(cli, 0x18, "read", 4);
	Pump(2);
	CHECK(SockIntrfRx(&srv[0], rx, sizeof(rx)) == 4);
	SockIntrfClose(&srv[0]);
	Pump(2);
	CHECK(cli->Resets == 0 && cli->Fins == 1);

	// Peers gone without answering the close do not stop the next one getting in
	for (int i = 0; i < 4; i++)
	{
		CHECK(SockIntrfListen(&srv[0], &cfg));
		cli = ClientOpen(0, (uint16_t)(44250 + i), 8080);
		CHECK(cli->SynAcks == 1 && cli->Resets == 0);
		Pump(2);
		CHECK(SockIntrfConnected(&srv[0]));
		cli->bMute = true;
		SockIntrfClose(&srv[0]);
		Pump(2);
	}

	// A socket only waiting sees nothing of the link going down
	CHECK(SockIntrfListen(&srv[0], &cfg));
	int events = s_Events;

	s_Link = false;
	Pump(30);
	CHECK(s_Events == events && SockIntrfListening(&srv[0]));
	s_Link = true;
	Pump(30);
	CHECK(IpReady() && s_Events == events && SockIntrfListening(&srv[0]));

	// The link going down ends a connection and leaves a waiting socket waiting
	CHECK(SockIntrfListen(&srv[0], &cfg));
	CHECK(SockIntrfListen(&srv[1], &cfg));
	cli = ClientOpen(0, 44300, 8080);
	Pump(2);
	CHECK(SockIntrfConnected(&srv[0]) && SockIntrfListening(&srv[1]));
	s_Link = false;
	Pump(30);
	CHECK(!IpReady());
	CHECK(!SockIntrfConnected(&srv[0]) && !SockIntrfListening(&srv[0]));
	CHECK(!SockIntrfConnected(&srv[1]) && SockIntrfListening(&srv[1]));
	CHECK(SockIntrfRx(&srv[0], rx, sizeof(rx)) == 0);
	CHECK(SockIntrfListen(&srv[0], &cfg));
	s_Link = true;
	Pump(30);
	CHECK(IpReady());
	CHECK(SockIntrfListening(&srv[0]) && SockIntrfListening(&srv[1]));
	cli = ClientOpen(0, 44301, 8080);
	CHECK(cli->SynAcks == 1);
	Pump(2);
	CHECK(SockIntrfConnected(&srv[0]) || SockIntrfConnected(&srv[1]));
	SockIntrfClose(&srv[0]);
	SockIntrfClose(&srv[1]);
	Pump(2);

	// A client socket and listening sockets together, and the limit on sockets
	cfg.pHost = "192.168.1.10";
	cfg.Port = 2469;
	cfg.LocalPort = 0;
	CHECK(SockIntrfInit(&other, &cfg));
	cfg.LocalPort = 8080;
	CHECK(SockIntrfListen(&srv[0], &cfg));
	CHECK(SockIntrfListen(&srv[1], &cfg));
	CHECK(SockIntrfListen(&srv[2], &cfg));
	CHECK(!SockIntrfListen(&srv[3], &cfg));
	CHECK(srv[3].Hdl == -1 && !SockIntrfListening(&srv[3]));
	SockIntrfClose(&other);
	SockIntrfClose(&srv[1]);
	SockIntrfClose(&srv[2]);

	// Two ports at once. A third takes the entry of a port no longer in use.
	cfg.LocalPort = 8081;
	CHECK(SockIntrfListen(&srv[1], &cfg));
	cfg.LocalPort = 8082;
	CHECK(!SockIntrfListen(&srv[2], &cfg));
	CHECK(srv[2].Hdl == -1);
	cli = ClientOpen(0, 44400, 8081);
	CHECK(cli->SynAcks == 1);
	Pump(2);
	CHECK(SockIntrfConnected(&srv[1]));
	SockIntrfClose(&srv[1]);
	Pump(2);
	CHECK(SockIntrfListen(&srv[2], &cfg));
	cli = ClientOpen(0, 44401, 8082);
	CHECK(cli->SynAcks == 1);
	Pump(2);
	CHECK(SockIntrfConnected(&srv[2]));
	cli = ClientOpen(1, 44402, 8080);
	CHECK(cli->SynAcks == 1);
	Pump(2);
	CHECK(SockIntrfConnected(&srv[0]));

	// IpClose ends it all, and the same port opens again after IpInit
	IpClose();
	CHECK(!SockIntrfConnected(&srv[0]) && !SockIntrfConnected(&srv[2]));
	CHECK(srv[0].Hdl == -1 && srv[2].Hdl == -1);
	CHECK(!SockIntrfListen(&srv[0], &cfg));
	CHECK(IpInit(&s_Cfg, &s_Lan, &s_Timer, 0));
	Pump();
	cfg.LocalPort = 8090;
	CHECK(SockIntrfListen(&srv[0], &cfg));
	cli = ClientOpen(0, 44500, 8090);
	CHECK(cli->SynAcks == 1);
	Pump(2);
	CHECK(SockIntrfConnected(&srv[0]));
	IpClose();
	memset(s_Clients, 0, sizeof(s_Clients));

	return 0;
}

static void InitFrames(NetIntrfDev_t *pDev, DEVINTRF_TYPE Type)
{
	memcpy(pDev->MacAddr, "\x02\x00\x00\x00\x00\x01", 6);
	pDev->DevIntrf.Type = Type;
	pDev->DevIntrf.GetHandle = Handle;
	pDev->DevIntrf.GetRate = Rate;
	pDev->DevIntrf.StartTx = Start;
	pDev->DevIntrf.StartRx = Start;
	pDev->DevIntrf.TxData = FrameTx;
	pDev->DevIntrf.RxData = FrameRx;
	pDev->DevIntrf.StopTx = Stop;
	pDev->DevIntrf.StopRx = Stop;
	pDev->DevIntrf.pDevData = pDev;
	pDev->DevIntrf.EvtCB = Event;
	pDev->LinkUp = LinkUp;
	pDev->PollLink = Type == DEVINTRF_TYPE_ETH ? PollLink : nullptr;
	atomic_flag_clear(&pDev->DevIntrf.bBusy);
}

int main(int Argc, char **Argv)
{
	bool wifi = Argc > 1 && strcmp(Argv[1], "wifi") == 0;
	NetIntrfDev_t other = {};
	int polls;
	SockIntrfDev_t udp = {};
	SockIntrfDev_t tcp = {};
	SockIntrfCfg_t cfg = {SOCKINTRF_PROTO_UDP, "192.168.1.10", 2469, 0, 0, false, 20, Event};
	uint8_t data[3000];
	uint8_t rx[3000];

	InitFrames(&s_Lan, wifi ? DEVINTRF_TYPE_WIFI : DEVINTRF_TYPE_ETH);
	s_Timer.Freq = 1000;
	s_Timer.GetTickCount = Tick;
	s_Timer.GetMaxTrigger = Triggers;
	s_Timer.EnableTrigger = Trigger;
	s_Timer.DisableTrigger = TriggerOff;
	CHECK(!IpInit(nullptr, &s_Lan, &s_Timer, 0));
	s_Lan.LinkUp = nullptr;
	CHECK(!IpInit(&s_Cfg, &s_Lan, &s_Timer, 0));
	s_Lan.LinkUp = LinkUp;
	s_Lan.DevIntrf.pDevData = nullptr;
	CHECK(!IpInit(&s_Cfg, &s_Lan, &s_Timer, 0));
	CHECK(s_Lan.DevIntrf.EvtCB == Event && !IpReady() && !SockIntrfReady());
	s_Lan.DevIntrf.pDevData = &s_Lan;
	s_FailTrigger = true;
	CHECK(!IpInit(&s_Cfg, &s_Lan, &s_Timer, 0));
	CHECK(s_Lan.DevIntrf.EvtCB == Event);
	s_FailTrigger = false;
	s_FullQueue = true;
	CHECK(IpInit(&s_Cfg, &s_Lan, &s_Timer, 0));
	CHECK(s_Queued == nullptr);
	s_FullQueue = false;
	IpCheckStatus();
	CHECK(s_Queued != nullptr);
	s_Queued(0, nullptr);
	s_Queued = nullptr;
	CHECK(IpReady() && SockIntrfReady());
	CHECK(IpAddress(rx) && memcmp(rx, s_Cfg.Addr, 4) == 0);
	uint8_t ping[46] = {};

	IpHeader(ping, sizeof(ping), 1);
	ping[34] = 8;
	W16(ping + 38, 0x1234);
	W16(ping + 40, 1);
	memcpy(ping + 42, "ping", 4);
	W16(ping + 36, Sum(ping + 34, 12));
	Enqueue(ping, sizeof(ping));
	Pump();
	CHECK(s_IcmpReply);
	CHECK(SockIntrfInit(&udp, &cfg));
	CHECK(udp.DevIntrf.Type == s_Lan.DevIntrf.Type);
	CHECK(SockIntrfTx(&udp, (const uint8_t *)"first", 5) == 5);
	Pump();
	CHECK(SockIntrfTx(&udp, (const uint8_t *)"second", 6) == 6);
	Pump();
	CHECK(SockIntrfRx(&udp, rx, 2) == 2 && memcmp(rx, "fi", 2) == 0);
	CHECK(SockIntrfRx(&udp, rx, sizeof(rx)) == 6 && memcmp(rx, "second", 6) == 0);
	CHECK(SockIntrfRx(&udp, rx, sizeof(rx)) == 0);
	CHECK(SockIntrfTx(&udp, data, 1473) == 0);
	CHECK(SockIntrfTx(&udp, (const uint8_t *)"again", 5) == 5);
	Pump();
	CHECK(SockIntrfRx(&udp, rx, sizeof(rx)) == 5);
	cfg.Proto = SOCKINTRF_PROTO_TLS;
	CHECK(!SockIntrfInit(&tcp, &cfg));
	cfg.Proto = SOCKINTRF_PROTO_TCP;
	CHECK(SockIntrfInit(&tcp, &cfg));
	for (int i = 0; i < (int)sizeof(data); i++)
	{
		data[i] = (uint8_t)(i * 37);
	}
	CHECK(SockIntrfTx(&tcp, data, sizeof(data)) == (int)sizeof(data));
	Pump();
	CHECK(s_TcpBytes == (int)sizeof(data));
	CHECK(SockIntrfRx(&tcp, rx, 17) == 17);
	CHECK(SockIntrfRx(&tcp, rx + 17, sizeof(rx) - 17) == (int)sizeof(rx) - 17);
	CHECK(memcmp(rx, data, sizeof(data)) == 0);
	SockIntrfClose(&tcp);
	s_DropSyn = true;
	CHECK(!SockIntrfInit(&tcp, &cfg));
	s_DropSyn = false;
	CHECK(SockIntrfInit(&tcp, &cfg));
	CHECK(SockIntrfTx(&udp, (const uint8_t *)"one", 3) == 3);
	Pump();
	CHECK(SockIntrfTx(&udp, (const uint8_t *)"two", 3) == 3);
	Pump();
	s_Link = false;
	Pump(30);
	CHECK(!IpReady() && !SockIntrfReady() && !SockIntrfConnected(&tcp) && !SockIntrfConnected(&udp));
	CHECK(SockIntrfRx(&udp, rx, sizeof(rx)) == 3 && memcmp(rx, "one", 3) == 0);
	CHECK(SockIntrfRx(&udp, rx, sizeof(rx)) == 3 && memcmp(rx, "two", 3) == 0);
	s_Link = true;
	Pump(30);
	CHECK(IpReady());
	SockIntrfClose(&tcp);
	SockIntrfClose(&udp);
	IpClose();
	CHECK(!IpReady());
	CHECK(s_TimerHandler == nullptr);
	CHECK(IpInit(&s_Cfg, &s_Lan, &s_Timer, 0));
	Pump();
	CHECK(SockIntrfInit(&tcp, &cfg));
	SockIntrfClose(&tcp);
	IpClose();
	// DHCP negotiates an address through the independent packet peer.
	IpCfg_t dynamic = s_Cfg;

	dynamic.bDhcp = true;
	CHECK(IpInit(&dynamic, &s_Lan, &s_Timer, 0));
	CHECK(!IpReady());
	Pump(2000);
	CHECK(s_DhcpOffers > 0 && s_DhcpAcks > 0);
	CHECK(IpReady() && IpAddress(rx) && memcmp(rx, s_Cfg.Addr, 4) == 0);
	cfg.Proto = SOCKINTRF_PROTO_UDP;
	cfg.pHost = "echo.test";
	CHECK(SockIntrfInit(&udp, &cfg));
	CHECK(SockIntrfTx(&udp, (const uint8_t *)"dns", 3) == 3);
	Pump();
	CHECK(SockIntrfRx(&udp, rx, sizeof(rx)) == 3 && memcmp(rx, "dns", 3) == 0);
	SockIntrfClose(&udp);

	// A late DNS answer must not modify a replacement socket in the slot.
	s_DropDns = true;
	cfg.pHost = "late.test";
	CHECK(!SockIntrfInit(&udp, &cfg));
	CHECK(s_DnsLen > 0);
	cfg.pHost = "192.168.1.10";
	CHECK(SockIntrfInit(&udp, &cfg));
	DnsReply(s_DnsQuery, s_DnsLen);
	Pump();
	CHECK(SockIntrfConnected(&udp));
	CHECK(SockIntrfTx(&udp, (const uint8_t *)"late", 4) == 4);
	Pump();
	CHECK(SockIntrfRx(&udp, rx, sizeof(rx)) == 4 && memcmp(rx, "late", 4) == 0);
	SockIntrfClose(&udp);
	IpClose();

	// Filling the TCP send window makes the next send service incoming
	// ACKs and data while DeviceIntrf still owns the transfer lock.
	CHECK(IpInit(&s_Cfg, &s_Lan, &s_Timer, 0));
	Pump();
	cfg.Proto = SOCKINTRF_PROTO_TCP;
	cfg.EvtCB = ReceiveEvent;
	CHECK(SockIntrfInit(&tcp, &cfg));
	uint8_t burst[5840];

	for (int i = 0; i < (int)sizeof(burst); i++)
	{
		burst[i] = (uint8_t)(i * 13);
	}
	CHECK(SockIntrfTx(&tcp, burst, sizeof(burst)) == (int)sizeof(burst));
	s_InSocketCall = true;
	CHECK(SockIntrfTx(&tcp, (const uint8_t *)"tail", 4) == 4);
	s_InSocketCall = false;
	CHECK(s_NestedEvents == 0);
	Pump(100);
	CHECK(s_CallbackBytes == (int)sizeof(burst));
	CHECK(memcmp(s_CallbackData, burst, sizeof(burst)) == 0);
	SockIntrfClose(&tcp);
	IpClose();

	// Lease expiry must disconnect UDP even when the physical link stays up.
	s_DhcpLease = 120;
	CHECK(IpInit(&dynamic, &s_Lan, &s_Timer, 0));
	Pump(2000);
	CHECK(IpReady());
	cfg.Proto = SOCKINTRF_PROTO_UDP;
	cfg.EvtCB = Event;
	CHECK(SockIntrfInit(&udp, &cfg));
	CHECK(SockIntrfTx(&udp, (const uint8_t *)"held", 4) == 4);
	Pump();
	s_DropDhcp = true;
	Pump(20000);
	CHECK(!IpReady());
	CHECK(!SockIntrfConnected(&udp));
	CHECK(SockIntrfRx(&udp, rx, sizeof(rx)) == 4 && memcmp(rx, "held", 4) == 0);
	CHECK(SockIntrfTx(&udp, data, 1) == 0);
	s_DropDhcp = false;
	for (int i = 0; i < 12000 && IpReady() == false; i++)
	{
		Pump(1);
	}
	CHECK(IpReady());
	CHECK(SockIntrfInit(&udp, &cfg));
	CHECK(SockIntrfTx(&udp, (const uint8_t *)"renewed", 7) == 7);
	Pump();
	CHECK(SockIntrfRx(&udp, rx, sizeof(rx)) == 7 && memcmp(rx, "renewed", 7) == 0);

	// DNS and TCP connection waits also defer application notifications.
	CHECK(SockIntrfTx(&udp, (const uint8_t *)"during dns", 10) == 10);
	s_DropDns = false;
	cfg.Proto = SOCKINTRF_PROTO_TCP;
	cfg.pHost = "deferred.test";
	int events = s_Events;

	s_InSocketCall = true;
	CHECK(SockIntrfInit(&tcp, &cfg));
	s_InSocketCall = false;
	CHECK(s_NestedEvents == 0 && s_Events == events);
	Pump();
	CHECK(s_Events > events);
	CHECK(SockIntrfRx(&udp, rx, sizeof(rx)) == 10 && memcmp(rx, "during dns", 10) == 0);
	SockIntrfClose(&tcp);
	CHECK(SockIntrfTx(&udp, (const uint8_t *)"during connect", 14) == 14);
	cfg.pHost = "192.168.1.10";
	events = s_Events;
	s_InSocketCall = true;
	CHECK(SockIntrfInit(&tcp, &cfg));
	s_InSocketCall = false;
	CHECK(s_NestedEvents == 0 && s_Events == events);
	Pump();
	CHECK(s_Events > events);
	CHECK(SockIntrfRx(&udp, rx, sizeof(rx)) == 14 && memcmp(rx, "during connect", 14) == 0);
	SockIntrfClose(&tcp);
	SockIntrfClose(&udp);
	IpClose();
	CHECK(s_Events > 0);
	if (TestListen() != 0)
	{
		return 1;
	}
	CHECK(s_Lan.DevIntrf.EvtCB == Event);
	CHECK(wifi ? s_Polls == 0 : s_Polls > 0);

	// Reuse the IP service with the other frame provider in the same process.
	InitFrames(&other, wifi ? DEVINTRF_TYPE_ETH : DEVINTRF_TYPE_WIFI);
	other.MacAddr[5] = 3;
	s_pActive = &other;
	s_Link = true;
	CHECK(IpInit(&s_Cfg, &other, &s_Timer, 0));
	CHECK(s_Queued != nullptr);
	s_Queued(0, nullptr);
	s_Queued = nullptr;
	CHECK(IpReady());
	cfg.Proto = SOCKINTRF_PROTO_UDP;
	CHECK(SockIntrfInit(&udp, &cfg));
	CHECK(udp.DevIntrf.Type == other.DevIntrf.Type);
	CHECK(SockIntrfTx(&udp, (const uint8_t *)"switch", 6) == 6);
	Pump();
	CHECK(SockIntrfRx(&udp, rx, sizeof(rx)) == 6 && memcmp(rx, "switch", 6) == 0);
	CHECK(s_Queued == nullptr);
	polls = s_Polls;
	s_Link = false;
	other.DevIntrf.EvtCB(&other.DevIntrf, DEVINTRF_EVT_STATECHG, nullptr, 0);
	CHECK(s_Queued != nullptr);
	s_Queued(0, nullptr);
	s_Queued = nullptr;
	CHECK(!IpReady() && !SockIntrfConnected(&udp));
	CHECK(s_Polls == polls);
	IpClose();
	CHECK(other.DevIntrf.EvtCB == Event);
	CHECK(s_Lan.DevIntrf.EvtCB == Event);
	printf("Real lwIP packet tests: %d checks PASS\n", s_Checks);

	return 0;
}
