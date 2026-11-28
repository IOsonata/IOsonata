// UART mode selection and FIFO/DMA lifecycle model; not serial-line timing.
#include <cassert>
#include <cstdio>
#include <cstring>
#include <initializer_list>
#include "coredev/uart.h"
#include "coredev/iopincfg.h"
#include "coredev/interrupt.h"
#include "coredev/shared_intrf.h"
#define _UINT32_(x) ((uint32_t)(x))
#define _UINT16_(x) ((uint32_t)(x))
#define _UINT8_(x) ((uint32_t)(x))
#define __I volatile
#define __O volatile
#define __IO volatile
#include "component/sercom.h"
#include "component/dmac.h"
#include "component/pm.h"
static pm_registers_t s_Pm;
#define PM_REGS (&s_Pm)
#define SAMD_SERCOM_CNT 3
SharedIntrf_t g_SharedIntrf[SAMD_SERCOM_CNT];
#define SAMD_GCLK_MAIN 0
#define SAMD_DMAC_COUNT_MAX 65535
#define SAMD_DMAC_TRIG_SERCOM_TX(n) (2 + 2 * (n))
typedef int IRQn_Type;
typedef void (*SamdDmacHandler_t)(int, uint32_t, void *);
static sercom_registers_t s_Regs[3];
static IrqHandler_t s_Handler;
static SamdDmacHandler_t s_DmaHandler;
static void *s_DmaCtx;
static bool s_Channel;
static bool s_Busy;
static unsigned s_Opens;
static unsigned s_Closes;
static unsigned s_Starts;
static const IOPinCfg_t s_Pins[] = {{0, 3}, {0, 2}};
static uint32_t s_Fref = 48000000;
static void NVIC_DisableIRQ(int);
static void NVIC_EnableIRQ(int);
static void NVIC_ClearPendingIRQ(int);
static void NVIC_SetPriority(int, uint32_t);
static int SamdSercomIrq(int);
static uint32_t SamdIrqPrio(int);
static bool SamdSercomOwned(int, const DevIntrf_t *);
static bool SamdSercomClockEnable(int);
static void SamdSercomClockDisable(int);
static sercom_registers_t *SamdSercomGetReg(int);
static int SamdSercomPad(int, const IOPinCfg_t *);
static uint32_t SystemPeriphClockGet(int);
static int SamdDmacOpen(int, SamdDmacHandler_t, void *, int);
static void SamdDmacClose(int);
static uint32_t SamdDmacStop(int);
static bool SamdDmacBusy(int);
static void SamdDmacStart(int, const volatile void *, bool, volatile void *, bool, uint32_t);
#include "uart_driver.h"

static void NVIC_DisableIRQ(int) {}
static void NVIC_EnableIRQ(int) {}
static void NVIC_ClearPendingIRQ(int) {}
static void NVIC_SetPriority(int, uint32_t) {}
static int SamdSercomIrq(int DevNo) { return DevNo; }
static uint32_t SamdIrqPrio(int Prio) { return Prio > 3 ? 3 : Prio; }
static bool SamdSercomOwned(int, const DevIntrf_t *) { return false; }
static bool SamdSercomClockEnable(int DevNo)
{
	PM_REGS->PM_APBCMASK = PM_REGS->PM_APBCMASK | (PM_APBCMASK_SERCOM0_Msk << DevNo);
	return true;
}
static void SamdSercomClockDisable(int DevNo)
{
	PM_REGS->PM_APBCMASK = PM_REGS->PM_APBCMASK & ~(PM_APBCMASK_SERCOM0_Msk << DevNo);
}
static sercom_registers_t *SamdSercomGetReg(int DevNo) { return &s_Regs[DevNo]; }
static int SamdSercomPad(int, const IOPinCfg_t *pPin) { return pPin->PinNo; }
static uint32_t SystemPeriphClockGet(int) { return s_Fref; }
void IOPinConfig(int, int, int, IOPINDIR, IOPINRES, IOPINTYPE) {}
void IOPinDisable(int, int) {}
void SharedIntrfSetIrqHandler(int DevNo, DevIntrf_t *pIntrf, IrqHandler_t Handler)
{
	g_SharedIntrf[DevNo].pIntrf = pIntrf;
	g_SharedIntrf[DevNo].Handler = Handler;
	s_Handler = Handler;
}
static int SamdDmacOpen(int, SamdDmacHandler_t Handler, void *Ctx, int)
{
	assert(!s_Channel);
	s_Channel = true;
	s_DmaHandler = Handler;
	s_DmaCtx = Ctx;
	s_Opens++;
	return 0;
}
static void SamdDmacClose(int Chan)
{
	assert(Chan == 0 && s_Channel);
	s_Channel = false;
	s_Busy = false;
	s_Closes++;
}
static uint32_t SamdDmacStop(int Chan)
{
	assert(Chan == 0 && s_Channel);
	s_Busy = false;
	return 0;
}
static bool SamdDmacBusy(int Chan)
{
	assert(Chan == 0 && s_Channel);
	return s_Busy;
}
static void SamdDmacStart(int Chan, const volatile void *, bool, volatile void *, bool, uint32_t Count)
{
	assert(Chan == 0 && s_Channel && Count == 4);
	s_Busy = true;
	s_Starts++;
}
// Closest rate of the 5 SAMPR modes in 64-bit math, the selection the
// driver must give: BAUD, SAMPR and the rate
static uint32_t RefRate(uint32_t Fref, uint32_t Rate, uint32_t *pBaud, uint32_t *pSampr)
{
	static const uint8_t sampr[] = {0, 1, 2, 3, 4};
	static const uint8_t over[] = {16, 16, 8, 8, 3};
	uint32_t best = 0;
	uint32_t besterr = UINT32_MAX;

	for (unsigned i = 0; i < sizeof(sampr); i++)
	{
		uint64_t s = over[i];
		uint32_t baud;
		uint32_t rate;

		if (sampr[i] & 1U)
		{
			uint64_t div8 = ((uint64_t)Fref * 8U + (s * Rate) / 2U) / (s * Rate);

			div8 = div8 < 8U ? 8U : div8 > 8191U * 8U + 7U ? 8191U * 8U + 7U : div8;
			baud = (uint32_t)((div8 >> 3) | ((div8 & 7U) << 13));
			rate = (uint32_t)(((uint64_t)Fref * 8U + s * div8 / 2U) / (s * div8));
		}
		else
		{
			uint64_t n = ((uint64_t)65536U * s * Rate + Fref / 2U) / Fref;

			n = n > 65536U ? 65536U : n == 0U ? 1U : n;
			baud = (uint32_t)(65536U - n);
			rate = (uint32_t)(((uint64_t)Fref * n + 32768U * s) / (65536U * s));
		}
		uint32_t err = rate > Rate ? rate - Rate : Rate - rate;
		if (err < besterr)
		{
			besterr = err;
			best = rate;
			*pBaud = baud;
			*pSampr = sampr[i];
		}
	}

	return best;
}

// SetRate against RefRate over clock frequencies and rates
static void RateCheck(UARTDev_t *pUart, sercom_usart_int_registers_t *pReg)
{
	static const uint32_t frefs[] = {
		1000000, 3000000, 7999488, 8000000, 12000000, 16000000, 24000000,
		32768 * 1464, 47999999, 48000000, 1234567, 37748736
	};
	static const uint32_t rates[] = {
		1, 2, 300, 1200, 2400, 4800, 9600, 19200, 38400, 57600, 115200, 230400,
		250000, 460800, 500000, 921600, 1000000, 2000000, 3000000, 4000000,
		16000000, 48000000, 0x7FFFFFFF, 0xFFFFFFFF
	};
	uint32_t seed = 12345;
	unsigned count = 0;

	for (uint32_t fref : frefs)
	{
		uint32_t list[400];
		unsigned n = 0;

		for (uint32_t rate : rates)
		{
			list[n++] = rate;
		}
		for (uint32_t d : {1U, 2U, 3U, 8U, 16U, 24U, 48U})
		{
			list[n++] = fref / d - 1;
			list[n++] = fref / d;
			list[n++] = fref / d + 1;
		}
		list[n++] = fref - 1;
		list[n++] = fref;
		list[n++] = fref + 1;
		for (double r = 1.0; r < 2.0 * fref && n < 300; r *= 1.07)
		{
			list[n++] = (uint32_t)r;
		}
		while (n < 400)
		{
			seed = seed * 1103515245U + 12345U;
			list[n++] = 1U + (seed >> 1) % (2U * fref);
		}

		s_Fref = fref;
		for (unsigned i = 0; i < n; i++)
		{
			uint32_t baud = 0;
			uint32_t sampr = 0;
			uint32_t want = RefRate(fref, list[i], &baud, &sampr);
			uint32_t got = pUart->DevIntrf.SetRate(&pUart->DevIntrf, list[i]);

			if (got != want || pReg->SERCOM_BAUD != baud ||
				((pReg->SERCOM_CTRLA & SERCOM_USART_INT_CTRLA_SAMPR_Msk) >> SERCOM_USART_INT_CTRLA_SAMPR_Pos) != sampr)
			{
				printf("fref %u rate %u: got %u BAUD %u SAMPR %u, want %u BAUD %u SAMPR %u\n",
					(unsigned)fref, (unsigned)list[i], (unsigned)got, (unsigned)pReg->SERCOM_BAUD,
					(unsigned)((pReg->SERCOM_CTRLA & SERCOM_USART_INT_CTRLA_SAMPR_Msk) >> SERCOM_USART_INT_CTRLA_SAMPR_Pos),
					(unsigned)want, (unsigned)baud, (unsigned)sampr);
				assert(false);
			}
			count++;
		}
	}
	s_Fref = 48000000;
	printf("SAMD UART rate: %u rates match the 64-bit selection\n", count);
}

int main()
{
	UARTDev_t uart = {};
	UARTCfg_t cfg = {
		.DevNo = 2, .pIOPinMap = s_Pins, .NbIOPins = 2, .Rate = 1000000,
		.DataBits = 8, .Parity = UART_PARITY_NONE, .StopBits = 1,
		.FlowControl = UART_FLWCTRL_NONE, .IntPrio = 1, .bFifoBlocking = true
	};
	uint8_t data[] = {1, 2, 3, 4};
	uint8_t received[2];
	auto &reg = s_Regs[2].USART_INT;
	for (int mode : {3, 0, 2, 1})
	{
		cfg.bDMAMode = (mode & 2) != 0;
		cfg.bIntMode = (mode & 1) != 0;
		assert(UARTInit(&uart, &cfg));
		assert(s_Channel == cfg.bDMAMode);
		assert(s_SamdUartDev[2].pDmaOps == (cfg.bDMAMode ? &s_SamdUartDmaOps : nullptr));
		assert((s_SamdUartDev[2].Poll == nullptr) == cfg.bIntMode);
		assert(uart.Rate == 1000000);
		reg.SERCOM_INTFLAG = cfg.bDMAMode ? 0 : SERCOM_USART_INT_INTFLAG_DRE_Msk;
		assert(uart.DevIntrf.TxData(&uart.DevIntrf, data, sizeof(data)) == 4);
		if (cfg.bDMAMode)
		{
			assert(s_Busy);
			s_Busy = false;
			reg.SERCOM_INTFLAG = SERCOM_USART_INT_INTFLAG_DRE_Msk;
			if (cfg.bIntMode)
			{
				s_DmaHandler(0, DMAC_CHINTFLAG_TCMPL_Msk, s_DmaCtx);
			}
			else
			{
				assert(uart.DevIntrf.RxData(&uart.DevIntrf, received, 1) == 0);
			}
		}
		else if (cfg.bIntMode)
		{
			for (int i = 0; i < 4; i++)
			{
				s_Handler(2, &uart.DevIntrf);
			}
		}
		assert(CFifoUsed(uart.hTxFifo) == 0 && uart.bTxReady);
		assert(CFifoPutByte(uart.hRxFifo, 0x31));
		assert(CFifoPutByte(uart.hRxFifo, 0x32));
		assert(uart.DevIntrf.RxData(&uart.DevIntrf, received, 2) == 2);
		assert(received[0] == 0x31 && received[1] == 0x32);
		uart.DevIntrf.Disable(&uart.DevIntrf);
		uart.DevIntrf.Enable(&uart.DevIntrf);
		assert(CFifoUsed(uart.hTxFifo) == 0);
	}
	cfg.bDMAMode = true;
	assert(UARTInit(&uart, &cfg));
	uart.DevIntrf.PowerOff(&uart.DevIntrf);
	assert(!s_Channel);
	assert(uart.DevIntrf.TxData(&uart.DevIntrf, data, sizeof(data)) == 0);
	assert(s_Opens == s_Closes && s_Starts == 2);
	IOPinCfg_t txPins[] = {{0, -1}, {0, 0}};
	cfg.pIOPinMap = txPins;
	for (int mode : {0, 1, 2, 3})
	{
		cfg.bIntMode = (mode & 1) != 0;
		cfg.bDMAMode = (mode & 2) != 0;
		assert(UARTInit(&uart, &cfg));
		assert(uart.hRxFifo == nullptr && s_SamdUartDev[2].NbIOPins == 1);
		assert((reg.SERCOM_CTRLB & SERCOM_USART_INT_CTRLB_RXEN_Msk) == 0);
		assert(reg.SERCOM_CTRLB & SERCOM_USART_INT_CTRLB_TXEN_Msk);
		reg.SERCOM_INTFLAG = 0;
		assert(uart.DevIntrf.TxData(&uart.DevIntrf, data, sizeof(data)) == 4);
		reg.SERCOM_INTFLAG = SERCOM_USART_INT_INTFLAG_DRE_Msk;
		if (cfg.bDMAMode)
		{
			s_Busy = false;
			if (cfg.bIntMode)
			{
				s_DmaHandler(0, DMAC_CHINTFLAG_TCMPL_Msk, s_DmaCtx);
			}
		}
		else if (cfg.bIntMode)
		{
			for (int i = 0; i < 4; i++)
			{
				s_Handler(2, &uart.DevIntrf);
			}
		}
		assert(uart.DevIntrf.RxData(&uart.DevIntrf, received, 1) == 0);
		assert(CFifoUsed(uart.hTxFifo) == 0);
		uart.DevIntrf.Disable(&uart.DevIntrf);
		uart.DevIntrf.Enable(&uart.DevIntrf);
		assert((reg.SERCOM_CTRLB & SERCOM_USART_INT_CTRLB_RXEN_Msk) == 0);
		uart.DevIntrf.PowerOff(&uart.DevIntrf);
	}
	cfg.pIOPinMap = s_Pins;
	assert(UARTInit(&uart, &cfg));
	assert(uart.hRxFifo && (reg.SERCOM_CTRLB & SERCOM_USART_INT_CTRLB_RXEN_Msk));
	RateCheck(&uart, &reg);
	uart.DevIntrf.PowerOff(&uart.DevIntrf);
	puts("SAMD UART DMA/poll selection, FIFO transfers and lifecycle: PASS");
}
