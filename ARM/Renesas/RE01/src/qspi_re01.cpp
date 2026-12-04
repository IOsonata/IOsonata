// SPDX-License-Identifier: MIT
#include "qspi_re01.h"
#include "coredev/interrupt.h"
#include "coredev/system_core_clock.h"
#include "re01xxx.h"

// Direct mode keeps QSSL asserted from the command through the last data byte.
// Writing DCOM again ends that transaction. Ordinary NOR commands use one lane.
static SPIDev_t *s_pQspi;
static bool s_Selected;
static bool s_Enabled;
static bool s_Direct;

bool Re01QspiOwns(const SPIDev_t *pDev)
{
	return pDev && pDev == s_pQspi;
}

static void *GetHandle(DevIntrf_t *pDev)
{
	return s_pQspi && &s_pQspi->DevIntrf == pDev ? s_pQspi : nullptr;
}

static uint32_t GetRate(DevIntrf_t *pDev)
{
	return GetHandle(pDev) ? s_pQspi->Cfg.Rate : 0;
}

static uint32_t SetRate(DevIntrf_t *pDev, uint32_t Rate)
{
	uint32_t clock = SystemPeriphClockGet(0); // PCLKA
	uint32_t best = 0;
	uint32_t error = UINT32_MAX;
	unsigned code = 0;

	if (!GetHandle(pDev) || s_Selected || !clock)
	{
		return GetRate(pDev);
	}
	// Codes 0..16 divide by 2..18. Codes 17..31 divide by 20, 22, ... 48.
	for (unsigned i = clock > 48000000 ? 1 : 0; i <= 31; i++)
	{
		unsigned div = i <= 16 ? i + 2 : 2 * i - 14;
		uint32_t actual = clock / div;
		uint32_t diff = actual > Rate ? actual - Rate : Rate - actual;
		if (diff < error)
		{
			best = actual;
			error = diff;
			code = i;
		}
	}
	QSPI->SFMSKC = code;
	s_pQspi->Cfg.Rate = best;
	return best;
}

static bool Start(DevIntrf_t *pDev, uint32_t Cs)
{
	if (!GetHandle(pDev) || !s_Enabled || Cs != 0)
	{
		return false;
	}
	if (!s_Selected)
	{
		if (s_pQspi->Cfg.Phy == SPIPHY_NORMAL)
		{
			QSPI->SFMCMD = 1;
			s_Direct = true;
		}
		s_Selected = true;
	}
	return true;
}

static void Stop(DevIntrf_t *pDev)
{
	if (GetHandle(pDev) && s_Selected)
	{
		if (s_Direct)
		{
			QSPI->SFMCMD = 1;
			QSPI->SFMSPC_b.SFMSPI = 0;
			QSPI->SFMCMD = 0;
			s_Direct = false;
		}
		s_Selected = false;
	}
}

// A quad transfer clocks two nibbles per SFMCOM access. Send a serial
// command or address on D0 with D1..D3 released high for each clock.
static void SendD0(uint8_t Byte)
{
	for (int shift = 6; shift >= 0; shift -= 2)
	{
		unsigned pair = (Byte >> shift) & 3U;
		QSPI->SFMCOM = 0xeeU | ((pair & 2U) << 3) | (pair & 1U);
	}
}

static bool SendCommand(SPIDev_t *pDev, uint8_t Cmd, uint32_t Addr, uint8_t AddrLen,
						uint32_t DataLen, uint8_t DummyCycles)
{
	bool quadAddr = Cmd == 0x38 || Cmd == 0x3e;
	bool quad = quadAddr || Cmd == 0x6b || Cmd == 0x6c || Cmd == 0x32 || Cmd == 0x34;
	unsigned cyclesPerByte = quad ? 2 : 8;

	if (!Re01QspiOwns(pDev) || !s_Selected || s_Direct || AddrLen > 4 ||
		DummyCycles % cyclesPerByte)
	{
		return false;
	}
	QSPI->SFMSPC_b.SFMSPI = quad ? 2 : 0;
	QSPI->SFMCMD = 1;
	s_Direct = true;
	if (quad)
	{
		SendD0(Cmd);
	}
	else
	{
		QSPI->SFMCOM = Cmd;
	}
	for (int i = AddrLen; i > 0; i--)
	{
		uint8_t byte = (uint8_t)(Addr >> ((i - 1) * 8));
		if (quad && !quadAddr)
		{
			SendD0(byte);
		}
		else
		{
			QSPI->SFMCOM = byte;
		}
	}
	for (unsigned i = 0; i < DummyCycles; i += cyclesPerByte)
	{
		(void)QSPI->SFMCOM;
	}
	return true;
}

static int Tx(DevIntrf_t *pDev, const uint8_t *pData, int Len)
{
	if (!GetHandle(pDev) || !s_Direct || !pData || Len <= 0)
	{
		return 0;
	}
	for (int i = 0; i < Len; i++)
	{
		QSPI->SFMCOM = pData[i];
	}
	return Len;
}

static int Rx(DevIntrf_t *pDev, uint8_t *pData, int Len)
{
	if (!GetHandle(pDev) || !s_Direct || !pData || Len <= 0)
	{
		return 0;
	}
	for (int i = 0; i < Len; i++)
	{
		pData[i] = (uint8_t)QSPI->SFMCOM;
	}
	return Len;
}

static void Disable(DevIntrf_t *pDev)
{
	if (GetHandle(pDev))
	{
		Stop(pDev);
		s_Enabled = false;
	}
}

static void Enable(DevIntrf_t *pDev)
{
	if (GetHandle(pDev))
	{
		s_Enabled = true;
	}
}

static void PowerOff(DevIntrf_t *pDev)
{
	uint32_t state;
	if (!GetHandle(pDev))
	{
		return;
	}
	Disable(pDev);
	for (int i = 0; i < s_pQspi->Cfg.NbIOPins; i++)
	{
		const IOPinCfg_t &pin = s_pQspi->Cfg.pIOPinMap[i];
		IOPinDisable(pin.PortNo, pin.PinNo);
	}
	state = DisableInterrupt();
	MSTP->MSTPCRB |= MSTP_MSTPCRB_MSTPB6_Msk;
	s_pQspi = nullptr;
	pDev->pDevData = nullptr;
	pDev->EnCnt = 0;
	EnableInterrupt(state);
}

bool Re01QspiInit(SPIDev_t *pDev, const SPICfg_t *pCfg)
{
	uint32_t state;
	DevIntrf_t *intrf;

	if (!pDev || !pCfg || pCfg->DevNo != RE01_QSPI_DEVNO || !pCfg->pIOPinMap ||
		(pCfg->Phy != SPIPHY_NORMAL && pCfg->Phy != SPIPHY_QUAD_SDR) ||
		pCfg->NbIOPins != (pCfg->Phy == SPIPHY_NORMAL ? 4 : 6) || pCfg->Mode != SPIMODE_MASTER ||
		pCfg->ChipSel != SPICSEL_AUTO || pCfg->bIntEn || pCfg->bDmaEn ||
		pCfg->DataSize != 8 || pCfg->BitOrder != SPIDATABIT_MSB ||
		pCfg->ClkPol != SPICLKPOL_HIGH || pCfg->DataPhase != SPIDATAPHASE_FIRST_CLK ||
		!pCfg->Rate || !SystemPeriphClockGet(0))
	{
		return false;
	}
	for (int i = 0; i < pCfg->NbIOPins; i++)
	{
		const IOPinCfg_t &pin = pCfg->pIOPinMap[i];
		if (pin.PortNo < 0 || pin.PortNo > 8 || pin.PinNo < 0 || pin.PinNo > 15 ||
			pin.PinOp != IOPINOP_FUNC16)
		{
			return false;
		}
	}
	state = DisableInterrupt();
	if (s_pQspi)
	{
		EnableInterrupt(state);
		return false;
	}
	s_pQspi = pDev;
	MSTP->MSTPCRB &= ~MSTP_MSTPCRB_MSTPB6_Msk;
	(void)MSTP->MSTPCRB;
	EnableInterrupt(state);

	pDev->Cfg = *pCfg;
	pDev->FirstRdData = -1;
	pDev->CurDevCs = 0;
	pDev->QuadSendCmd = pCfg->Phy == SPIPHY_QUAD_SDR ? SendCommand : nullptr;
	pDev->QuadSetMemSize = nullptr;
	intrf = &pDev->DevIntrf;
	intrf->pDevData = pDev;
	intrf->Type = pCfg->Phy == SPIPHY_QUAD_SDR ? DEVINTRF_TYPE_QSPI : DEVINTRF_TYPE_SPI;
	intrf->EnCnt = 1;
	intrf->bDma = false;
	intrf->bIntEn = false;
	intrf->bTxReady = true;
	intrf->bNoStop = false;
	intrf->MaxRetry = pCfg->MaxRetry;
	intrf->IntPrio = pCfg->IntPrio;
	intrf->EvtCB = pCfg->EvtCB;
	intrf->Enable = Enable;
	intrf->Disable = Disable;
	intrf->PowerOff = PowerOff;
	intrf->Reset = Stop;
	intrf->GetHandle = GetHandle;
	intrf->GetRate = GetRate;
	intrf->SetRate = SetRate;
	intrf->StartTx = Start;
	intrf->StartRx = Start;
	intrf->StopTx = Stop;
	intrf->StopRx = Stop;
	intrf->TxData = Tx;
	intrf->TxSrData = Tx;
	intrf->RxData = Rx;
	atomic_flag_clear(&intrf->bBusy);
	QSPI->SFMSMD = 0;
	QSPI->SFMSPC = QSPI_SFMSPC_SFMSDE_Msk;
	QSPI->SFMSSC = QSPI_SFMSSC_SFMSLD_Msk | QSPI_SFMSSC_SFMSHD_Msk | 3U;
	SetRate(intrf, pCfg->Rate);
	IOPinCfg(pCfg->pIOPinMap, pCfg->NbIOPins);
	Enable(intrf);
	return true;
}
