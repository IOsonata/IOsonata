/**-------------------------------------------------------------------------
@file	nvm_nrfx.cpp

@brief	The nRF on die memory controller as a DeviceIntrf.

		The frame, the read and the arbitration are the same whatever the
		memory is made of. Only the controller access and what erase means on
		it follow from the MCU model.

@author	Hoang Nguyen Hoan
@date	July 24, 2026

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
#include <stdint.h>
#include <string.h>
#include <errno.h>

#include "idelay.h"

// The MDK derives the family from the part selected by the project.
#include "nrf.h"

#if defined(NRF52_SERIES) || defined(NRF53_SERIES) || defined(NRF91_SERIES)
#include "hal/nrf_nvmc.h"
#include "hal/nrf_ficr.h"
#elif defined(NRF54L_SERIES) || defined(NRF54L15_XXAA) || defined(NRF54LM20A_XXAA) || defined(NRF54LM20B_XXAA)
#include "hal/nrf_rramc.h"
#elif defined(NRF71_SERIES) && defined(NRF_APPLICATION)
#include "nrf_mem.h"
#include "nrf_peripherals.h"
#define NVM_INTRF_MRAMC			1
#else
#error "nvm_nrfx: unsupported MCU model"
#endif

// A SoftDevice build does not always define SOFTDEVICE_PRESENT; a bare metal
// SDK project may name the SoftDevice alone. Getting this wrong is not a
// compile error, it drives the controller directly while the SoftDevice owns
// the memory, so the test is made once here and used everywhere below.
#if defined(SOFTDEVICE_PRESENT) || defined(S112) || defined(S113) || \
	defined(S132) || defined(S140) || defined(S145)
#define NVM_INTRF_SOFTDEVICE		1
#elif defined(NRF54L_SERIES) || defined(NRF54L15_XXAA) || defined(NRF54LM20A_XXAA) || defined(NRF54LM20B_XXAA)
// The nRF54L library is built with no SoftDevice define at all, because one
// archive serves SoftDevice, link controller and plain bare metal
// applications alike. A compile time test can therefore never be right here:
// it compiled this path out and the demo drove the controller directly under
// a live S145. The path is compiled in instead and the choice is made at run
// time through NvmMcuIntrfSdRunning(): weak below, answering false, overridden
// in nrf_sdh.c, which only an application that enables a SoftDevice pulls
// from the archive.
#define NVM_INTRF_SOFTDEVICE		1
#define NVM_INTRF_SD_RUNTIME		1
#endif

// The same reasoning holds for the link controller: the nRF54L library does
// not define NRFXLIB_SDC either, so the timeslot path is compiled in and the
// choice is made at run time on a weak reference to the MPSL wrapper. An
// application with the link controller in it defines the wrapper through its
// own chain; one without links nothing extra, the reference resolves null,
// and the operation goes to the controller. The flash arbitration therefore
// lives entirely here; who may touch the memory is registered by the stack.
#if !defined(NRFXLIB_SDC) && (defined(NRF54L_SERIES) || defined(NRF54L15_XXAA) || defined(NRF54LM20A_XXAA) || defined(NRF54LM20B_XXAA))
#define NVM_INTRF_SLOT_RUNTIME		1
#endif

#ifdef NVM_INTRF_SOFTDEVICE
#include "nrf_soc.h"
#include "nrf_sdm.h"
#include "nrf_error.h"
#if defined(NRF52_SERIES)
#include "nrf_sdh_soc.h"
#else
#include "bm/softdevice_handler/nrf_sdh_soc.h"
#endif
#endif

#if defined(NRFXLIB_SDC) || defined(NVM_INTRF_SLOT_RUNTIME)
#endif

// The nRF52, nRF53 and nRF91 use NVMC and page-erased flash. The nRF54L
// RRAMC and nRF71 MRAMC can update a word in place.
//
// Two details differ inside the NVMC family and the HAL absorbs both. The
// nRF91 has no ERASEPAGE register, so nrf_nvmc_page_erase_start writes the
// erased word to the page instead. And the nRF91 keeps the geometry in
// FICR->INFO where the nRF52 keeps it flat, which nrf_ficr_codepagesize_get
// resolves. Neither is a second shape, so neither gets a second branch.
#if defined(NRF52_SERIES) || defined(NRF53_SERIES) || defined(NRF91_SERIES)
#define NVM_INTRF_NVMC				1
#endif

#include "storage/nvm_mcu_intrf.h"
#include "nvm_timeslot_op.h"

// The command set, using the opcodes a serial flash uses so a config for
// internal memory reads like one for a flash chip.
#define NVM_INTRF_CMD_READ		0x03		//!< Read
#define NVM_INTRF_CMD_WRITE		0x02		//!< Program words
#define NVM_INTRF_CMD_ERASE		0x20		//!< Erase or clear one unit

// Address bytes on the frame. Internal memory is 32 bit addressed.
#define NVM_INTRF_ADDR_SIZE		4

// Each nRF71 MRAM word is transferred as four consecutive 32-bit stores.
#if defined(NVM_INTRF_MRAMC)
#define NVM_INTRF_WRITE_GRAN	(MRAMC_NMRAMWORDSIZE / 8U)
#else
#define NVM_INTRF_WRITE_GRAN	4
#endif

// ---------------------------------------------------------------------------
// What follows from the MCU model
// ---------------------------------------------------------------------------
#if defined(NVM_INTRF_NVMC)

// Maximum staged payload is a property of the NVMC and the allocated
// staging buffer, not of which Bluetooth stack the library supports.
// The active SoftDevice or MPSL arbiter limits each submission at runtime.
#ifndef NVM_INTRF_MAX_XFER
#if defined(NRF52840_XXAA)
#define NVM_INTRF_MAX_XFER			4096
#else
#define NVM_INTRF_MAX_XFER			32
#endif
#endif

// Erase slice per timeslot, in msec, and the worst case for one step.
#ifndef NVM_INTRF_ERASE_SLICE_MS
#define NVM_INTRF_ERASE_SLICE_MS	2
#endif

#elif defined(NVM_INTRF_MRAMC)

#define NVM_INTRF_MAX_XFER			NVM_INTRF_WRITE_GRAN
#define NVM_INTRF_ERASE_SIZE		(MRAMC_NMRAMPAGESIZE * 1024U)
#ifndef NVM_INTRF_STEP_BUDGET_US
#define NVM_INTRF_STEP_BUDGET_US	3000UL
#endif

#else	// nRF54L

// An RRAM word write is microseconds, so a transfer only has to keep a
// timeslot step short.
#ifndef NVM_INTRF_MAX_XFER
#define NVM_INTRF_MAX_XFER			64
#endif

// What an erase covers. RRAM has no erase command, so an erase writes the
// erased pattern over this much, which is what erase means on this medium.
#ifndef NVM_INTRF_ERASE_SIZE
#define NVM_INTRF_ERASE_SIZE		0x00000400UL	// 1 KB
#endif

// Usable RRAM ends at each part's linker-reserved storage boundary.
// The last 12 KB of physical RRAM are not an application NVM allocation.
#ifndef NVM_INTRF_TOTAL_SIZE
#if defined(NRF54LM20A_XXAA) || defined(NRF54LM20B_XXAA)
#define NVM_INTRF_TOTAL_SIZE		0x001FD000UL	// LM20: 2 MB minus 12 KB
#elif defined(NRF54L10_XXAA) || defined(NRF54LV10A_XXAA) || defined(NRF54LC10A_XXAA)
#define NVM_INTRF_TOTAL_SIZE		0x000FD000UL	// 1 MB minus 12 KB
#elif defined(NRF54LS05A_XXAA) || defined(NRF54LS05B_XXAA)
#define NVM_INTRF_TOTAL_SIZE		0x0007F000UL	// engineering 512 KB layout
#elif defined(NRF54L05_XXAA)
#define NVM_INTRF_TOTAL_SIZE		0x0007D000UL	// L05: 512 KB minus 12 KB
#else
#define NVM_INTRF_TOTAL_SIZE		0x0017D000UL	// L15: 1536 KB minus 12 KB
#endif
#endif

#ifndef NVM_INTRF_ERASE_SLICE_MS
#define NVM_INTRF_ERASE_SLICE_MS	2
#endif

#endif

#ifndef NVM_INTRF_STEP_BUDGET_US
#define NVM_INTRF_STEP_BUDGET_US	((NVM_INTRF_ERASE_SLICE_MS + 1) * 1000UL)
#endif

#ifndef NVM_INTRF_TIMEOUT_MS
#define NVM_INTRF_TIMEOUT_MS		5000
#endif

// NvmSubmit and NvmEraseUnit answer this when the operation was started and
// its completion will be reported later, whether by the flash event or by the
// arbiter. Same value the arbiter answers with, so there is one meaning.
#define NVM_INTRF_STARTED			NVM_INTRF_OP_STARTED

// The staging buffer is declared in the header, where the class is, so the
// per target transfer size cannot exceed it.
static_assert(NVM_INTRF_MAX_XFER <= NVM_INTRF_XFER_SIZE,
			  "NVM_INTRF_MAX_XFER exceeds the staging buffer");

// How long the non interrupt path spins on the flash event flag. A bound so a
// lost event cannot hang; not a timeout the application configures, because
// that is the memory's business and lives in Nvm.
#ifndef NVM_INTRF_SD_SPIN
#define NVM_INTRF_SD_SPIN			0x02000000UL
#endif

//---------------------------------------------------------------------------
// Per controller state. There is one memory controller and one stack holding
// it, so these describe the hardware rather than a transaction.
//---------------------------------------------------------------------------

// Who decides when the memory may be touched. Registered by the stack that
// owns the radio; null means the memory is the application's alone.
static NvmMcuIntrfArb_t s_pArbiter = nullptr;

static NvmMcuIntrfStat_t s_Stat;

static int NvmSubmit(uintptr_t Addr, const uint32_t *pSrc, uint32_t WordCnt);

// The device a transfer is running on. Set by StartTx and StartRx, read by
// the flash event and by the arbiter completion, neither of which arrives
// with an interface argument of its own. One memory controller, so this
// describes the hardware rather than a transaction.
// The one controller this port serves. At file scope because there is one
// memory controller: which device a completion belongs to is not something
// anything has to look up or remember.
static NvmDevIntrf_t s_NvmDev;

// Only the Nordic MPSL route needs a timeslot operation descriptor.
// One controller permits one outstanding operation, so static storage suffices.
static NvmTimeslotOp_t s_NvmTimeslotOp;

DevIntrf_t *NvmMcuDevIntrf(void)
{
	return &s_NvmDev.DevIntrf;
}

// Where the controller has got to with the operation it was given. One value
// at a time, so the stages cannot contradict each other the way a set of
// flags can, and named for the transport's business rather than the memory's:
// this says who holds the controller, not what the medium is doing.
//
//	FREE		nothing submitted
//	HELD		submitted, the call that submitted it waits for the result
//	HANDED_OVER	submitted, the driver is to be told when it arrives
//	DONE		finished, result in s_CtrlRes, not yet taken
//
// Per controller, not per transaction: there is one memory controller and one
// thing holding it at a time, the same reason s_NvmDev lives here.
typedef enum {
	NVM_CTRL_FREE = 0,
	NVM_CTRL_HELD,
	NVM_CTRL_HANDED_OVER,
	NVM_CTRL_DONE
} NVM_CTRLSTATE;

static volatile NVM_CTRLSTATE s_CtrlState = NVM_CTRL_FREE;
static volatile int s_CtrlRes = 0;


// Whether to submit and return rather than submit and wait. This is the
// bIntEn the application put in NvmCfg_t, handed down by the driver, not a
// build option.
//
// The SoftDevice path honours it through the flash event and the timeslot
// path through the arbiter's Done, both of which arrive by interrupt. The
// direct controller path finishes inside its call whatever this says and
// reports done at once, which the driver copes with.

// The controller has finished. Whoever submitted it said how the result was
// to be taken, so this is the one place that decides between leaving it for
// that caller and reporting it, and the state is what says which.
//
// Runs wherever the operation finished, which for a flash event or a radio
// timeslot is a high priority interrupt: it does nothing but hand the result
// over.
static void CtrlFinish(int Res)
{
	NVM_CTRLSTATE st = s_CtrlState;

	// Nothing of ours was out. A result dropped here leaves the driver waiting
	// for something that has already been and gone, so say which way it went
	// rather than leaving it invisible.
	if (st != NVM_CTRL_HELD && st != NVM_CTRL_HANDED_OVER)
	{
		s_Stat.RepNoPend++;

		return;
	}

	s_CtrlRes = Res;
	s_CtrlState = NVM_CTRL_DONE;

	if (st == NVM_CTRL_HELD)
	{
		// The call that submitted it is spinning on this and takes it there.
		return;
	}

	if (s_NvmDev.DevIntrf.bIntEn == false)
	{
		s_Stat.RepNoWant++;

		return;
	}

	s_Stat.RepDone++;
	s_CtrlState = NVM_CTRL_FREE;

	// End the transfer here. The driver returned as soon as the operation was
	// under way and never sent a stop, because on this interface the stop is
	// what the completion does: it clears the frame and releases the busy
	// latch that DeviceIntrfStartTx set. Without it the next StartTx is
	// refused and nothing works again.
	DeviceIntrfStopTx(&s_NvmDev.DevIntrf);

	// The creator may have asked for interrupt completion with nothing to
	// tell; the Nvm driver then finds the result through IsBusy. Reporting
	// to a callback that was never given jumped to null.
	if (s_NvmDev.DevIntrf.EvtCB)
	{
		s_NvmDev.DevIntrf.EvtCB(&s_NvmDev.DevIntrf,
					Res == 0 ? DEVINTRF_EVT_COMPLETED : DEVINTRF_EVT_TX_TIMEOUT,
					nullptr, 0);
	}
}

static void NvmArbDone(void *pCtx, int Res)
{
	(void)pCtx;

#if defined(NVM_INTRF_MRAMC)
	// A completed slot can still have a controller or readback error.
	if (Res == 0)
	{
		Res = s_CtrlRes;
	}
#endif
	CtrlFinish(Res);
}

// Issue an operation through the arbiter. Done is set only when the driver
// asked for events, so the arbiter waits for it otherwise and returns the
// result in the call, the same split as SdStart and SdRun.
static int ArbiterIssue(uint32_t (*Step)(void *), void *pCtx)
{
	if (false)
	{
		return -EIO;
	}

	NvmTimeslotOp_t *op = &s_NvmTimeslotOp;

	op->Step = Step;
	op->StepBudgetUs = NVM_INTRF_STEP_BUDGET_US;
	op->pCtx = pCtx;
	op->Done = s_NvmDev.DevIntrf.bIntEn ? NvmArbDone : nullptr;

	s_Stat.Slot++;

	// Marked before the call, not after: the arbiter can finish the operation
	// and report it from inside s_pArbiter, and a result that finds nothing
	// outstanding is dropped. With Done unset the arbiter waits for it itself
	// and answers in the call, so nothing is outstanding to mark.
	if (op->Done != nullptr)
	{
		s_CtrlRes = 0;
		s_CtrlState = NVM_CTRL_HANDED_OVER;
	}

	int r = s_pArbiter(op);

	if (r == NVM_INTRF_STARTED)
	{
		return r;
	}

	// Never started, or finished and reported inside the call. Either way
	// nothing is owed from here on.
	if (op->Done != nullptr)
	{
		s_CtrlState = NVM_CTRL_FREE;
	}

#if defined(NVM_INTRF_MRAMC)
	if (r == 0)
	{
		return s_CtrlRes;
	}
#endif
	return r;
}

// The operation context, taken from the device so it outlives the call: the
// stack and the arbiter both report after returning, and a local would be
// gone by the time the work ran. Null when no transfer is in progress, which
// means the caller reached here without a StartTx.
static NvmMcuIntrfWrCtx_t *OpCtxWr(uintptr_t Addr, const uint32_t *pSrc,
								uint32_t Words)
{
	if (false)
	{
		return nullptr;
	}

	s_NvmDev.OpCtx.Wr.Addr = Addr;
	s_NvmDev.OpCtx.Wr.pSrc = pSrc;
	s_NvmDev.OpCtx.Wr.Words = Words;

	return &s_NvmDev.OpCtx.Wr;
}

static NvmMcuIntrfErCtx_t *OpCtxEr(uintptr_t Addr)
{
	if (false)
	{
		return nullptr;
	}

	s_NvmDev.OpCtx.Er.Addr = Addr;
	s_NvmDev.OpCtx.Er.bStarted = false;

	return &s_NvmDev.OpCtx.Er;
}


// ---------------------------------------------------------------------------
// Memory controller selected by the MCU model.
// ---------------------------------------------------------------------------
#if defined(NVM_INTRF_NVMC)

static void CtrlWriteWords(uintptr_t Addr, const uint32_t *pSrc,
						   uint32_t WordCnt)
{
	nrf_nvmc_mode_set(NRF_NVMC, NRF_NVMC_MODE_WRITE);

	volatile uint32_t *pDst = (volatile uint32_t *)Addr;

#if defined(NRF52840_XXAA)
	// nRF52840 has a one-word write buffer. READYNEXT indicates that the
	// controller can accept another 32-bit word while the previous word
	// is still being programmed. READY would unnecessarily serialize them.
	// Wait for the previous erase/write before issuing the first word.
	while (!nrf_nvmc_ready_check(NRF_NVMC))
	{
	}
	for (uint32_t i = 0; i < WordCnt; i++)
	{
		while (NRF_NVMC->READYNEXT == 0U)
		{
		}
		pDst[i] = pSrc[i];
	}
	// READYNEXT only means accepted, not persisted. Drain the controller
	// before disabling writes or returning the source buffer to the caller.
	while (!nrf_nvmc_ready_check(NRF_NVMC))
	{
	}
#else
	// Other NVMC variants do not necessarily implement READYNEXT.
	for (uint32_t i = 0; i < WordCnt; i++)
	{
		pDst[i] = pSrc[i];
		while (!nrf_nvmc_ready_check(NRF_NVMC))
		{
		}
	}
#endif

	nrf_nvmc_mode_set(NRF_NVMC, NRF_NVMC_MODE_READONLY);
}

static void CtrlEraseBegin(uintptr_t Addr)
{
	nrf_nvmc_mode_set(NRF_NVMC, NRF_NVMC_MODE_ERASE);
	nrf_nvmc_page_erase_start(NRF_NVMC, (uint32_t)Addr);
}

static bool CtrlIsReady(void)
{
	return nrf_nvmc_ready_check(NRF_NVMC);
}

static void CtrlRelease(void)
{
	nrf_nvmc_mode_set(NRF_NVMC, NRF_NVMC_MODE_READONLY);
}

static uint32_t CtrlEraseSize(void)
{
	return nrf_ficr_codepagesize_get(NRF_FICR);
}

#elif defined(NVM_INTRF_MRAMC)

// The application shares the die with other cores. Check both the linker
// reservation and the application boundary, including on raw frames.
static bool MramRange(uintptr_t Addr, size_t Len)
{
	uint64_t ceiling = NvmMcuCeiling();
	uintptr_t base;
	size_t size;
	int i;

	for (i = 0; i < NVM_REGION_MAX; i++)
	{
		base = NvmRegionAddr(i);
		size = NvmRegionSize(i);
		if (base && (uint64_t)base + size <= ceiling &&
			Addr >= base && Addr - base < size && Len <= size - (Addr - base))
		{
			return true;
		}
	}
	return false;
}

bool NvmMcuIsReady(void)
{
	return (NRF_MRAMC->READY & MRAMC_READY_READY_Msk) != 0;
}

static bool MramWaitReady(void)
{
	uint32_t count = 10000;

	while (count--)
	{
		if (NvmMcuIsReady())
		{
			return true;
		}
	}
	return false;
}

static int CtrlWriteWords(uintptr_t Addr, const uint32_t *pSrc, uint32_t WordCnt)
{
	volatile uint32_t *pDst = (volatile uint32_t *)Addr;
	uint32_t cfg;
	uint32_t direct;
	uint32_t i;
	int res = 0;

	if (Addr % NVM_INTRF_WRITE_GRAN ||
		WordCnt != NVM_INTRF_WRITE_GRAN / sizeof(uint32_t) ||
		!MramRange(Addr, NVM_INTRF_WRITE_GRAN))
	{
		return -EINVAL;
	}
	if (!MramWaitReady())
	{
		return -ETIMEDOUT;
	}

	// Direct mode permits updates to previously programmed MRAM words.
	cfg = NRF_MRAMC->CONFIG;
	direct = (cfg & ~(MRAMC_CONFIG_WEN_Msk | MRAMC_CONFIG_EEN_Msk)) |
			 (MRAMC_CONFIG_WEN_EnableDirectWrite << MRAMC_CONFIG_WEN_Pos);
	NRF_MRAMC->EVENTS_ACCESSERR = 0;
	NRF_MRAMC->EVENTS_ECCERROR = 0;
	NRF_MRAMC->CONFIG = direct;
	__DSB();
	if (!MramWaitReady())
	{
		res = -ETIMEDOUT;
	}
	else if (NRF_MRAMC->CONFIG != direct || NRF_MRAMC->EVENTS_ACCESSERR)
	{
		res = -EIO;
	}
	else
	{
		for (i = 0; i < WordCnt; i++)
		{
			pDst[i] = pSrc[i];
			__DMB();
		}
		if (!MramWaitReady())
		{
			res = -ETIMEDOUT;
		}
	}
	NRF_MRAMC->CONFIG = cfg;
	__DSB();
	if (res)
	{
		return res;
	}
	if (!MramWaitReady())
	{
		return -ETIMEDOUT;
	}
	if (NRF_MRAMC->CONFIG != cfg || NRF_MRAMC->EVENTS_ACCESSERR)
	{
		return -EIO;
	}
	for (i = 0; i < WordCnt; i++)
	{
		if (pDst[i] != pSrc[i])
		{
			return -EIO;
		}
	}
	return NRF_MRAMC->EVENTS_ACCESSERR || NRF_MRAMC->EVENTS_ECCERROR ? -EIO : 0;
}

#else	// nRF54L

static void RramcWriteEnable(bool bEnable)
{
	nrf_rramc_config_t cfg;

	nrf_rramc_config_get(NRF_RRAMC, &cfg);
	cfg.mode_write = bEnable;
	nrf_rramc_config_set(NRF_RRAMC, &cfg);
}

static void CtrlWriteWords(uintptr_t Addr, const uint32_t *pSrc,
						   uint32_t WordCnt)
{
	volatile uint32_t *pDst = (volatile uint32_t *)Addr;

	RramcWriteEnable(true);

	for (uint32_t i = 0; i < WordCnt; i++)
	{
		pDst[i] = pSrc[i];
		while (!nrf_rramc_write_ready_check(NRF_RRAMC))
		{
			// Let the write buffer take the word before the next one.
		}
	}

	// The buffer has to drain before the data is committed.
	while (!nrf_rramc_empty_buffer_check(NRF_RRAMC))
	{
	}

	RramcWriteEnable(false);
}

static uint32_t CtrlEraseSize(void)
{
	return NVM_INTRF_ERASE_SIZE;
}

#endif

#if defined(NVM_INTRF_NVMC)

// True when the page already reads erased, so it can be left alone. Saves the
// work and the wear that goes with it.
static bool CtrlIsErased(uintptr_t Addr, uint32_t Len)
{
	const uint32_t *p = (const uint32_t *)Addr;
	uint32_t words = Len / 4;

	for (uint32_t i = 0; i < words; i++)
	{
		if (p[i] != 0xFFFFFFFFUL)
		{
			return false;
		}
	}

	return true;
}

#endif	// NVM_INTRF_NVMC

// ---------------------------------------------------------------------------
// SoftDevice path. The memory is not ours to touch while one runs, so the work
// is submitted and the result arrives as a SoC event.
// ---------------------------------------------------------------------------
#ifdef NVM_INTRF_SOFTDEVICE

#ifdef NVM_INTRF_SD_RUNTIME

// Weak: an application with no SoftDevice support linked runs on this answer
// and drives the controller itself. nrf_sdh.c has the real answer.
extern "C" __attribute__((weak)) bool NvmMcuIntrfSdRunning(void)
{
	return false;
}

static bool SdRunning(void)
{
	return NvmMcuIntrfSdRunning();
}

#else

// One library serves SoftDevice and link controller applications, so the
// SoftDevice is not always in the flash. Its info structure magic says
// whether it is; calling into one that is not there faults.
static bool SdPresent(void)
{
	// SD_MAGIC_NUMBER is only in the bootloader header, which is not part of
	// this build: an #if on it was always false, and an application with no
	// SoftDevice stopped in the SVC default handler on its first write or
	// erase. The magic number follows the MBR.
	const volatile uint32_t *pMagic = (const volatile uint32_t *)(
		MBR_SIZE + SOFTDEVICE_INFO_STRUCT_OFFSET + 4U);

	return *pMagic == 0x51B1E5DBUL;
}

static bool SdRunning(void)
{
	uint8_t en = 0;

	if (SdPresent() == false)
	{
		return false;
	}

	if (sd_softdevice_is_enabled(&en) != NRF_SUCCESS)
	{
		return false;
	}

	return en != 0;
}

#endif	// NVM_INTRF_SD_RUNTIME

static void NvmMcuIntrfSocEvt(uint32_t SysEvt)
{
	// The SoC flash event is broadcast to every observer and has nothing
	// identifying in it, so the state is how this knows whether the event it
	// was handed belongs to it. Evt counts the ones that do.
	NVM_CTRLSTATE st = s_CtrlState;

	if (st != NVM_CTRL_HELD && st != NVM_CTRL_HANDED_OVER)
	{
		return;
	}

	switch (SysEvt)
	{
		case NRF_EVT_FLASH_OPERATION_SUCCESS:
			s_Stat.Evt++;
			CtrlFinish(0);
			break;

		case NRF_EVT_FLASH_OPERATION_ERROR:
			s_Stat.Evt++;
			CtrlFinish(-EIO);
			break;

		default:
			break;
	}
}

// The SoC flash events are broadcast to every observer, so the interface
// registers its own and the application has nothing to do. NvmMcuIntrfSocEvt
// stays public for an application with its own event dispatch.
static void NvmMcuIntrfSocObserver(uint32_t SysEvt, void *pCtx)
{
	(void)pCtx;

	NvmMcuIntrfSocEvt(SysEvt);
}

#if defined(NRF52_SERIES)
NRF_SDH_SOC_OBSERVER(s_NvmMcuIntrfSocObs, 0, NvmMcuIntrfSocObserver, NULL);
#else
// The bare metal SDK orders the arguments differently and takes a symbolic
// priority level rather than a number.
NRF_SDH_SOC_OBSERVER(s_NvmMcuIntrfSocObs, NvmMcuIntrfSocObserver, NULL, HIGH);
#endif

typedef uint32_t (*SdSubmit_t)(void *pArg);

// Submit only. Returns 0 when the operation is under way, or a negative
// errno when it could not be started.
//
// How the result is taken is not a question anyone asks: the interface is
// interrupt driven or it is not, and bIntEn says which, once, set at Init
// from the config. It used to be re-derived at every submit from bIntEn and
// a callback pointer together, which let the same operation take a different
// route depending on whether anything had been wired up yet.
static int SdStart(SdSubmit_t Submit, void *pArg)
{
	// Marked before the submit, not after. The completion can arrive while
	// Submit is still running, or be dispatched from a higher priority the
	// moment it returns, and a result that finds nothing outstanding is
	// dropped. Doing this afterwards loses that race and leaves the driver
	// waiting for an event that has already been and gone.
	//
	// Which of the two it is is decided here and nowhere else: the state the
	// submit is made under is what CtrlFinish reads to know whether to leave
	// the result for this call or report it.
	s_CtrlRes = 0;
	// The interface is interrupt driven or it is not. Read once, from the
	// one place that says so.
	s_CtrlState = s_NvmDev.DevIntrf.bIntEn ? NVM_CTRL_HANDED_OVER : NVM_CTRL_HELD;
	__DMB();

	uint32_t status = Submit(pArg);

	if (status == NRF_SUCCESS)
	{
		return 0;
	}

	// Never started, so nothing is owed a result.
	s_CtrlState = NVM_CTRL_FREE;

	if (status != NRF_ERROR_BUSY)
	{
		return -EIO;
	}

	// Busy is the stack holding the memory. That is a refusal, not a wait:
	// report it and let the driver come back, rather than spinning here on
	// the caller's time.
	s_Stat.Busy++;

	return -EBUSY;
}

// Submit and report the result once the flash event has been seen. Kept for
// the case where the driver did not ask for interrupt completion: the wait is
// a tight spin on the event flag, not a callback into the application, because
// how long to wait and what to do while waiting are the memory's business and
// live in Nvm.
static int SdRun(SdSubmit_t Submit, void *pArg)
{
	// Waited out here, so it is held rather than handed over.
	int r = SdStart(Submit, pArg);

	if (r != 0)
	{
		return r;
	}

	for (uint32_t i = 0; i < NVM_INTRF_SD_SPIN; i++)
	{
		if (s_CtrlState == NVM_CTRL_DONE)
		{
			int res = s_CtrlRes;

			// Taken, so the controller is free as far as anyone is concerned.
			s_CtrlState = NVM_CTRL_FREE;

			return res;
		}
	}

	// Given up on. Dropping it means a result arriving later finds nothing
	// outstanding and is discarded, rather than being taken for the next
	// operation's.
	s_CtrlState = NVM_CTRL_FREE;

	return -ETIMEDOUT;
}

static uint32_t SdWriteSubmit(void *pArg)
{
	NvmMcuIntrfWrCtx_t *a = (NvmMcuIntrfWrCtx_t *)pArg;

	return sd_flash_write((uint32_t *)a->Addr, a->pSrc, a->Words);
}

#if defined(NRF52_SERIES)
static uint32_t SdEraseSubmit(void *pArg)
{
	// The SoftDevice erase takes a page number, not an address, and the
	// caller put one in Addr.
	return sd_flash_page_erase((uint32_t)((NvmMcuIntrfErCtx_t *)pArg)->Addr);
}
#endif

#else

static bool SdRunning(void) { return false; }

#endif	// NVM_INTRF_SOFTDEVICE

// ---------------------------------------------------------------------------
// One bounded unit of an operation, for an arbiter to run where the memory is
// safe to touch. Nothing here knows what a timeslot is, and none of it is
// conditional: whether an arbiter exists is answered at run time, so the steps
// have to be built whatever the stack is.
// ---------------------------------------------------------------------------


static uint32_t SlotWriteStep(void *pv)
{
	NvmMcuIntrfWrCtx_t *c = (NvmMcuIntrfWrCtx_t *)pv;

#if defined(NVM_INTRF_MRAMC)
	s_CtrlRes = CtrlWriteWords(c->Addr, c->pSrc, c->Words);
#else
	CtrlWriteWords(c->Addr, c->pSrc, c->Words);
#endif

	return 0;					// done in one step
}

#if defined(NVM_INTRF_NVMC)
// A page erase is far longer than a timeslot, so it is started in one and
// polled in later ones while the radio keeps its slots.
static uint32_t SlotEraseStep(void *pv)
{
	NvmMcuIntrfErCtx_t *c = (NvmMcuIntrfErCtx_t *)pv;

	if (c->bStarted == false)
	{
		if (CtrlIsErased(c->Addr, CtrlEraseSize()))
		{
			s_Stat.Skipped++;
			return 0;
		}

		CtrlEraseBegin(c->Addr);
		c->bStarted = true;

		return NVM_INTRF_ERASE_SLICE_MS * 1000UL;
	}

	if (CtrlIsReady())
	{
		CtrlRelease();
		return 0;
	}

	return NVM_INTRF_ERASE_SLICE_MS * 1000UL;
}
#endif	// NVM_INTRF_NVMC

// ---------------------------------------------------------------------------
// The one place that knows which of the three cases we are in.
// ---------------------------------------------------------------------------

static int NvmSubmit(uintptr_t Addr, const uint32_t *pSrc, uint32_t WordCnt)
{
	if (WordCnt == 0)
	{
		return 0;
	}

#ifdef NVM_INTRF_SOFTDEVICE
#ifdef NVM_INTRF_SD_RUNTIME
	if (SdRunning())
	{
		NvmMcuIntrfWrCtx_t *arg = OpCtxWr(Addr, pSrc, WordCnt);
		if (arg == nullptr)
		{
			return -EIO;
		}

		s_Stat.Sd++;

		if (s_NvmDev.DevIntrf.bIntEn)
		{
			int r = SdStart(SdWriteSubmit, arg);

			return r != 0 ? r : NVM_INTRF_STARTED;
		}

		return SdRun(SdWriteSubmit, arg);
	}
	// Not running, or no SoftDevice support linked: fall through.
#else
	if (SdPresent())
	{
		if (SdRunning())
		{
			NvmMcuIntrfWrCtx_t *arg = OpCtxWr(Addr, pSrc, WordCnt);
			if (arg == nullptr)
			{
				return -EIO;
			}

			s_Stat.Sd++;

			if (s_NvmDev.DevIntrf.bIntEn)
			{
				int r = SdStart(SdWriteSubmit, arg);

				return r != 0 ? r : NVM_INTRF_STARTED;
			}

			return SdRun(SdWriteSubmit, arg);
		}

		// Present but stopped: neither the stack nor the radio runs, so
		// drive the controller.
		s_Stat.Direct++;
		CtrlWriteWords(Addr, pSrc, WordCnt);

		return 0;
	}
	// No SoftDevice in the flash: a link controller build arbitrates below.
#endif
#endif

	if (s_pArbiter != nullptr)
	{
		NvmMcuIntrfWrCtx_t *ctx = OpCtxWr(Addr, pSrc, WordCnt);

		if (ctx == nullptr)
		{
			return -EIO;
		}

		return ArbiterIssue(SlotWriteStep, ctx);
	}

	// Nobody claimed the memory, so it is ours.
	s_Stat.Direct++;
#if defined(NVM_INTRF_MRAMC)
	return CtrlWriteWords(Addr, pSrc, WordCnt);
#else
	CtrlWriteWords(Addr, pSrc, WordCnt);

	return 0;
#endif
}

#if defined(NVM_INTRF_NVMC)
// Erase with the memory all ours: start the page erase and wait it out. The
// wait is handed to the application, since the erase stalls instruction fetch.
static int NvmEraseBare(uintptr_t Addr, uint32_t page)
{
	(void)page;

	if (CtrlIsErased(Addr, CtrlEraseSize()))
	{
		s_Stat.Skipped++;
		return 0;
	}

	CtrlEraseBegin(Addr);

	uint32_t elapsed = 0;
	while (!CtrlIsReady())
	{
		// A page erase is tens of msec and stalls instruction fetch anyway,
		// so there is nothing useful to do here. Bounded so a controller that
		// never reports ready cannot hang.
		if (++elapsed >= NVM_INTRF_SD_SPIN)
		{
			CtrlRelease();
			return -ETIMEDOUT;
		}
	}

	CtrlRelease();

	return 0;
}
#endif

// What erase means differs with the memory, so this is the second thing the
// MCU model decides.
//
// Called by Nvm, not by the transfer path. Erasing is the memory's business
// on every medium: on a serial NOR Nvm frames the command and the bus takes
// it, and here it calls this instead, because there is no bus. The three
// routes below are unchanged, and which one applies is still this file's to
// know. Answers 0 when the erase is finished, NVM_INTRF_OP_STARTED when a
// completion is owed, or a negative errno.
static int NvmEraseUnit(uintptr_t Addr)
{
#if defined(NVM_INTRF_NVMC)
	uint32_t page = CtrlEraseSize();

	if (page == 0)
	{
		return -EINVAL;
	}

#ifdef NVM_INTRF_SOFTDEVICE
	if (SdPresent())
	{
		if (SdRunning())
		{
			static uint32_t no;
			no = (uint32_t)(Addr / page);

			s_Stat.Sd++;

			if (s_NvmDev.DevIntrf.bIntEn)
			{
				int r = SdStart(SdEraseSubmit, &no);

				return r != 0 ? r : NVM_INTRF_STARTED;
			}

			return SdRun(SdEraseSubmit, &no);
		}

		// Present but stopped: neither the stack nor the radio runs, so
		// erase in place.
		s_Stat.Direct++;

		return NvmEraseBare(Addr, page);
	}
	// No SoftDevice in the flash: a link controller build arbitrates below.
#endif

	if (s_pArbiter != nullptr)
	{
		NvmMcuIntrfErCtx_t *ctx = OpCtxEr(Addr);

		if (ctx == nullptr)
		{
			return -EIO;
		}

		return ArbiterIssue(SlotEraseStep, ctx);
	}

	s_Stat.Direct++;

	return NvmEraseBare(Addr, page);

#else	// nRF54L, nRF71

	// RRAM and MRAM rewrite in place. The config reports no erase.
	// Nvm answers an erase on such a medium itself and never frames one, so
	// this is unreachable. An application that wants the region to read as
	// ones writes ones, the way it would on an EEPROM or an FRAM.
	(void)Addr;

	return -ENOTSUP;
#endif
}

// Ops is how many operations the memory was asked for. A write is counted in
// NvmFlush; an erase is counted here, because it no longer passes through a
// transfer. Started counts as asked for, a refusal does not.
int NvmMcuErase(uintptr_t Addr)
{
	int res = NvmEraseUnit(Addr);

	if (res == 0 || res == NVM_INTRF_OP_STARTED)
	{
		s_Stat.Ops++;
	}

	return res;
}

// ---------------------------------------------------------------------------
// The interface
// ---------------------------------------------------------------------------

static uintptr_t FrameAddr(NvmDevIntrf_t *pXfer)
{
	uintptr_t a = 0;

	for (int i = 0; i < NVM_INTRF_ADDR_SIZE; i++)
	{
		a = (a << 8) | pXfer->Hdr[1 + i];
	}

	return a;
}

// Put whatever whole words have been collected into the memory.
static int NvmFlush(NvmDevIntrf_t *pXfer)
{
	if (pXfer->DataLen == 0)
	{
		return 0;
	}

	// A payload that is not whole words cannot be programmed; trimming it
	// silently would report bytes written that never were.
	if ((pXfer->DataLen % (int)NVM_INTRF_WRITE_GRAN) != 0)
	{
		pXfer->DataLen = 0;
		return -EINVAL;
	}

	uint32_t words = (uint32_t)pXfer->DataLen / sizeof(uint32_t);
	int res = NvmSubmit(FrameAddr(pXfer), (const uint32_t *)pXfer->Data, words);

	// Started counts as issued. Ops is how many operations the memory was
	// asked for, not how many finished inside the call.
	if (res == 0 || res == NVM_INTRF_STARTED)
	{
		s_Stat.Ops++;
	}

	pXfer->DataLen = 0;

	return res;
}

static bool NvmStartRx(DevIntrf_t *, uint32_t)
{
	// A restart after the command and address were sent, so keep the frame.
	return true;
}

static bool NvmStartTx(DevIntrf_t *pIntrf, uint32_t)
{
	NvmDevIntrf_t *dev = (NvmDevIntrf_t *)pIntrf->pDevData;

	dev->HdrLen = 0;
	dev->DataLen = 0;

	return true;
}

// The work is done here rather than at the end of the transfer, because this
// is the only place a failure can be reported: returning short tells the
// driver the memory did not take the data.
static int NvmTxData(DevIntrf_t *pIntrf, const uint8_t *pData, int Len)
{
	NvmDevIntrf_t *dev = (NvmDevIntrf_t *)pIntrf->pDevData;
	int n = 0;

	while (n < Len && dev->HdrLen < NVM_INTRF_FRAME_SIZE)
	{
		dev->Hdr[dev->HdrLen++] = pData[n++];
	}

	if (dev->HdrLen < NVM_INTRF_FRAME_SIZE)
	{
		return n;
	}

	if (dev->Hdr[0] != NVM_INTRF_CMD_WRITE)
	{
		return Len;				// a read frame, served by RxData
	}

#if defined(NVM_INTRF_MRAMC)
	if (Len - n > (int)NVM_INTRF_MAX_XFER)
	{
		return 0;
	}
#endif
	while (n < Len)
	{
		int room = (int)sizeof(dev->Data) - dev->DataLen;
		int count = Len - n;
		if (count > room)
		{
			count = room;
		}
		memcpy(dev->Data + dev->DataLen, pData + n, (size_t)count);
		dev->DataLen += count;
		n += count;

		if (dev->DataLen == (int)sizeof(dev->Data))
		{
			int res = NvmFlush(dev);

			if (res == NVM_INTRF_STARTED)
			{
				// A started operation owns the staged payload until its
				// completion event. The caller must not submit more data.
				return -1;
			}
			if (res != 0)
			{
				return n - (int)sizeof(dev->Data);
			}
		}
	}

	// The driver bounds a transfer to the page size, so the whole frame
	// arrives together and this is where it completes.
	int res = NvmFlush(dev);

	if (res == NVM_INTRF_STARTED)
	{
		// Under way. The driver reads -1 as started.
		return -1;
	}
	if (res != 0)
	{
		return 0;
	}

	return n;
}

static int NvmTxSrData(DevIntrf_t *pDev, const uint8_t *pData, int Len)
{
	return NvmTxData(pDev, pData, Len);
}

// The memory is mapped, so a read is a copy from the address in the frame.
static int NvmRxData(DevIntrf_t *pIntrf, uint8_t *pBuff, int Len)
{
	NvmDevIntrf_t *dev = (NvmDevIntrf_t *)pIntrf->pDevData;

	if (dev->HdrLen < NVM_INTRF_FRAME_SIZE ||
		dev->Hdr[0] != NVM_INTRF_CMD_READ)
	{
		return 0;
	}

#if defined(NVM_INTRF_MRAMC)
	if (Len <= 0 || !pBuff || !MramRange(FrameAddr(dev), (size_t)Len))
	{
		return 0;
	}
	NRF_MRAMC->EVENTS_ACCESSERR = 0;
	NRF_MRAMC->EVENTS_ECCERROR = 0;
	__DMB();
#endif
	memcpy(pBuff, (const void *)FrameAddr(dev), (size_t)Len);
#if defined(NVM_INTRF_MRAMC)
	__DSB();
	if (NRF_MRAMC->EVENTS_ACCESSERR || NRF_MRAMC->EVENTS_ECCERROR)
	{
		return 0;
	}
#endif

	return Len;
}

static void NvmStopRx(DevIntrf_t *pIntrf)
{
	((NvmDevIntrf_t *)pIntrf->pDevData)->HdrLen = 0;
}

// Everything was done in TxData, where a failure could be reported.
static void NvmStopTx(DevIntrf_t *pIntrf)
{
	NvmDevIntrf_t *dev = (NvmDevIntrf_t *)pIntrf->pDevData;

	dev->HdrLen = 0;
	dev->DataLen = 0;
}

static void NvmMcuIntrfDisable(DevIntrf_t *) {}
static void NvmMcuIntrfEnable(DevIntrf_t *) {}
static uint32_t NvmGetRate(DevIntrf_t *) { return 0; }
static uint32_t NvmSetRate(DevIntrf_t *, uint32_t Rate) { return Rate; }
static void NvmPowerOff(DevIntrf_t *) {}
static void *NvmGetHandle(DevIntrf_t *pDev) { return pDev->pDevData; }

bool NvmMcuIntrf::Init(DevIntrfEvtHandler_t EvtCB, bool bIntEn)
{
	memset(&s_NvmDev, 0, sizeof(s_NvmDev));
	memset(&s_Stat, 0, sizeof(s_Stat));

	// The whole object is the handle: DevIntrf_t is its first member, so a
	// transfer callback casts pDevData back to it and reaches the state
	// without knowing anything about this class.
	s_NvmDev.DevIntrf.pDevData = &s_NvmDev;
	s_NvmDev.DevIntrf.Type = DEVINTRF_TYPE_MEMCTRL;
	s_NvmDev.DevIntrf.Disable = NvmMcuIntrfDisable;
	s_NvmDev.DevIntrf.Enable = NvmMcuIntrfEnable;
	s_NvmDev.DevIntrf.GetRate = NvmGetRate;
	s_NvmDev.DevIntrf.SetRate = NvmSetRate;
	s_NvmDev.DevIntrf.StartRx = NvmStartRx;
	s_NvmDev.DevIntrf.RxData = NvmRxData;
	s_NvmDev.DevIntrf.StopRx = NvmStopRx;
	s_NvmDev.DevIntrf.StartTx = NvmStartTx;
	s_NvmDev.DevIntrf.TxData = NvmTxData;
	s_NvmDev.DevIntrf.TxSrData = NvmTxSrData;
	s_NvmDev.DevIntrf.StopTx = NvmStopTx;
	s_NvmDev.DevIntrf.PowerOff = NvmPowerOff;
	s_NvmDev.DevIntrf.GetHandle = NvmGetHandle;
	s_NvmDev.DevIntrf.MaxRetry = 1;
	s_NvmDev.DevIntrf.EnCnt = 1;

	// Both come from whoever built this, which is what owns the interface
	// configuration. The Nvm driver reads bIntEn to know whether a started
	// transfer completes by event; it does not write it. It used to: the
	// driver copied its own operation mode into the interface it was handed,
	// which configured somebody else's property and broke a bus that was
	// initialised the other way.
	s_NvmDev.DevIntrf.EvtCB = EvtCB;
	s_NvmDev.DevIntrf.bIntEn = bIntEn;
	atomic_flag_clear(&s_NvmDev.DevIntrf.bBusy);

	// One controller, so one interface on it, and this is that one. Recorded
	// here and nowhere else: which object the completion belongs to is fixed
	// for the life of the port, not something a transfer decides. Assigning
	// it in StartTx made a constant look like transfer state.
	
#if defined(NRFXLIB_SDC) && defined(NVM_INTRF_SOFTDEVICE) && !defined(NVM_INTRF_SD_RUNTIME)
	if (SdPresent())
	{
		// The SoftDevice arbitrates; the timeslot session is not needed and
		// MPSL must not be brought up beside it.
		return true;
	}
#endif

	return true;
}

void NvmMcuIntrfSetArbiter(NvmMcuIntrfArb_t pArb)
{
	s_pArbiter = pArb;
}

void NvmMcuIntrfGetStat(NvmMcuIntrfStat_t *pStat)
{
	if (pStat != nullptr)
	{
		*pStat = s_Stat;
	}
}

// Whether the memory has finished. The same question Nvm asks a serial NOR by
// reading WIP; here it is a controller register. Nvm polls it, this only
// answers, and NvmMcuIntrf never sees it.
//
// The nRF54L is left on the weak true. RRAM commits inside the transfer, the
// buffer is drained before CtrlWriteWords returns, and there is no busy period
// afterwards for anyone to wait on.
#if defined(NVM_INTRF_NVMC)
bool NvmMcuIsReady(void)
{
	return nrf_nvmc_ready_check(NRF_NVMC);
}
#endif

#if defined(NRF52840_XXAA)
// Limit each transfer only while the selected flash access mechanism
// requires arbitration. A SoftDevice image installed but not running
// does not own the NVMC, and MPSL controls access only when registered.
static uint32_t NvmMcuWriteChunkSize(void)
{
#ifdef NVM_INTRF_SOFTDEVICE
	if (SdRunning())
	{
		return 32U;
	}
#endif
	if (s_pArbiter != nullptr)
	{
		return 32U;
	}
	return NVM_INTRF_MAX_XFER;
}
#endif

bool NvmMcuCfgInit(NvmCfg_t &Cfg, uintptr_t BaseAddr, size_t Size)
{
	uint64_t deviceSize;

#if defined(NVM_INTRF_NVMC)
	uint32_t pageSize = nrf_ficr_codepagesize_get(NRF_FICR);
	uint32_t pageCount = nrf_ficr_codesize_get(NRF_FICR);

	deviceSize = (uint64_t)pageSize * (uint64_t)pageCount;
	if (pageSize == 0 || pageCount == 0 ||
		(BaseAddr % pageSize) != 0 || (Size % pageSize) != 0)
	{
		Cfg = {};

		return false;
	}
#elif defined(NVM_INTRF_MRAMC)
	if (!MramRange(BaseAddr, Size))
	{
		Cfg = {};
		return false;
	}
	deviceSize = NvmMcuCeiling();
#else
	deviceSize = NVM_INTRF_TOTAL_SIZE;
#endif

	if (Size == 0 || (uint64_t)BaseAddr > deviceSize ||
		(uint64_t)Size > deviceSize - (uint64_t)BaseAddr ||
		(BaseAddr % NVM_INTRF_WRITE_GRAN) != 0 ||
		(Size % NVM_INTRF_WRITE_GRAN) != 0)
	{
		Cfg = {};

		return false;
	}

	Cfg = {};
	Cfg.DevNo = 0;

	// Expose only the selected reserved allocation.
	Cfg.BaseAddr = BaseAddr;
	Cfg.TotalSize = Size;

#if defined(NVM_INTRF_NVMC)
	// Physical erase geometry was read above for validation.
	Cfg.EraseSize = pageSize;
#else
	// RRAM and MRAM overwrite in place without a separate erase step.
	// The logical sector is what a block consumer replaces at once.
	Cfg.EraseSize = 0;
	Cfg.SectorSize = NVM_INTRF_ERASE_SIZE;
#endif
	Cfg.PageSize = NVM_INTRF_MAX_XFER;		// maximum staged payload
#if defined(NRF52840_XXAA)
	Cfg.GetWriteChunkSize = NvmMcuWriteChunkSize;
#endif
	Cfg.WriteGran = NVM_INTRF_WRITE_GRAN;
	Cfg.AddrSize = NVM_INTRF_ADDR_SIZE;

	// The opcode says which operation the frame is, the way FlashEraseSector
	// puts one in front of the address. The driver fills these in for a medium
	// with a command protocol and leaves them alone for one without, and this
	// medium is the second kind, so state them here. Uniform frames matter:
	// an erase always has its opcode, so a read and a write must too or
	// this end cannot tell them apart.
	Cfg.RdCmd = { NVM_INTRF_CMD_READ, 0 };
	Cfg.WrCmd = { NVM_INTRF_CMD_WRITE, 0 };

	Cfg.WrProtPin = { -1, -1, 0, IOPINDIR_OUTPUT, IOPINRES_NONE, IOPINTYPE_NORMAL };

	return true;
}

// Where the memory the application owns ends. The default is the whole
// device. Weak: an S145 application overrides it from nrf_sdh.c, because the
// SoftDevice image sits at the top of the RRAM there and the application
// slot ends at the storage partition.
__attribute__((weak)) uint64_t NvmMcuCeiling(void)
{
#if defined(NVM_INTRF_NVMC)
	return (uint64_t)nrf_ficr_codepagesize_get(NRF_FICR) *
		   (uint64_t)nrf_ficr_codesize_get(NRF_FICR);
#elif defined(NVM_INTRF_MRAMC)
	uint32_t kb = NRF_FICR->INFO.MRAM;
	uint64_t size = NRF_MEMORY_FLASH_SIZE;

	if (kb != FICR_INFO_MRAM_MRAM_Unspecified && (uint64_t)kb * 1024U < size)
	{
		size = (uint64_t)kb * 1024U;
	}
	return NRF_MEMORY_FLASH_BASE + size;
#else
	return NVM_INTRF_TOTAL_SIZE;
#endif
}
