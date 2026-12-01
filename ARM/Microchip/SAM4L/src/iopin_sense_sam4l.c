/* SAM4L GPIO sense and Backup wake inputs. Copyright (c) 2026 I-SYST inc. MIT License. */
#include "sam4l_power.h"

// Backup wake inputs from datasheet 42023H, table 11-3.
static const struct {
	int Port;
	int Pin;
	uint32_t Mask;
} s_Sam4lBackupPins[] = {
#if defined(SAM4LCXB) || defined(SAM4LSXB) || defined(SAM4LCXC) || defined(SAM4LSXC)
	{ IOPORTB, 1, 1UL << 0 },
#endif
	{ IOPORTA, 6, 1UL << 1 },
	{ IOPORTA, 4, 1UL << 2 },
	{ IOPORTA, 5, 1UL << 3 },
	{ IOPORTA, 7, 1UL << 4 },
#if defined(SAM4LCXC) || defined(SAM4LSXC)
	{ IOPORTC, 3, 1UL << 5 },
	{ IOPORTC, 4, 1UL << 6 },
	{ IOPORTC, 5, 1UL << 7 },
	{ IOPORTC, 6, 1UL << 8 },
#endif
};

void Sam4lGpioSense(int PortNo, int PinNo, IOPINSENSE Sense)
{
	GpioPort *reg;
	uint32_t pinmask;

	if ((unsigned)PortNo >= 3U || (unsigned)PinNo >= 32U)
	{
		return;
	}

	reg = &SAM4L_GPIO->GPIO_PORT[PortNo];
	pinmask = 1UL << PinNo;
	reg->GPIO_GFERS = pinmask;	// Enable glitch filter

	switch (Sense)
	{
		case IOPINSENSE_LOW_TRANSITION:
			reg->GPIO_IMR0C = pinmask;
			reg->GPIO_IMR1S = pinmask;
			break;
		case IOPINSENSE_HIGH_TRANSITION:
			reg->GPIO_IMR0S = pinmask;
			reg->GPIO_IMR1C = pinmask;
			break;
		case IOPINSENSE_TOGGLE:
			reg->GPIO_IMR0C = pinmask;
			reg->GPIO_IMR1C = pinmask;
			break;
		default:
			break;
	}
}

static void Sam4lBackupPinSense(int PortNo, int PinNo, IOPINSENSE Sense)
{
	uint32_t bit = 0;
	uint32_t state;
	unsigned i;

	if (Sense != IOPINSENSE_DISABLE && Sense != IOPINSENSE_LOW_TRANSITION &&
			Sense != IOPINSENSE_HIGH_TRANSITION)
	{
		return;
	}
	for (i = 0; i < sizeof(s_Sam4lBackupPins) / sizeof(s_Sam4lBackupPins[0]); i++)
	{
		if (s_Sam4lBackupPins[i].Port == PortNo && s_Sam4lBackupPins[i].Pin == PinNo)
		{
			bit = s_Sam4lBackupPins[i].Mask;
			break;
		}
	}
	if (bit == 0)
	{
		return;
	}
	state = DisableInterrupt();
	Sam4lPowerClockEnable(PM_PBDMASK_BPM | PM_PBDMASK_EIC);
	// Backup pin routing survives a Backup wake; SRAM ownership does not.
	// Reuse a routed wake line, but leave an ordinary EIC user's line alone.
	if ((SAM4L_EIC->EIC_CTRL & bit) && !(SAM4L_BPM->BPM_BKUPPMUX & bit))
	{
		EnableInterrupt(state);
		return;
	}
	SAM4L_EIC->EIC_DIS = bit;
	SAM4L_EIC->EIC_IDR = bit;
	if (Sense == IOPINSENSE_DISABLE)
	{
		SAM4L_BPM->BPM_BKUPPMUX &= ~bit;
		// Keep the shared EIC wake enable for any other configured line.
		EnableInterrupt(state);
		return;
	}
	SAM4L_EIC->EIC_MODE |= bit;
	SAM4L_EIC->EIC_ASYNC |= bit;
	SAM4L_EIC->EIC_FILTER &= ~bit;
	if (Sense == IOPINSENSE_HIGH_TRANSITION)
	{
		SAM4L_EIC->EIC_LEVEL |= bit;
	}
	else
	{
		SAM4L_EIC->EIC_LEVEL &= ~bit;
	}
	// Datasheet 21.6.5 requires IMR for wakeup. The NVIC interrupt is
	// left disabled: Backup wake resets the core instead of calling an ISR.
	SAM4L_EIC->EIC_ICR = bit;
	SAM4L_BPM->BPM_BKUPPMUX |= bit;
	SAM4L_BPM->BPM_BKUPWEN |= SAM4L_BACKUP_WAKE_EIC;
	SAM4L_EIC->EIC_IER = bit;
	SAM4L_EIC->EIC_EN = bit;
	EnableInterrupt(state);
}

// GPIO edge selection and the dedicated Backup input share the pin sense.
void IOPinSetSense(int PortNo, int PinNo, IOPINSENSE Sense)
{
	Sam4lGpioSense(PortNo, PinNo, Sense);
	Sam4lBackupPinSense(PortNo, PinNo, Sense);
}
