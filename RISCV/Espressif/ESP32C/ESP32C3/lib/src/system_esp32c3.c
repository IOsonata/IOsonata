/**-------------------------------------------------------------------------
@file	system_esp32c3.c

@brief	ESP32-C3 chip-specific SystemInit()

C3-specific policy and bring-up.  All INTMTX register addresses come
from the shared esp32xx_intmtx.h.  Anything chip-agnostic (clock tree,
matrix register layout) is in the cross-chip files.

----------------------------------------------------------------------------*/
#include <stdint.h>
#include <stddef.h>

#include "esp32xx.h"
#include "esp32xx_intmtx.h"
#include "esp32xx_uart.h"   // for ESP32_UART_INTR_SOURCE_UART0 / _UART1
#include "esp32xx_irq.h"

extern void Esp32SystemInit(void);
extern void RISCV_VectorTable(void);
void Esp32CpuClockInit(void);
void SystemOscInit(void);

/* Scheduler references are weak so the MCU archive also links bare metal. */
extern volatile uint32_t *g_TaktSoftIntReg __attribute__((weak));
extern uint32_t g_TaktSoftIntTrigVal __attribute__((weak));
extern uint32_t g_TaktSoftIntClrVal __attribute__((weak));
extern uint32_t g_TaktRiscvIsrTest __attribute__((weak));

/* ESP32-C3 TRM: SYSREG 16.13, interrupt-matrix source table 8.2.
 * CPU input 3 matches the generic RV32 MSIP entry; it is not a CLINT. */
#define ESP32C3_SOFT_INT_REG ((volatile uint32_t *)0x600C0028UL)
#define ESP32C3_SOFT_INT_SOURCE 50U
#define ESP32C3_SOFT_INT_CPU 3U

#define ESP32C3_INTMTX_DISABLED_INUM    0U  //!< CPU INT 0 == "disabled" per TRM.

volatile uintptr_t g_Esp32C3VectorBase;
volatile uintptr_t g_Esp32C3MtvecWritten;
volatile uintptr_t g_Esp32C3MtvecReadback;
volatile uint32_t  g_Esp32C3VectorRangeError;

void SystemInit(void)
{
    Esp32SystemInit();
	Esp32CpuClockInit();
	SystemOscInit();

    uintptr_t vt = (uintptr_t)RISCV_VectorTable;
    g_Esp32C3VectorBase = vt;

    // ESP32-C3 mtvec BASE must be 256-byte aligned. The vector object is
    // aligned in Vectors_esp32c3.c and kept first in .iram.text by the linker.
    // Do not silently round a bad address down; that sends interrupts into
    // unrelated code before the table.
    if (((vt & 0xFFUL) != 0U) || (vt < 0x40380000UL) || (vt >= 0x40384000UL))
    {
        g_Esp32C3VectorRangeError = 1U;
        while (1)
        {
            __asm volatile("nop");
        }
    }

    __asm volatile("csrci mstatus, 0x8" ::: "memory");

    // Reset CPU interrupt inputs before drivers attach their sources.
    // Register addresses come from esp32xx_intmtx.h so this stays in
    // sync with the cross-chip header.
    ESP32_INTMTX_CLOCK_GATE_REG = 1U;
    ESP32_CPU_INT_ENABLE_REG    = 0U;
    ESP32_CPU_INT_TYPE_REG      = 0U;            // 0 = level for all lines
    ESP32_CPU_INT_CLEAR_REG     = 0xFFFFFFFFUL;  // pulse: assert
    ESP32_CPU_INT_CLEAR_REG     = 0U;            // pulse: release
    ESP32_CPU_INT_THRESH_REG    = 0U;

    // ROM may leave UART console sources routed to CPU interrupt 5. Clear
    // the UART source map registers before the UART driver installs its
    // own handlers.  TRM defines a zero source map value as disabled.
    ESP32_INTMTX_SOURCE_MAP_REG(ESP32_UART_INTR_SOURCE_UART0) = ESP32C3_INTMTX_DISABLED_INUM;
    ESP32_INTMTX_SOURCE_MAP_REG(ESP32_UART_INTR_SOURCE_UART1) = ESP32C3_INTMTX_DISABLED_INUM;
    __asm volatile ("fence iorw, iorw" ::: "memory");

    // Bit 0 of mtvec selects vectored mode.
    uintptr_t mtvec = vt | 1UL;
    g_Esp32C3MtvecWritten = mtvec;
    __asm volatile("csrw mtvec, %0" : : "r"(mtvec) : "memory");
    __asm volatile("csrr %0, mtvec" : "=r"(g_Esp32C3MtvecReadback));
}

/* Reserve the software-interrupt input and map the scheduler priority.
 * The generic RV32 library owns the tick timer. */
int TaktRiscvIrqInit(uint32_t TickPriority)
{
	uint32_t source;
	uint32_t priority;

	__asm__ volatile ("csrci mstatus, 8" ::: "memory");
	if (&g_TaktSoftIntReg == NULL || &g_TaktSoftIntTrigVal == NULL ||
		&g_TaktSoftIntClrVal == NULL || &g_TaktRiscvIsrTest == NULL)
	{
		return -1;
	}
	if ((uintptr_t)g_TaktSoftIntReg != 0x02000000UL &&
		g_TaktSoftIntReg != ESP32C3_SOFT_INT_REG)
	{
		return -1;
	}
	for (source = 0U; source < ESP32_INTMTX_NUM_SOURCES; source++)
	{
		if (source != ESP32C3_SOFT_INT_SOURCE &&
			ESP32_INTMTX_SOURCE_MAP_REG(source) == ESP32C3_SOFT_INT_CPU)
		{
			return -1;
		}
	}
	g_TaktSoftIntReg = ESP32C3_SOFT_INT_REG;
	g_TaktSoftIntTrigVal = 1U;
	g_TaktSoftIntClrVal = 0U;
	*g_TaktSoftIntReg = 0U;
	g_TaktRiscvIsrTest = 2U; // TAKT_RISCV_ISR_TEST_MPP
	__asm__ volatile ("csrc mstatus, %0" :: "r"(0x1800U) : "memory");
	if (!Esp32RouteSourceIrq(ESP32C3_SOFT_INT_SOURCE, ESP32C3_SOFT_INT_CPU, 1U))
	{
		return -1;
	}
	priority = TickPriority > 31U ? 31U : TickPriority;
	return priority == 0U ? 2 : (int)((priority * 15U + 30U) / 31U);
}
