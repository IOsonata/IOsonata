// Host declarations for the unchanged clock/IRQ surroundings of nrf_mpsl.cpp.
// Timeslot types and constants come from the installed Nordic SDK header.
#pragma once
#include <stdint.h>

enum { SWI00_IRQn, SWI5_EGU5_IRQn, CLOCK_POWER_IRQn, RADIO_0_IRQn,
	MPSL_HIGH_IRQ_PRIORITY = 0, OSC_TYPE_RC, OSC_TYPE_XTAL };
struct HostRegs {
	uint32_t MODE;
	uint32_t TASKS_START;
	uint32_t EVENTS_CTTO;
	uint32_t CTIV;
	uint32_t INTENSET;
	uint32_t TASKS_CTSTART;
};
extern HostRegs g_Regs;
#define NRF_GRTC (&g_Regs)
#define NRF_CLOCK (&g_Regs)
#define CLOCK_INTENSET_CTTO_Msk 1
#define NRF_POWER_HAS_CONST_LATENCY 0
#define __DMB() ((void)0)
#define __SEV() ((void)0)
uint32_t __get_IPSR(void);
void NVIC_SetPendingIRQ(int Irq);
void NVIC_SetPriority(int Irq, uint32_t Priority);
void NVIC_EnableIRQ(int Irq);
void usDelay(uint32_t Us);

struct OscDesc_t {
	int Type;
	uint32_t Accuracy;
};
const OscDesc_t *GetLowFreqOscDesc(void);

enum { MPSL_CLOCK_LF_SRC_RC, MPSL_CLOCK_LF_SRC_XTAL,
	MPSL_RECOMMENDED_RC_CTIV, MPSL_RECOMMENDED_RC_TEMP_CTIV,
	MPSL_DEFAULT_SKIP_WAIT_LFCLK_STARTED = 0,
	MPSL_CLOCK_HF_LATENCY_TYPICAL, MPSL_CLOCK_HF_LATENCY_WORST_CASE,
	MPSL_CLOCK_HF_SRC_XO };
typedef int mpsl_clock_evt_type_t;
struct mpsl_clock_lfclk_cfg_t {
	int source;
	int rc_ctiv;
	int rc_temp_ctiv;
	uint32_t accuracy_ppm;
	bool skip_wait_lfclk_started;
};
struct mpsl_clock_lfclk_ctrl_source_t {
	int32_t (*lfclk_wait)(void);
	void (*lfclk_calibration_start)(void);
	bool (*lfclk_calibration_is_enabled)(void);
	int32_t (*lfclk_request)(void);
	int32_t (*lfclk_release)(void);
	uint32_t accuracy_ppm;
	bool skip_wait_lfclk_started;
};
struct mpsl_clock_hfclk_ctrl_source_t {
	void (*hfclk_request)(void);
	void (*hfclk_release)(void);
	bool (*hfclk_is_running)(void);
	uint32_t startup_time_us;
};
int32_t mpsl_clock_ctrl_source_register(const mpsl_clock_lfclk_ctrl_source_t *,
	const mpsl_clock_hfclk_ctrl_source_t *);
int32_t mpsl_clock_ctrl_source_unregister(void);
int32_t mpsl_init(const mpsl_clock_lfclk_cfg_t *, int,
	void (*)(const char *, uint32_t));
bool mpsl_is_initialized(void);
void mpsl_fem_init(void);
void mpsl_low_priority_process(void);
int32_t mpsl_clock_hfclk_latency_set(uint32_t);
int32_t mpsl_clock_hfclk_src_release(int);
int32_t mpsl_clock_hfclk_src_request(int, void (*)(mpsl_clock_evt_type_t));
int32_t mpsl_clock_hfclk_src_is_running(int, uint32_t *);
void MPSL_IRQ_RADIO_Handler(void);
void MPSL_IRQ_CLOCK_Handler(void);
void MPSL_IRQ_RTC0_Handler(void);
void MPSL_IRQ_TIMER0_Handler(void);
