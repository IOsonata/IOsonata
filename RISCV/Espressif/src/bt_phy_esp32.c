/* SPDX-License-Identifier: MIT */
/* Cold start of the shared RF PHY and Bluetooth baseband, ESP-IDF v5.5.1. */
#include <stdbool.h>
#include <stdint.h>
#include "esp32xx.h"
#include "esp32_bt_phy.h"
#include "bt_phy_init_esp32.h"

/* ESP-IDF v5.5.1 esp_phy_init.h and esp_private/phy.h */
#define PHY_RF_CAL_FULL 2
#define ESP_CAL_DATA_CHECK_FAIL 1

#define REG32(Addr) (*(volatile uint32_t *)(Addr))
#define EFUSE_MAC_LOW	REG32(ESP32_EFUSE_BASE + 0x44U)
#define EFUSE_MAC_HIGH	REG32(ESP32_EFUSE_BASE + 0x48U)

typedef struct {
	uint8_t Version[4];
	uint8_t Mac[6];
	uint8_t Calibration[1894];
} Esp32PhyCalibration_t;

extern void phy_init_param_set(uint8_t mode);
extern void phy_bbpll_en_usb(bool enable);
extern int register_chipv7_phy(const uint8_t *init, Esp32PhyCalibration_t *cal, int mode);
extern void bt_bb_v2_init_cmplx(int print_version);
extern char *get_phy_version_str(void);

static Esp32PhyCalibration_t s_Calibration __attribute__((aligned(4)));
static bool s_Ready;

#if defined(ESP32C3)

#define RTC_MODEM_POWER	REG32(ESP32_LP_MGNT_BASE + 0x88U)
#define RTC_MODEM_ISO	REG32(ESP32_LP_MGNT_BASE + 0x8CU)
#define MODEM_CLOCK	REG32(ESP32_SYSCON_BASE + 0x14U)
#define MODEM_RESET	REG32(ESP32_SYSCON_BASE + 0x18U)

extern void esp_rom_delay_us(uint32_t us);

static void Esp32BtPhyClockEnable(void)
{
	const uint32_t reset = 0x2A1FU; /* BB, FE, MAC and their registers */

	RTC_MODEM_POWER &= ~((1U << 17) | (1U << 11));
	esp_rom_delay_us(10);
	MODEM_CLOCK |= 0x00FB9FCFU;
	MODEM_RESET |= reset;
	MODEM_RESET &= ~reset;
	RTC_MODEM_ISO &= ~((1U << 28) | (1U << 22));
}

#elif defined(ESP32C6)

#define MODEM_SYSCON	0x600A9800U
#define MODEM_LPCON	0x600AF000U
#define MODEM_CLK_CONF	REG32(MODEM_SYSCON + 0x04U)
#define MODEM_CLK_CONF1	REG32(MODEM_SYSCON + 0x14U)
#define MODEM_CAL_CLOCKS	0x1FFU

/* ROM PHY callback. The C6 uses a 40 MHz crystal at both CPU speeds. */
int rtc_clk_xtal_freq_get(void)
{
	return 40;
}

static void Esp32BtPhyClockEnable(void)
{
	/* PMU active mode selects code 2. Enable that code in each used
	 * modem domain without changing the light/deep sleep policies. */
	REG32(ESP32_PMU_BASE + 0x0CU) = (REG32(ESP32_PMU_BASE + 0x0CU) & ~(3U << 30)) | (2U << 30);
	REG32(MODEM_SYSCON + 0x0CU) |= 0x44444000U;
	REG32(MODEM_LPCON + 0x20U) |= 0x44400000U;
	REG32(ESP32_PMU_BASE + 0xDCU) = 1U << 31;
	REG32(ESP32_PMU_BASE + 0xD0U) = 1U << 28;

	/* Analog I2C master at 160 MHz, coexistence, BT security, timer,
	 * modem APB, radio front end and BT baseband clocks. */
	REG32(MODEM_LPCON + 0x10U) |= 1U;
	REG32(MODEM_LPCON + 0x18U) |= 6U;
	MODEM_CLK_CONF |= (1U << 22) | (0x3FU << 25);
	MODEM_CLK_CONF1 |= 0x7E000U;
}
#else
#error Unsupported ESP32 BLE PHY
#endif

const char *Esp32BtPhyVersion(void)
{
	return get_phy_version_str();
}

int Esp32BtPhyInit(void)
{
	uint32_t lo;
	uint32_t hi;
	int status;
#if defined(ESP32C6)
	uint32_t calClocks;
#endif

	if (s_Ready)
	{
		return 0;
	}
	lo = EFUSE_MAC_LOW;
	hi = EFUSE_MAC_HIGH;
	s_Calibration.Mac[0] = hi >> 8;
	s_Calibration.Mac[1] = hi;
	s_Calibration.Mac[2] = lo >> 24;
	s_Calibration.Mac[3] = lo >> 16;
	s_Calibration.Mac[4] = lo >> 8;
	s_Calibration.Mac[5] = lo;

	Esp32BtPhyClockEnable();
#if defined(ESP32C6)
	calClocks = MODEM_CLK_CONF1 & MODEM_CAL_CLOCKS;
	MODEM_CLK_CONF1 |= MODEM_CAL_CLOCKS;
#endif
	phy_init_param_set(1);
	phy_bbpll_en_usb(true);
	status = register_chipv7_phy(s_PhyInit, &s_Calibration, PHY_RF_CAL_FULL);
#if defined(ESP32C6)
	MODEM_CLK_CONF1 = (MODEM_CLK_CONF1 & ~MODEM_CAL_CLOCKS) | calClocks;
#endif
	/* The check applies to the input calibration record. On cold boot
	 * we supply no saved record and full calibration produces a new one. */
	if (status != 0 && status != ESP_CAL_DATA_CHECK_FAIL)
	{
		return status;
	}

	bt_bb_v2_init_cmplx(0);
	s_Ready = true;
	return 0;
}
