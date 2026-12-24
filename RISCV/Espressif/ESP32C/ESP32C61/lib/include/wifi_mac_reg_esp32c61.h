/**-------------------------------------------------------------------------
@file	wifi_mac_reg_esp32c61.h

@brief	ESP32-C61 and C5 Wi-Fi MAC register map (MAC version 3) for the packet engine.

The C61 and C5 MAC is MAC version 3 (ESP-IDF SOC_WIFI_MAC_VERSION_NUM, 2 on
the C6). Offsets, values and initialization tables come from the functions
of the pinned C61 and C5 libpp named with each entry: some C6 registers
moved and a few vendor values differ. MAC_C61_C5 selects the value of the
chip where the C61 and C5 differ. Included by wifi_mac_packet_esp32c6.cpp
only.

@author	Hoang Nguyen Hoan
@date	Dec. 24, 2026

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

#ifndef __WIFI_MAC_REG_ESP32C61_H__
#define __WIFI_MAC_REG_ESP32C61_H__

#define MAC_VERSION_3
#if defined(ESP32C5)
#define MAC_C61_C5(C61, C5)  (C5)
#define MAC_CHIP             "C5"
// phy_get_max_pwr bytes per rate: TX power, response power, and the power the
// C5 MAC takes for its trigger based and HT response tables
#define MAC_POWER_BYTES      3U
#define MAC_POWER_HE         2U
// The C5 runs on a 40 or 48 MHz crystal
#define MAC_XTAL_OK(Mhz)     ((Mhz) == 40 || (Mhz) == 48)
#else
#define MAC_C61_C5(C61, C5)  (C61)
#define MAC_CHIP             "C61"
#define MAC_POWER_BYTES      2U
#define MAC_POWER_HE         0U
#define MAC_XTAL_OK(Mhz)     ((Mhz) == 40)
#endif

#define MAC_BASE             0x600A4000U
#define MAC_RX_CONTROL       0x080U
#define MAC_RX_BASE          0x084U
#define MAC_RX_NEXT          0x088U
#define MAC_RX_LAST          0x08CU
#define MAC_CONTROL          0xC00U
#define MAC_IRQ_ENABLE       0xC40U
#define MAC_IRQ_RAW          0xC44U
#define MAC_IRQ_EVENT        0xC48U
#define MAC_IRQ_CLEAR        0xC4CU
#define MAC_ADDRESS_HIGH     0xC70U
#define MAC_BLOCK_CONTROL    0xCA8U
#define MAC_BLOCK_STOP_MASK  0x00FF1000U
#define MAC_BLOCK_BUSY_MASK  0x0000E000U
#define MAC_TX_ERROR_CLEAR   0xCACU
#define MAC_TX_ERROR         0xCB0U
#define MAC_TX_DONE_CLEAR    0xCB4U
#define MAC_TX_DONE          0xCB8U
#define MAC_TX_QUEUE         0xD6CU
#define MAC_READY            0xDDCU
#define MAC_IRQ_RX           (1U << 14)
#define MAC_IRQ_TX           (1U << 7)
#define MAC_IRQ_TX_COLLISION (1U << 8)
#define MAC_IRQ_TX_LIFETIME  (1U << 19)
#define MAC_RX_ENABLE        (1U << 31)
#define MAC_RX_RELOAD        1U
// DMA descriptor control word: fourteen-bit size and length, not the older
// ESP32 twelve-bit layout
#define MAC_DMA_OWNER        (1U << 31)
#define MAC_DMA_EOF          (1U << 30)
#define MAC_DMA_SIZE_MASK    0x3FFFU
// Transmit slot of queue 0 (slot n at these offsets minus n times the
// stride). The slot has one more register after +14B8 than on the C6.
#define MAC_TX_PLCP          0x14B0U
#define MAC_TX_PRIORITY      0x14B8U
#define MAC_TX_HTSIG         0x14C0U
#define MAC_TX_POWER         0x14D8U
#define MAC_TX_AMPDU         0x14DCU
#define MAC_TX_LENGTH        0x14E4U
#define MAC_TX_RTS           0x14E8U
#define MAC_TX_DURATION      0x14ECU
#define MAC_TX_RESULT        0x1514U
#define MAC_TX_SLOT_STRIDE   120U
// Block ack that answered queue 0, hal_mac_tx_get_blockack: starting
// sequence number in bits 15:4, then the bitmap, bits 0 to 31 and 32 to 63
#define MAC_TX_BA_SEQUENCE   0x1508U
#define MAC_TX_BA_LOW        0x1504U
#define MAC_TX_BA_HIGH       0x1500U
#define MAC_CRYPTO_CONTROL   0x800U
#define MAC_KEY_VALID        0x814U
#define MAC_KEY_TABLE        0x1800U
#define MAC_KEY_STRIDE       40U
// hal_crypto_enable value for CCMP on interface 0
#define MAC_CRYPTO_CCMP      0x00030103U
// Block ack agreements for received frames, hal_agreement_add_rx_ba: entry n
// at the offsets below minus the stride times n
#define MAC_BA_CONFIG        0x274U
#define MAC_BA_PEER_HIGH     0x278U
#define MAC_BA_PEER_LOW      0x27CU
#define MAC_BA_SSN           0x284U
#define MAC_BA_CLEAR0        0x28CU
#define MAC_BA_CLEAR1        0x294U
#define MAC_BA_USED          0x298U
#define MAC_BA_STRIDE        36U
#define MAC_BA_ENABLE        0xC0000001U
// Receive filters of hal_init: type, value and mask of filter n at these
// offsets plus 4 times n, then their enables
#define MAC_FILTER_TYPE      0x124U
#define MAC_FILTER_VALUE     0x140U
#define MAC_FILTER_MASK      0x15CU
#define MAC_FILTER_ENABLE    0x120U
// hal_mac_disable_low_rate: response rates of the two rate sets, OFDM codes
// 6, 12 and 24 Mbit/s and DSSS codes 1 and 2 Mbit/s
#define MAC_ACK_OFDM0        0x44CU
#define MAC_ACK_DSSS0        0x450U
#define MAC_ACK_OFDM1        0x458U
#define MAC_ACK_DSSS1        0x45CU
// Bits of the receive policy +098 cleared at start: the receive parser counts
// no channel estimate, so the CSI capture enable (bit 23, vendor
// hal_mac_set_csi) stays clear
#define MAC_RX_POLICY_CLEAR  0x00800000U
// hal_attenna_init register
#define MAC_ANTENNA          0x2B0U
// hal_coex_pti_init bits of +DD8: hal_init also sets bit 4
#define MAC_COEX_PTI         0x30U
// hal_init_tb_power entries (+438 bytes 0 and 1 the last)
#define MAC_TB_POWER_COUNT   10U
// hal_timer_update_by_rtc register and its RTC conversion bit
#define MAC_RTC_TIMER        0x600AD830U
#define MAC_RTC_TIMER_ON     0x08000000U
// hal_init_bf: fixed value of +DE0 bits 31:20, with no PHY register write
#define MAC_BF_REPORT        MAC_C61_C5(0x01600000U, 0x69000000U)
// Modem syscon clock registers
#define MAC_SYSCON           0x600A9C00U
// Modem SRAM window of System Core (system_esp32_pcr.c)
#define MAC_SRAM_START       0x40808000U
#define MAC_SRAM_END         MAC_C61_C5(0x40850000U, 0x40860000U)
// dbg_read_rx_count: the counters from C6 offset 0x354 on are 12 bytes
// higher
#define MAC_RX_COUNTER(C6)   ((C6) >= 0x354U ? (C6) + 12U : (C6))

// Initialization tables: entries {offset, bits cleared, bits set}, applied in
// order as read-modify-writes
#if defined(ESP32C5)
// The C5 hal_init_bf also sets +C78 bit 26 and clears bits 28:27
#define MAC_HE_SETTINGS_C5   {0xC78, 0, 0x04000000}, {0xC78, 0x18000000, 0},
#else
#define MAC_HE_SETTINGS_C5
#endif

// Common physical-chip timing, ACK rate map, watchdog and RX policy of
// mac_txrx_init, hal_he_set_mac_delay and hal_he_set_bbrxhung_time. The
// +0F8 block of the C6 is 4 higher. hal_he_set_mac_delay adds a random 0 to
// 10 to the two delays in bits 9:0 of +C58 and 30:21 of +C54; the values
// here add zero.
#define MAC_COMMON_SETTINGS { \
	{0xC8C, 0, 0x8080A000}, {0xC8C, 0, 0x00001000}, \
	{0xC8C, 0, 0x10000000}, {0xC98, 8, 0}, \
	{0x0FC, 0xFFFF0000, 0}, {0x100, 0xFFFF0000, 0}, \
	{0x104, 0xFFFF0000, 0}, {0x108, 0xFFFF0000, 0}, \
	{0x0FC, 0, 0x01000000}, {0x100, 0, 0x01000000}, \
	{0x0FC, 0, 0x04000000}, {0x100, 0, 0x04000000}, \
	{0xC8C, 0, 0x200}, {0x114, 0, 1}, {0x114, 0, 0x10}, \
	{0x118, 0, 0x80000000}, {0x118, 0x0FF00000, 0x01B00000}, \
	{0xC9C, 0, 3}, \
	{0xC58, 0x001FFC00, MAC_C61_C5(0x000EE400, 0x000F0000)}, \
	{0xC58, 0x3FF, MAC_C61_C5(0xF5, 0x100)}, \
	{0xC58, 0x7FE00000, 0x0BC00000}, \
	{0xC54, 0x7FE00000, MAC_C61_C5(0x1F400000, 0x20200000)}, \
	{0xC54, 0x001FFC00, 0x0009D800}, \
	{0xC1C, 0xFFF, 0x0F}, {0xC1C, 0, 0x80000000}, \
	{0xC1C, 0, 0x40000000}, \
	{0xC20, 0xFFF, 0xF0}, {0xC24, 0xFFF, 0xF0}, \
	{0xCA4, 0xF0, 0x40}, \
	{0xC60, 0, 0x7FFF0000}, {0xC60, 0, 0x80000000}, \
	{0x308, 0, 2}, \
}

// hal_he_init, hal_init_bf and hal_he_set_bf_report_rate, in their order.
// hal_init has no second interface setup (C6 +0E0, +02C and +034).
#define MAC_HE_SETTINGS { \
	{0xC80, 0x80000000, 0}, {0xC80, 0x40000000, 0}, \
	{0xC78, 0x00200000, 0}, {0xC78, 0x00800000, 0}, \
	{0xC78, 0, 0x00080000}, {0xC78, 0xFF00, 0x7100}, \
	{0xC78, 0xFE, 0x20}, {0xC78, 0x70000, 0x50000}, \
	{0xC78, 0, 0x02000000}, \
	{0x480, 0, 0x80000000}, {0x47C, 0xFFF000, 0x801000}, \
	MAC_HE_SETTINGS_C5 \
	{0x09C, 4, 0}, {0x09C, 0, 8}, \
	{0x464, 0x07FFFFFF, 0x00804020}, \
	{0x110, 0xC0000, 0x80000}, \
	{0x048, 0x1F8, 0x1E0}, \
	{0xC2C, 0, 0x1000}, \
	{0xE00, 0, 0x8000}, {0xE00, 0x4000, 0}, \
	{0xC7C, 0, 0x400}, \
	{0x404, 0xFFFFFFFF, 0x80808080}, \
	{0x400, 0x3F0, 0x350}, \
	{0xC80, 0xFF8, 0xBE0}, \
	{0xD60, 0x40000000, 0}, {0xD50, 0x40000000, 0}, \
	{0xD40, 0x40000000, 0}, {0xD30, 0x40000000, 0}, \
	{0xC98, 0, 4}, {0xCBC, 0, 0x80000000}, \
	{0xC88, 0, 2}, {0xC88, 0, 1}, {0x2B8, 0xC0000000, 0x40000000}, \
	{0x038, 0, 0x400000}, {0x038, 0x3FF800, 0x3FE800}, \
	{0x03C, 0, 0x800}, {0x03C, 0x7FF, 0}, \
	{0x03C, 0, 0x800000}, {0x03C, 0x7FF000, 0}, \
	{0xC84, 0xFFFC0000, (7U << 25) | (31U << 18)}, \
	{0x400, 0, 0x20000}, \
	{0x10C, 1, 0}, {0xC7C, 0x40000, 0}, \
	{0x020, 0x100, 0}, {0x020, 0x20000, 0}, \
	{0x020, 0, 0x1FE00}, {0x020, 0xFF, 0}, {0x028, 0xFF0000, 0}, \
}

#endif // __WIFI_MAC_REG_ESP32C61_H__
