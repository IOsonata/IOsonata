/**-------------------------------------------------------------------------
@file	wifi_mac_reg_esp32c6.h

@brief	ESP32-C6 Wi-Fi MAC register map (MAC version 2) for the packet engine.

Offsets, values and initialization tables of the C6 MAC, from the functions
of the pinned C6 libpp named with each entry. Included by
wifi_mac_packet_esp32c6.cpp only.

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

#ifndef __WIFI_MAC_REG_ESP32C6_H__
#define __WIFI_MAC_REG_ESP32C6_H__

#define MAC_CHIP             "C6"
// phy_get_max_pwr bytes per rate: TX power and response power. The trigger
// based and HT response power tables take byte MAC_POWER_HE.
#define MAC_POWER_BYTES      2U
#define MAC_POWER_HE         0U
#define MAC_XTAL_OK(Mhz)     ((Mhz) == 40)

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
#define MAC_BLOCK_BUSY_MASK  0x00006000U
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
// stride)
#define MAC_TX_PLCP          0x1488U
#define MAC_TX_PRIORITY      0x1490U
#define MAC_TX_HTSIG         0x1494U
#define MAC_TX_POWER         0x14ACU
#define MAC_TX_AMPDU         0x14B0U
#define MAC_TX_LENGTH        0x14B8U
#define MAC_TX_RTS           0x14BCU
#define MAC_TX_DURATION      0x14C0U
#define MAC_TX_RESULT        0x14E8U
#define MAC_TX_SLOT_STRIDE   116U
// Block ack that answered queue 0, hal_mac_tx_get_blockack: starting
// sequence number in bits 15:4, then the bitmap, bits 0 to 31 and 32 to 63
#define MAC_TX_BA_SEQUENCE   0x14DCU
#define MAC_TX_BA_LOW        0x14D8U
#define MAC_TX_BA_HIGH       0x14D4U
#define MAC_CRYPTO_CONTROL   0x800U
#define MAC_KEY_VALID        0x814U
#define MAC_KEY_TABLE        0x1800U
#define MAC_KEY_STRIDE       40U
// hal_crypto_enable value for CCMP on interface 0
#define MAC_CRYPTO_CCMP      0x00030103U
// Block ack agreements for received frames, hal_agreement_add_rx_ba: entry n
// at the offsets below minus the stride times n
#define MAC_BA_CONFIG        0x290U
#define MAC_BA_PEER_HIGH     0x294U
#define MAC_BA_PEER_LOW      0x298U
#define MAC_BA_SSN           0x2A0U
#define MAC_BA_CLEAR0        0x2A8U
#define MAC_BA_CLEAR1        0x2B0U
#define MAC_BA_USED          0x2B4U
#define MAC_BA_STRIDE        40U
#define MAC_BA_ENABLE        0xC0000005U
// Receive filters of hal_init: type, value and mask of filter n at these
// offsets plus 4 times n, then their enables
#define MAC_FILTER_TYPE      0x120U
#define MAC_FILTER_VALUE     0x13CU
#define MAC_FILTER_MASK      0x158U
#define MAC_FILTER_ENABLE    0x11CU
// hal_mac_disable_low_rate: response rates of the two rate sets, OFDM codes
// 6, 12 and 24 Mbit/s and DSSS codes 1 and 2 Mbit/s
#define MAC_ACK_OFDM0        0x440U
#define MAC_ACK_DSSS0        0x444U
#define MAC_ACK_OFDM1        0x44CU
#define MAC_ACK_DSSS1        0x450U
// Bits of the receive policy +098 cleared at start: the channel estimate
// capture (CSI) stays as it is on the C6
#define MAC_RX_POLICY_CLEAR  0U
// hal_attenna_init register
#define MAC_ANTENNA          0x2CCU
// hal_coex_pti_init bits of +DD8
#define MAC_COEX_PTI         0x20U
// hal_init_tb_power entries
#define MAC_TB_POWER_COUNT   12U
// hal_timer_update_by_rtc register and its RTC conversion bit
#define MAC_RTC_TIMER        0x600AD030U
#define MAC_RTC_TIMER_ON     0x08000000U
// Modem syscon clock registers
#define MAC_SYSCON           0x600A9800U
// Modem SRAM window of System Core (system_esp32_pcr.c)
#define MAC_SRAM_START       0x40810000U
#define MAC_SRAM_END         0x40880000U
// dbg_read_rx_count counters
#define MAC_RX_COUNTER(C6)   (C6)

// Initialization tables: entries {offset, bits cleared, bits set}, applied in
// order as read-modify-writes
// Common physical-chip timing, ACK rate map, watchdog and RX policy of
// mac_txrx_init, hal_he_set_mac_delay and hal_he_set_bbrxhung_time
#define MAC_COMMON_SETTINGS { \
	{0xC8C, 0, 0x8080A000}, {0xC8C, 0, 0x00001000}, \
	{0xC8C, 0, 0x10000000}, {0xC98, 8, 0}, \
	{0x0F8, 0xFFFF0000, 0}, {0x0FC, 0xFFFF0000, 0}, \
	{0x100, 0xFFFF0000, 0}, {0x104, 0xFFFF0000, 0}, \
	{0x0F8, 0, 0x01000000}, {0x0FC, 0, 0x01000000}, \
	{0x0F8, 0, 0x04000000}, {0x0FC, 0, 0x04000000}, \
	{0xC8C, 0, 0x200}, {0x110, 0, 1}, {0x110, 0, 0x10}, \
	{0x114, 0, 0x80000000}, {0x114, 0x0FF00000, 0x01B00000}, \
	{0xC9C, 0, 3}, \
	{0xC58, 0x001FFC00, 0x00123400}, \
	{0xC58, 0x3FF, 0xA0}, \
	{0xC58, 0x7FE00000, 0x0BC00000}, \
	{0xC54, 0x7FE00000, 0x14000000}, \
	{0xC54, 0x001FFC00, 0x0009D800}, \
	{0xC1C, 0xFFF, 0x11}, {0xC1C, 0, 0x80000000}, \
	{0xC1C, 0, 0x40000000}, \
	{0xC20, 0xFFF, 0xF0}, {0xC24, 0xFFF, 0xF0}, \
	{0xCA4, 0xF0, 0x40}, \
	{0xC60, 0, 0x7FFF0000}, {0xC60, 0, 0x80000000}, \
	{0x308, 0, 2}, \
}

// hal_he_init and hal_init_bf, with the second interface setup of hal_init
// (+0E0, +02C and +034)
#define MAC_HE_SETTINGS { \
	{0xC80, 0x80000000, 0}, {0xC80, 0x40000000, 0}, \
	{0xC78, 0x00200000, 0}, {0xC78, 0x00800000, 0}, \
	{0xC78, 0, 0x00080000}, {0xC78, 0xFF00, 0x7100}, \
	{0xC78, 0xFE, 0x20}, {0xC78, 0x70000, 0x50000}, \
	{0x474, 0, 0x80000000}, {0x470, 0xFFF000, 0x801000}, \
	{0x09C, 4, 0}, {0x09C, 0, 8}, \
	{0x458, 0x0FFFFFFF, 0x04081020}, \
	{0x10C, 0xC0000, 0x80000}, \
	{0x048, 0xFC, 0xF0}, \
	{0xC2C, 0x1000, 0}, \
	{0xDF8, 0, 0x8000}, {0xDF8, 0x4000, 0}, \
	{0xC7C, 0, 0x400}, \
	{0x400, 0x3F0, 0x350}, \
	{0xC80, 0xFF8, 0xBE0}, \
	{0xD60, 0x40000000, 0}, {0xD50, 0x40000000, 0}, \
	{0xD40, 0x40000000, 0}, {0xD30, 0x40000000, 0}, \
	{0xC98, 0, 4}, {0xCBC, 0, 0x80000000}, \
	{0xC88, 0, 2}, {0xC88, 0, 1}, {0x2D4, 0xC0000000, 0x40000000}, \
	{0x038, 0, 0x400000}, {0x038, 0x3FF800, 0x3FE800}, \
	{0x03C, 0, 0x800}, {0x03C, 0x7FF, 0}, \
	{0x03C, 0, 0x800000}, {0x03C, 0x7FF000, 0}, \
	{0xC84, 0xFFFC0000, (7U << 25) | (31U << 18)}, \
	{0x400, 0, 0x20000}, \
	{0x020, 0x100, 0}, {0x020, 0x20000, 0}, \
	{0x0E0, 0x100, 0}, {0x0E0, 2, 0}, \
	{0x02C, 0x100, 0}, {0x02C, 0, 0x1FE00}, {0x02C, 0xFF, 0}, \
	{0x034, 0xFF0000, 0}, \
	{0x020, 0, 0x1FE00}, {0x020, 0xFF, 0}, {0x028, 0xFF0000, 0}, \
}

#endif // __WIFI_MAC_REG_ESP32C6_H__
