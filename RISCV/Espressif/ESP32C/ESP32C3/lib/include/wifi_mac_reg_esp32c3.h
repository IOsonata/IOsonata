/**-------------------------------------------------------------------------
@file	wifi_mac_reg_esp32c3.h

@brief	ESP32-C3 Wi-Fi MAC register map for the packet engine.

The C3 MAC has no HE support (ESP-IDF gives it no SOC_WIFI_MAC_VERSION_NUM).
Most C6 registers are at other offsets, its TX slot has no power and
A-MPDU count words, and its DMA descriptors keep the older twelve-bit size
and length. Offsets, values and the initialization table come from the
functions of the pinned C3 libpp named with each entry. Included by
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

#ifndef __WIFI_MAC_REG_ESP32C3_H__
#define __WIFI_MAC_REG_ESP32C3_H__

#define MAC_CHIP             "C3"
#define MAC_XTAL_OK(Mhz)     ((Mhz) == 40)

#define MAC_BASE             0x60033000U
// mac_rxbuf_init clears bits 7:0
#define MAC_RX_SETUP         0x080U
#define MAC_RX_CONTROL       0x084U
#define MAC_RX_BASE          0x088U
#define MAC_RX_NEXT          0x08CU
#define MAC_RX_LAST          0x090U
// Receive policy (mac_last_rxbuf_init, hal_init)
#define MAC_RX_POLICY        0x09CU
#define MAC_CONTROL          0xC00U
// Second event enable, cleared with the event enable by hal_disable_mac
#define MAC_IRQ_ENABLE1      0xC24U
#define MAC_IRQ_ENABLE       0xC34U
#define MAC_IRQ_RAW          0xC38U
#define MAC_IRQ_EVENT        0xC3CU
#define MAC_IRQ_CLEAR        0xC40U
// CCA control of hal_mac_tx_set_cca
#define MAC_TX_CCA           0xC50U
#define MAC_ADDRESS_HIGH     0xC64U
#define MAC_BLOCK_CONTROL    0xCA0U
#define MAC_BLOCK_STOP_MASK  0x00FF1000U
#define MAC_BLOCK_BUSY_MASK  0x00006000U
// hal_mac_clr_txq_state writes the queue bits into the collision field (bits
// 10:0) and the lifetime field (bits 23:16) of +CA4
#define MAC_TX_ERROR_CLEAR   0xCA4U
#define MAC_TX_ERROR_FIELDS  0x00FF07FFU
#define MAC_TX_ERROR         0xCA8U
#define MAC_TX_DONE_CLEAR    0xCACU
#define MAC_TX_DONE          0xCB0U
// Queue 0 EDCA and lifetime word (queue n 8 bytes lower)
#define MAC_TX_EDCA          0xD04U
#define MAC_TX_QUEUE         0xD08U
#define MAC_READY            0xD14U
// wDev_ProcessFiq takes bit 24 as well as bit 14 as a received frame
#define MAC_IRQ_RX           ((1U << 14) | (1U << 24))
#define MAC_IRQ_TX           (1U << 7)
#define MAC_IRQ_TX_COLLISION (1U << 8)
#define MAC_IRQ_TX_LIFETIME  (1U << 19)
#define MAC_RX_ENABLE        (1U << 31)
#define MAC_RX_RELOAD        1U
// DMA descriptor control word: twelve-bit size and length (wDev_AppendRxBlocks)
#define MAC_DMA_OWNER        (1U << 31)
#define MAC_DMA_EOF          (1U << 30)
#define MAC_DMA_SIZE_MASK    0xFFFU
#define MAC_DMA_LENGTH_SHIFT 12
// Transmit slot of queue 0 (slot n at these offsets minus n times the
// stride), mac_tx_set_plcp1, mac_tx_set_htsig, mac_tx_set_duration
#define MAC_TX_PLCP          0x12F8U
#define MAC_TX_PRIORITY      0x12FCU
#define MAC_TX_HTSIG         0x1300U
#define MAC_TX_LENGTH        0x1310U
#define MAC_TX_RTS           0x1314U
#define MAC_TX_DURATION      0x1318U
#define MAC_TX_RESULT        0x1320U
#define MAC_TX_SLOT_STRIDE   76U
// Block ack that answered queue 0, hal_mac_tx_get_blockack: starting
// sequence number in bits 11:0, then the bitmap, bits 0 to 31 and 32 to 63
#define MAC_TX_BA_SEQUENCE   0x1334U
#define MAC_TX_BA_SSN_SHIFT  0
#define MAC_TX_BA_LOW        0x1328U
#define MAC_TX_BA_HIGH       0x1324U
#define MAC_CRYPTO_CONTROL   0x800U
#define MAC_KEY_VALID        0x814U
#define MAC_KEY_TABLE        0x1400U
#define MAC_KEY_STRIDE       40U
// hal_crypto_enable value for CCMP on interface 0
#define MAC_CRYPTO_CCMP      0x00030103U
// Block ack agreements for received frames, hal_agreement_add_rx_ba: entry n
// at the offsets below minus the stride times n. The window is in bits 19:13
// of the starting sequence number word, not with the peer address.
#define MAC_BA_CONFIG        0x274U
#define MAC_BA_PEER_HIGH     0x278U
#define MAC_BA_PEER_LOW      0x27CU
#define MAC_BA_SSN           0x280U
#define MAC_BA_SSN_WINDOW    13
#define MAC_BA_CLEAR0        0x284U
#define MAC_BA_CLEAR1        0x288U
#define MAC_BA_STRIDE        36U
#define MAC_BA_ENABLE        0xC0000005U
// Receive filters of mac_last_rxbuf_init: type, value and mask of filter n at
// these offsets plus 4 times n, then their enables
#define MAC_FILTER_TYPE      0x120U
#define MAC_FILTER_VALUE     0x13CU
#define MAC_FILTER_MASK      0x158U
#define MAC_FILTER_ENABLE    0x11CU
// Bits of the receive policy cleared at start: the CSI capture enable (bit
// 23, hal_mac_set_csi) stays clear
#define MAC_RX_POLICY_CLEAR  0x00800000U
// Bits of a queue policy word (+0D8 + 4n) that hal_mac_rx_set_policy sets for
// policy 2 and clears for the others
#define MAC_RX_POLICY_ANY    0x110U
// hal_attenna_init register
#define MAC_ANTENNA          0x2A8U
// hal_set_rx_active_pti and hal_set_rx_ack_pti, bits 3:0 and 7:4
#define MAC_RX_PTI           0x2ACU
// Coexistence registers: hal_coex_pti_init sets bit 1 of the first,
// hal_set_wifi_default_pti writes bits 11:8 of the second
#define MAC_COEX_PTI         0x60035084U
#define MAC_COEX_DEFAULT_PTI 0x60035094U
// hal_timer_update_by_rtc register and its RTC conversion bit
#define MAC_RTC_TIMER        0x60035024U
#define MAC_RTC_TIMER_ON     0x02000000U
// hal_mac_set_bssid: address at +000 and +004 bits 15:0, address mask at +020
// and +024 bits 15:0, enable in +024 bit 16 (interface n 8 bytes higher)
#define MAC_BSSID_MASK       0x020U
#define MAC_BSSID_ENABLE     0x024U
// hal_mac_set_addr: own address at +040 and +044, its mask at +060 and +064,
// enable in +064 bit 16
#define MAC_OWN_LOW          0x040U
#define MAC_OWN_HIGH         0x044U
#define MAC_OWN_MASK         0x060U
#define MAC_OWN_ENABLE       0x064U
// hal_sniffer_enable sets +0E4 bit 15 and bits 7:5 and clears bits 3:0;
// hal_sniffer_disable does the reverse
#define MAC_SNIFFER          0x0E4U
#define MAC_SNIFFER_ON       0x000080E0U
#define MAC_SNIFFER_OFF      0x0000000FU
// DMA window of the MAC in internal SRAM, as mac_rxbuf_init sets it
#define MAC_SRAM_START       0x3FC80000U
#define MAC_SRAM_END         0x3FCE0000U
// Radio clocks and resets (SYSCON WIFI_CLK_EN, WIFI_RST_EN), radio power and
// isolation (RTC_CNTL DIG_PWC, DIG_ISO): the release restores them
#define MAC_CLOCK_REGISTERS  0x60026014U, 0x60026018U, 0x60008088U, 0x6000808CU
#define MAC_RADIO_REGISTERS  0x60026014U, 0x60026018U, 0x60008088U, 0x6000808CU
// MAC registers printed with a failure
#define MAC_DUMP_REGISTERS \
	MAC_READY, MAC_CONTROL, MAC_IRQ_ENABLE, MAC_IRQ_RAW, MAC_IRQ_EVENT, \
	MAC_RX_CONTROL, MAC_RX_BASE, MAC_RX_NEXT, MAC_RX_LAST, \
	MAC_ADDRESS_HIGH, MAC_BLOCK_CONTROL, 0x0A8, \
	MAC_TX_QUEUE, MAC_TX_ERROR, MAC_TX_DONE, MAC_TX_RESULT, \
	MAC_TX_EDCA, MAC_TX_PLCP, MAC_TX_PRIORITY, MAC_TX_LENGTH, MAC_TX_RTS

// Initialization table: entries {offset, bits cleared, bits set}, applied in
// order as read-modify-writes. hal_init up to the receive filters:
// mac_txrx_init (without its RX disable), the queue setup and
// hal_mac_rx_set_policy(n, 0, 0, 0) of queues 0 to 3, the DMA window of
// mac_rxbuf_init (end, start and high address bits), then the MAC writes of
// hal_mac_rate_autoack_init, hal_mac_disable_low_rate and hal_crypto_init.
#define MAC_COMMON_SETTINGS { \
	{0xC6C, 0, 0x8080A000}, {0xC6C, 0, 0x100}, \
	{0x0D8, 0, 0x40}, {0x0D8, 0x20, 0}, {0x0DC, 0, 0x40}, {0x0DC, 0x20, 0}, \
	{0x0E0, 0, 0x40}, {0x0E0, 0x20, 0}, {0x0E4, 0, 0x40}, {0x0E4, 0x20, 0}, \
	{0xC74, 0, 8}, \
	{0x100, 0xFFFF0000, 0}, {0x104, 0xFFFF0000, 0}, \
	{0x108, 0xFFFF0000, 0}, {0x10C, 0xFFFF0000, 0}, \
	{0x100, 0, 0x01000000}, {0x104, 0, 0x01000000}, \
	{0x100, 0, 0x04000000}, {0x104, 0, 0x04000000}, \
	{0xC6C, 0, 0x200}, {0x114, 0xF0, 0}, \
	{0x118, 0, 0x80000000}, {0x118, 0x0FF00000, 0x01B00000}, \
	{0xC78, 0, 3}, \
	{0xC10, 0xFFF, 0xF0}, {0xC10, 0, 0x80000000}, {0xC10, 0, 0x40000000}, \
	{0xC14, 0xFFF, 0xF0}, {0xC18, 0xFFF, 0xF0}, \
	{0xC94, 0xF0, 0x40}, \
	{0xC54, 0, 0x7FFF0000}, {0xC54, 0, 0x80000000}, \
	{0xC88, 0x0F000000, 0}, {0x2B8, 0, 2}, \
	{0x0D8, 0, 5}, {0x0D8, 0x900, 0}, {0x0D8, 0x110, 0}, \
	{0x024, 0x10000, 0}, {0x064, 0x10000, 0}, \
	{0x0DC, 0, 5}, {0x0DC, 0x900, 0}, {0x0DC, 0x110, 0}, \
	{0x02C, 0x10000, 0}, {0x06C, 0x10000, 0}, \
	{0x0E0, 0, 5}, {0x0E0, 0x900, 0}, {0x0E0, 0x110, 0}, \
	{0x034, 0x10000, 0}, {0x074, 0x10000, 0}, \
	{0x0E4, 0, 5}, {0x0E4, 0x900, 0}, \
	{0xC5C, 0x000FFFFF, 0x000E0000}, {0xC60, 0x000FFFFF, 0x00080000}, \
	{0xC64, 0xFFF00000, 0x3FC00000}, \
	{0x418, 0xFFFFFFFF, 0}, {0x40C, 0xFFFFFFFF, 0x19191919}, \
	{0x410, 0xFFFFFFFF, 0x00090A0B}, {0x414, 0xFFFFFFFF, 0x00050100}, \
	{0x404, 0xFFFFFFFF, 0x00090A0B}, {0x408, 0xFFFFFFFF, 0x00050100}, \
	{0x840, 0, 0x19}, \
}

#endif // __WIFI_MAC_REG_ESP32C3_H__
