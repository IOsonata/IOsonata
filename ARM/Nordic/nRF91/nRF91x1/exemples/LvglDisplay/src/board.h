// SPDX-License-Identifier: MIT
#pragma once

#include "board_thingy91x.h"
#if defined(BOARD) && BOARD == THINGY91X
#error "Thingy91X has no onboard display; configure an external display"
#endif

// nRF9161 DK; see the SPI LCD wiring table.
#define SPI_DEVNO 3
#define SPI_RATE 8000000U
#define LVGL_SPI_DMA true
#define LCD_SCK 0, 13, IOPINOP_FUNC1
#define LCD_MISO 0, 12, IOPINOP_FUNC1
#define LCD_MOSI 0, 11, IOPINOP_FUNC1
#define LCD_CS 0, 10
#define LCD_DC 0, 14
#define BUT1_PORT 0
#define BUT1_PIN 8

// Define LVGL_PANEL_ST7789 here for the 240 x 320 ST7789 breakout.
#include "lvgl_spi_board.h"
