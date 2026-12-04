// SPDX-License-Identifier: MIT
#pragma once

// IBK-nRF54L15; see the SPI LCD wiring table.
#define SPI_DEVNO 3
#define SPI_RATE 8000000U
#define LVGL_SPI_DMA true
#define LCD_SCK 1, 11, IOPINOP_FUNC1
#define LCD_MISO 1, 7, IOPINOP_FUNC1
#define LCD_MOSI 1, 6, IOPINOP_FUNC1
#define LCD_CS 1, 10
#define LCD_DC 1, 12
#define BUT1_PORT 1
#define BUT1_PIN 8
#define LVGL_POOL_SECTION __attribute__((section(".lvgl_pool")))

// Define LVGL_PANEL_ST7789 here for the 240 x 320 ST7789 breakout.
#include "lvgl_spi_board.h"
