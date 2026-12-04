// SPDX-License-Identifier: MIT
#pragma once

// nRF54LM20 DK; see the SPI LCD wiring table.
#define SPI_DEVNO 3
#define SPI_RATE 8000000U
#define LVGL_SPI_DMA true
#define LCD_SCK 3, 3, IOPINOP_FUNC1
#define LCD_MISO 3, 1, IOPINOP_FUNC1
#define LCD_MOSI 3, 0, IOPINOP_FUNC1
#define LCD_CS 3, 2
#define LCD_DC 1, 4
#define BUT1_PORT 1
#define BUT1_PIN 26

// Define LVGL_PANEL_ST7789 here for the 240 x 320 ST7789 breakout.
#include "lvgl_spi_board.h"
