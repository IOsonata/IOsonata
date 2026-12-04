// SPDX-License-Identifier: MIT
#pragma once

// nRF5340 DK (PCA10095); see the SPI LCD wiring table.
#define SPI_DEVNO 4
#define SPI_RATE 8000000U
#define LVGL_SPI_DMA true
#define LCD_SCK 1, 15, IOPINOP_FUNC1
#define LCD_MISO 1, 14, IOPINOP_FUNC1
#define LCD_MOSI 1, 13, IOPINOP_FUNC1
#define LCD_CS 1, 12
#define LCD_DC 1, 11
#define BUT1_PORT 0
#define BUT1_PIN 23

// Define LVGL_PANEL_ST7789 here for the 240 x 320 ST7789 breakout.
#include "lvgl_spi_board.h"
