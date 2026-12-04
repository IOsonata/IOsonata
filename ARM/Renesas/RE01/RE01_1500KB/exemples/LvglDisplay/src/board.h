// SPDX-License-Identifier: MIT
#pragma once

// EK-RE01 1500KB (CFB), PMOD1; see the SPI LCD wiring table.
#define SPI_DEVNO 1
#define SPI_RATE 8000000U
#define LVGL_SPI_DMA false
#define LCD_SCK 6, 7, IOPINOP_FUNC5
#define LCD_MISO 6, 8, IOPINOP_FUNC5
#define LCD_MOSI 6, 9, IOPINOP_FUNC5
#define LCD_CS 6, 10
#define LCD_DC 6, 6
#define BUT1_PORT 4
#define BUT1_PIN 10

// Define LVGL_PANEL_ST7789 here for the 240 x 320 ST7789 breakout.
#include "lvgl_spi_board.h"
