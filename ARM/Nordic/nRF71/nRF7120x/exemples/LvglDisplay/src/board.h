// SPDX-License-Identifier: MIT
#pragma once

// nRF7120 DK; see the SPI LCD wiring table.
#define SPI_DEVNO 0
#define SPI_RATE 500000U
#define LVGL_SPI_DMA false
#define LVGL_SOFTWARE_SPI
#define LCD_SCK 4, 2, IOPINOP_GPIO
#define LCD_MISO 4, 3, IOPINOP_GPIO
#define LCD_MOSI 4, 4, IOPINOP_GPIO
#define LCD_CS 4, 5
#define LCD_DC 4, 8
#define BUT1_PORT 4
#define BUT1_PIN 0

// Define LVGL_PANEL_ST7789 here for the 240 x 320 ST7789 breakout.
#include "lvgl_spi_board.h"
