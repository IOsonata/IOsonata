// SPDX-License-Identifier: MIT
#pragma once

// ESP32-C61 SPI2; see the SPI LCD wiring table.
#include "coredev/iopincfg.h"
#define SPI_DEVNO 0
#define SPI_RATE 8000000U
#define LVGL_SPI_DMA false
#define LCD_SCK 0, 6, (IOPINOP_FUNC0 + 64)
#define LCD_MISO 0, 7, (IOPINOP_FUNC0 + 65)
#define LCD_MOSI 0, 2, (IOPINOP_FUNC0 + 66)
#define LCD_CS 0, 3
#define LCD_DC 0, 4

// Define LVGL_PANEL_ST7789 here for the 240 x 320 ST7789 breakout.
#include "lvgl_spi_board.h"
