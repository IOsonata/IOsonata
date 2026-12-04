// SPDX-License-Identifier: MIT
#pragma once

// STM32L4S9 SPI3 pin map; see the SPI LCD wiring table.
#define SPI_DEVNO 2
#define SPI_RATE 8000000U
#define LVGL_SPI_DMA false
#define LCD_SCK IOPORTB, 3, IOPINOP_FUNC6
#define LCD_MISO IOPORTB, 4, IOPINOP_FUNC6
#define LCD_MOSI IOPORTC, 12, IOPINOP_FUNC6
#define LCD_CS IOPORTA, 15
#define LCD_DC IOPORTD, 3

// Define LVGL_PANEL_ST7789 here for the 240 x 320 ST7789 breakout.
#include "lvgl_spi_board.h"
