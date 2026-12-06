// SPDX-License-Identifier: MIT
#pragma once

// STM32L496 SPI1 pin map; see the SPI LCD wiring table.
#define SPI_DEVNO 0
#define SPI_RATE 8000000U
#define LVGL_SPI_DMA false
#define LCD_SCK IOPORTA, 5, IOPINOP_FUNC5
#define LCD_MISO IOPORTA, 6, IOPINOP_FUNC5
#define LCD_MOSI IOPORTA, 7, IOPINOP_FUNC5
#define LCD_CS IOPORTA, 4
#define LCD_DC IOPORTB, 0

// Define LVGL_PANEL_ST7789 here for the 240 x 320 ST7789 breakout.
#include "lvgl_spi_board.h"
