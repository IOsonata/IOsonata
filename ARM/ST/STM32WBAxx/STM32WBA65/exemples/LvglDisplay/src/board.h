// SPDX-License-Identifier: MIT
#pragma once

// STM32WBA65I-DK1; see the SPI LCD wiring table.
#define SPI_DEVNO 1
#define SPI_RATE 8000000U
#define LVGL_SPI_DMA false
#define LCD_SCK IOPORTB, 10, IOPINOP_FUNC5
#define LCD_MISO IOPORTA, 9, IOPINOP_FUNC5
#define LCD_MOSI IOPORTC, 3, IOPINOP_FUNC5
#define LCD_CS IOPORTB, 9
#define LCD_DC IOPORTB, 1

// Define LVGL_PANEL_ST7789 here for the 240 x 320 ST7789 breakout.
#include "lvgl_spi_board.h"
