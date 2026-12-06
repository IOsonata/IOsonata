// SPDX-License-Identifier: MIT
#pragma once

// NUCLEO-H753ZI; see the SPI LCD wiring table.
#define SPI_DEVNO 0
#define SPI_RATE 8000000U
#define LVGL_SPI_DMA false
#define LCD_SCK IOPORTA, 5, IOPINOP_FUNC5
#define LCD_MISO IOPORTA, 6, IOPINOP_FUNC5
#define LCD_MOSI IOPORTB, 5, IOPINOP_FUNC5
#define LCD_CS IOPORTD, 14
#define LCD_DC IOPORTD, 15
#define LVGL_POOL_SECTION __attribute__((section(".lvgl_pool")))

// Define LVGL_PANEL_ST7789 here for the 240 x 320 ST7789 breakout.
#include "lvgl_spi_board.h"
