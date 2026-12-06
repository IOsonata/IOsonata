// SPDX-License-Identifier: MIT
#pragma once

// Raspberry Pi Pico 2; see the SPI LCD wiring table.
#define SPI_DEVNO 0
#define SPI_RATE 500000U
#define LVGL_SPI_DMA false
#define LVGL_SOFTWARE_SPI
#define LCD_SCK 0, 18, IOPINOP_GPIO
#define LCD_MISO 0, 16, IOPINOP_GPIO
#define LCD_MOSI 0, 19, IOPINOP_GPIO
#define LCD_CS 0, 17
#define LCD_DC 0, 20
#define BUT1_PORT 0
#define BUT1_PIN 15

// Define LVGL_PANEL_ST7789 here for the 240 x 320 ST7789 breakout.
#include "lvgl_spi_board.h"
