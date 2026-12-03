// SPDX-License-Identifier: MIT
// EK-RE01 1500KB, R7F0E015D2CFB.
#ifndef MIP_LCD_DEMO_BOARD_H
#define MIP_LCD_DEMO_BOARD_H

#define LCD_SPI_DEVNO	1
#define LCD_PORT	6
#define LCD_SCK		7
#define LCD_MISO	8
#define LCD_MOSI	9
#define LCD_SCS		10
#define LCD_RST		5
#define LCD_VCOM	6
#define LCD_SPI_PINOP	IOPINOP_FUNC5	// PSEL 6 selects SPI1 on P607-P609.

#define SW3_PORT	4
#define SW3_PIN		10

#define UART_DEVNO	4
#define UART_PORT	8
#define UART_RX		13
#define UART_TX		12
#define UART_PINOP	IOPINOP_FUNC3

#endif
