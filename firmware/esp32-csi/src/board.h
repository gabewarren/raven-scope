/* What differs between the supported boards: the screen, how it is wired, and
 * which port the host talks to. The board follows from the chip being built
 * for; add another by adding a branch here and an env in platformio.ini. */
#pragma once
#include "sdkconfig.h"

#if CONFIG_IDF_TARGET_ESP32C6
/* Waveshare ESP32-C6-LCD-1.47: ST7789, 172x320 with rounded corners, used in
 * landscape. The panel sits 34 rows into the controller's 240-row memory. The
 * host is on the chip's own USB port, not a UART bridge. */
#define BOARD_NAME "esp32c6"
#define BOARD_LCD_ST7789 1
#define BOARD_CONSOLE_USB_JTAG 1
#define PIN_SCLK 7
#define PIN_MOSI 6
#define PIN_CS 14
#define PIN_DC 15
#define PIN_RESET 21
#define PIN_BACKLIGHT 22
#define LCD_W 320
#define LCD_H 172
#define LCD_X_OFFSET 0
#define LCD_Y_OFFSET 34
/* This panel's start-up sequence (0xb0 = 0x00, 0xe8) makes it read each
 * 16-bit pixel low byte first. */
#define LCD_LOW_BYTE_FIRST 1
#else
/* ESP32-2432S028 "Cheap Yellow Display": ILI9341, 320x240 landscape, on the
 * HSPI pins. The host is on UART0 behind a CH340. Harmless on a bare ESP32:
 * with no panel attached the drawing simply goes nowhere. */
#define BOARD_NAME "esp32"
#define BOARD_LCD_ILI9341 1
#define PIN_SCLK 14
#define PIN_MOSI 13
#define PIN_CS 15
#define PIN_DC 2
#define PIN_RESET (-1)
#define PIN_BACKLIGHT 21
#define LCD_W 320
#define LCD_H 240
#define LCD_X_OFFSET 0
#define LCD_Y_OFFSET 0
#define LCD_LOW_BYTE_FIRST 0
#endif
