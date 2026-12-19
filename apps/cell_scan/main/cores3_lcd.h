/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* cores3_lcd: minimal M5Stack CoreS3 screen driver (Ops-Devices addition, see cores3_lcd.c). */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define LCD_W 320
#define LCD_H 240

/* RGB565 colours */
#define LCD_BLACK  0x0000
#define LCD_WHITE  0xFFFF
#define LCD_GREY   0x8410
#define LCD_DARK   0x2104
#define LCD_GREEN  0x07E0
#define LCD_YELLOW 0xFFE0
#define LCD_ORANGE 0xFD20
#define LCD_RED    0xF800
#define LCD_CYAN   0x07FF
#define LCD_BLUE   0x341F

int lcd_init(void);
bool lcd_ready(void);
void lcd_fill(int x, int y, int w, int h, uint16_t color);
/* 6 x 8 pixel cells times scale (1 to 3 fit the strip buffer); plain ASCII. */
void lcd_text(int x, int y, const char *s, int scale, uint16_t fg, uint16_t bg);
