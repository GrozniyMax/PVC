/**
  ******************************************************************************
  * @file    oled.h
  * @brief   Driver of the SDK-1.1M graphic OLED display module WEO012864DL
  *          (controller SSD1306BZ, I2C address 0x78, 128x64 monochrome).
  *
  *          The driver keeps a full 1024-byte copy of the GDDRAM (frame
  *          buffer) in RAM. All primitives (pixels, lines, circles, text)
  *          work with this buffer; oled_flush() transfers it to the
  *          display controller over I2C1 in one transaction.
  *
  *          Coordinate system: (0,0) - top left corner of the image as seen
  *          by the user, X grows right, Y grows down (the display init
  *          sequence from the manual, SEG/COM remapping 0xA1/0xC8, makes
  *          the buffer memory layout match this orientation).
  ******************************************************************************
  */
#ifndef OLED_H
#define OLED_H

#include <stdint.h>
#include <stdbool.h>

/* Display geometry */
#define OLED_WIDTH   128u
#define OLED_HEIGHT  64u

/* Pixel color */
#define OLED_BLACK   0u
#define OLED_WHITE   1u

/* I2C addresses (8-bit form as expected by the HAL) */
#define OLED_I2C_ADDR       0x78u  /* SSD1306BZ controller                */
#define OLED_RESET_EXP_ADDR 0xE0u  /* PCA9538 holding the display reset  */
#define OLED_RESET_EXP_PIN  0x01u  /* its lowest signal P0 = display RES */

/*
 * Hardware reset through the PCA9538 expander and initialization of the
 * controller with the command sequence from the manual (Table 3); clears
 * the frame buffer and flushes it. Returns true on success.
 */
bool oled_init(void);

/* Fills the frame buffer with the given color (does not touch the panel). */
void oled_fill(uint8_t color);

/* Clears the frame buffer (same as oled_fill(OLED_BLACK)). */
void oled_clear(void);

/* Draws one pixel; out-of-range coordinates are ignored. */
void oled_draw_pixel(uint16_t x, uint16_t y, uint8_t color);

/* Horizontal line, x1 <= x2. */
void oled_draw_hline(uint16_t x1, uint16_t x2, uint16_t y, uint8_t color);

/* Vertical line, y1 <= y2. */
void oled_draw_vline(uint16_t x, uint16_t y1, uint16_t y2, uint8_t color);

/* Generic line (Bresenham), any direction. */
void oled_draw_line(int16_t x1, int16_t y1, int16_t x2, int16_t y2,
                    uint8_t color);

/* Circle outline (midpoint algorithm), center (cx, cy), radius r >= 0. */
void oled_draw_circle(int16_t cx, int16_t cy, int16_t r, uint8_t color);

/* Draws one printable ASCII character (7x10 font) with top left corner
 * at (x, y). Returns the character or 0 if it does not fit. */
char oled_draw_char(uint16_t x, uint16_t y, char ch, uint8_t color);

/* Draws a zero-terminated string, returns the number of drawn characters. */
uint16_t oled_draw_str(uint16_t x, uint16_t y, const char *str, uint8_t color);

/* Transfers the whole frame buffer to the display (one I2C transaction,
 * about 24 ms at 400 kHz). */
void oled_flush(void);

#endif /* OLED_H */
