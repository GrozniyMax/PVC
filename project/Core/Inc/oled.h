#include "stm32f4xx_hal.h"
#include "fonts.h"

#ifndef oled
#define oled

#define OLED_I2C_PORT		hi2c1
#define OLED_I2C_ADDR        0x78
#define OLED_WIDTH           128
#define OLED_HEIGHT          64

typedef enum {
	Black = 0x00,
	White = 0x01
} OLED_COLOR;

typedef struct {
	uint16_t CurrentX;
	uint16_t CurrentY;
	uint8_t Inverted;
	uint8_t Initialized;
} OLED_t;

extern I2C_HandleTypeDef OLED_I2C_PORT;

uint8_t oled_Init(void);
void oled_Fill(OLED_COLOR color);
void oled_UpdateScreen(void);
void oled_DrawVLine(uint8_t x1, uint8_t x2, uint8_t y, OLED_COLOR color);
void oled_DrawHLine(uint8_t y1, uint8_t y2, uint8_t x, OLED_COLOR color);
void oled_DrawSquare(uint8_t x1, uint8_t x2, uint8_t y1, uint8_t y2, OLED_COLOR color);
void oled_DrawPixel(uint8_t x, uint8_t y, OLED_COLOR color);
char oled_WriteChar(char ch, FontDef Font, OLED_COLOR color);
char oled_WriteString(char* str, FontDef Font, OLED_COLOR color);
void oled_DrawBitmap(uint8_t* bmp, uint8_t x, uint8_t y, uint8_t w, uint8_t h);
void oled_SetCursor(uint8_t x, uint8_t y);

/* ---- Compatibility API used by the compass application (wrappers over
 * the original vendor functions above; see oled.c) ---- */
#include <stdbool.h>

bool     oled_init(void);
void     oled_clear(void);
void     oled_flush(void);
void     oled_draw_pixel(uint16_t x, uint16_t y, uint8_t color);
void     oled_draw_line(int16_t x1, int16_t y1, int16_t x2, int16_t y2,
                        uint8_t color);
void     oled_draw_circle(int16_t cx, int16_t cy, int16_t r, uint8_t color);
uint16_t oled_draw_str(uint16_t x, uint16_t y, const char *str, uint8_t color);

#endif
