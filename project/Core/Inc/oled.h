#ifndef OLED_H
#define OLED_H

#include "fonts.h"
#include "stm32f4xx_hal.h"
#include <stdint.h>

#define OLED_WIDTH       128U
#define OLED_HEIGHT       64U
#define OLED_I2C_ADDRESS  0x78U

typedef enum
{
    OLED_BLACK = 0,
    OLED_WHITE = 1
} OLED_Color;

HAL_StatusTypeDef OLED_Init(I2C_HandleTypeDef *hi2c);
void OLED_Fill(OLED_Color color);
HAL_StatusTypeDef OLED_Update(void);
void OLED_DrawPixel(int16_t x, int16_t y, OLED_Color color);
void OLED_DrawLine(int16_t x0, int16_t y0, int16_t x1, int16_t y1,
                   OLED_Color color);
void OLED_DrawCircle(int16_t x0, int16_t y0, int16_t radius,
                     OLED_Color color);
void OLED_SetCursor(uint8_t x, uint8_t y);
char OLED_WriteChar(char ch, FontDef font, OLED_Color color);
char OLED_WriteString(const char *text, FontDef font, OLED_Color color);

#endif /* OLED_H */
