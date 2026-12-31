#include "oled.h"

#include <stdlib.h>
#include <string.h>

static I2C_HandleTypeDef *oled_i2c;
static uint8_t framebuffer[OLED_WIDTH * OLED_HEIGHT / 8U];
static uint8_t cursor_x;
static uint8_t cursor_y;

static HAL_StatusTypeDef WriteCommand(uint8_t command)
{
    return HAL_I2C_Mem_Write(oled_i2c, OLED_I2C_ADDRESS, 0x00U,
                             I2C_MEMADD_SIZE_8BIT, &command, 1U, 20U);
}

HAL_StatusTypeDef OLED_Init(I2C_HandleTypeDef *hi2c)
{
    static const uint8_t init_commands[] =
    {
        0xAEU, 0x20U, 0x02U, 0xB0U, 0xC8U, 0x00U, 0x10U, 0x40U,
        0x81U, 0xFFU, 0xA1U, 0xA6U, 0xA8U, 0x3FU, 0xA4U, 0xD3U,
        0x00U, 0xD5U, 0xF0U, 0xD9U, 0x22U, 0xDAU, 0x12U, 0xDBU,
        0x20U, 0x8DU, 0x14U, 0xAFU
    };
    size_t i;

    if (hi2c == NULL)
    {
        return HAL_ERROR;
    }
    oled_i2c = hi2c;
    HAL_Delay(100U);

    if (HAL_I2C_IsDeviceReady(oled_i2c, OLED_I2C_ADDRESS, 3U, 20U) != HAL_OK)
    {
        return HAL_ERROR;
    }
    for (i = 0U; i < sizeof(init_commands); ++i)
    {
        if (WriteCommand(init_commands[i]) != HAL_OK)
        {
            return HAL_ERROR;
        }
    }

    OLED_Fill(OLED_BLACK);
    cursor_x = 0U;
    cursor_y = 0U;
    return OLED_Update();
}

void OLED_Fill(OLED_Color color)
{
    memset(framebuffer, (color == OLED_WHITE) ? 0xFF : 0x00,
           sizeof(framebuffer));
}

HAL_StatusTypeDef OLED_Update(void)
{
    uint8_t page;

    if (oled_i2c == NULL)
    {
        return HAL_ERROR;
    }
    for (page = 0U; page < 8U; ++page)
    {
        if ((WriteCommand((uint8_t)(0xB0U + page)) != HAL_OK) ||
            (WriteCommand(0x00U) != HAL_OK) ||
            (WriteCommand(0x10U) != HAL_OK) ||
            (HAL_I2C_Mem_Write(oled_i2c, OLED_I2C_ADDRESS, 0x40U,
                               I2C_MEMADD_SIZE_8BIT,
                               &framebuffer[OLED_WIDTH * page],
                               OLED_WIDTH, 30U) != HAL_OK))
        {
            return HAL_ERROR;
        }
    }
    return HAL_OK;
}

void OLED_DrawPixel(int16_t x, int16_t y, OLED_Color color)
{
    uint16_t index;
    uint8_t mask;

    if ((x < 0) || (x >= (int16_t)OLED_WIDTH) ||
        (y < 0) || (y >= (int16_t)OLED_HEIGHT))
    {
        return;
    }
    index = (uint16_t)x + ((uint16_t)y / 8U) * OLED_WIDTH;
    mask = (uint8_t)(1U << ((uint16_t)y % 8U));
    if (color == OLED_WHITE)
    {
        framebuffer[index] |= mask;
    }
    else
    {
        framebuffer[index] &= (uint8_t)~mask;
    }
}

void OLED_DrawLine(int16_t x0, int16_t y0, int16_t x1, int16_t y1,
                   OLED_Color color)
{
    int16_t dx = (int16_t)abs(x1 - x0);
    int16_t sx = (x0 < x1) ? 1 : -1;
    int16_t dy = (int16_t)-abs(y1 - y0);
    int16_t sy = (y0 < y1) ? 1 : -1;
    int16_t error = (int16_t)(dx + dy);

    for (;;)
    {
        OLED_DrawPixel(x0, y0, color);
        if ((x0 == x1) && (y0 == y1))
        {
            break;
        }
        int32_t doubled_error = 2 * (int32_t)error;

        if (doubled_error >= dy)
        {
            error = (int16_t)(error + dy);
            x0 = (int16_t)(x0 + sx);
        }
        if (doubled_error <= dx)
        {
            error = (int16_t)(error + dx);
            y0 = (int16_t)(y0 + sy);
        }
    }
}

void OLED_DrawCircle(int16_t x0, int16_t y0, int16_t radius,
                     OLED_Color color)
{
    int16_t x = radius;
    int16_t y = 0;
    int16_t error = 1 - radius;

    while (x >= y)
    {
        OLED_DrawPixel(x0 + x, y0 + y, color);
        OLED_DrawPixel(x0 + y, y0 + x, color);
        OLED_DrawPixel(x0 - y, y0 + x, color);
        OLED_DrawPixel(x0 - x, y0 + y, color);
        OLED_DrawPixel(x0 - x, y0 - y, color);
        OLED_DrawPixel(x0 - y, y0 - x, color);
        OLED_DrawPixel(x0 + y, y0 - x, color);
        OLED_DrawPixel(x0 + x, y0 - y, color);
        ++y;
        if (error < 0)
        {
            error = (int16_t)(error + 2 * y + 1);
        }
        else
        {
            --x;
            error = (int16_t)(error + 2 * (y - x) + 1);
        }
    }
}

void OLED_SetCursor(uint8_t x, uint8_t y)
{
    cursor_x = x;
    cursor_y = y;
}

char OLED_WriteChar(char ch, FontDef font, OLED_Color color)
{
    uint32_t row;
    uint32_t column;
    uint16_t bits;

    if ((ch < 32) || (ch > 126) ||
        ((uint16_t)cursor_x + font.FontWidth > OLED_WIDTH) ||
        ((uint16_t)cursor_y + font.FontHeight > OLED_HEIGHT))
    {
        return 0;
    }

    for (row = 0U; row < font.FontHeight; ++row)
    {
        bits = font.data[((uint32_t)ch - 32U) * font.FontHeight + row];
        for (column = 0U; column < font.FontWidth; ++column)
        {
            OLED_DrawPixel((int16_t)(cursor_x + column),
                           (int16_t)(cursor_y + row),
                           ((bits << column) & 0x8000U) ? color :
                           (OLED_Color)!color);
        }
    }
    cursor_x = (uint8_t)(cursor_x + font.FontWidth);
    return ch;
}

char OLED_WriteString(const char *text, FontDef font, OLED_Color color)
{
    if (text == NULL)
    {
        return 0;
    }
    while (*text != '\0')
    {
        if (OLED_WriteChar(*text, font, color) == 0)
        {
            return *text;
        }
        ++text;
    }
    return '\0';
}
