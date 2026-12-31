/**
  ******************************************************************************
  * @file    oled.c
  * @brief   SSD1306BZ OLED display driver for SDK-1.1M. See oled.h.
  ******************************************************************************
  */
#include "oled.h"
#include "font7x10.h"
#include "i2c.h"

#include <string.h>

/* ---------------- Private types and variables ----------------------------- */

/* Full copy of the GDDRAM: 8 pages x 128 columns, one byte = 8 vertical
 * pixels of a column (bit 0 = topmost row of the page). */
static uint8_t g_frame[OLED_WIDTH * OLED_HEIGHT / 8u];

/* I2C transaction timeout (ms). A full buffer flush takes ~24 ms. */
#define OLED_I2C_TIMEOUT_MS 300u

/* ---------------- I2C helpers ---------------------------------------------- */

/* Writes one command byte to the controller (control byte 0x00). */
static void oled_write_command(uint8_t cmd)
{
    (void)HAL_I2C_Mem_Write(&hi2c1, OLED_I2C_ADDR, 0x00u,
                            I2C_MEMADD_SIZE_8BIT, &cmd, 1u, OLED_I2C_TIMEOUT_MS);
}

/* Writes one command byte with a single parameter byte. */
static void oled_write_command_arg(uint8_t cmd, uint8_t arg)
{
    uint8_t pair[2];
    pair[0] = cmd;
    pair[1] = arg;
    (void)HAL_I2C_Mem_Write(&hi2c1, OLED_I2C_ADDR, 0x00u,
                            I2C_MEMADD_SIZE_8BIT, pair, 2u, OLED_I2C_TIMEOUT_MS);
}

/* Writes one command byte with two parameter bytes (single transaction:
 * the parameters of a command must follow it inside the same word). */
static void oled_write_command_arg2(uint8_t cmd, uint8_t arg1, uint8_t arg2)
{
    uint8_t triple[3];
    triple[0] = cmd;
    triple[1] = arg1;
    triple[2] = arg2;
    (void)HAL_I2C_Mem_Write(&hi2c1, OLED_I2C_ADDR, 0x00u,
                            I2C_MEMADD_SIZE_8BIT, triple, 3u, OLED_I2C_TIMEOUT_MS);
}

/* ---------------- Hardware reset and initialization ------------------------ */

/*
 * The display reset line is driven by the lowest pin (P0) of the PCA9538
 * expander at address 0xE0 (see the manual, section "Display module").
 * Sequence: set "1", pulse low for at least 1 us, pause ~1 ms.
 */
static bool oled_hw_reset(void)
{
    /* Register numbers of the PCA9538: 0x01 - output port, 0x03 - config */
    const uint8_t reg_out = 0x01u;
    const uint8_t reg_cfg = 0x03u;
    uint8_t cfg = (uint8_t)~OLED_RESET_EXP_PIN; /* P0 - output, rest - input */
    uint8_t val;

    if (HAL_I2C_Mem_Write(&hi2c1, OLED_RESET_EXP_ADDR, reg_cfg,
                          I2C_MEMADD_SIZE_8BIT, &cfg, 1u,
                          OLED_I2C_TIMEOUT_MS) != HAL_OK)
    {
        return false;
    }

    val = OLED_RESET_EXP_PIN; /* P0 = "1" */
    if (HAL_I2C_Mem_Write(&hi2c1, OLED_RESET_EXP_ADDR, reg_out,
                          I2C_MEMADD_SIZE_8BIT, &val, 1u,
                          OLED_I2C_TIMEOUT_MS) != HAL_OK)
    {
        return false;
    }

    /* Pulse low: hold "0" for ~1 ms (the pulse must be at least 1 us) */
    val = 0x00u;
    if (HAL_I2C_Mem_Write(&hi2c1, OLED_RESET_EXP_ADDR, reg_out,
                          I2C_MEMADD_SIZE_8BIT, &val, 1u,
                          OLED_I2C_TIMEOUT_MS) != HAL_OK)
    {
        return false;
    }
    HAL_Delay(1);

    /* Back to "1", pause ~1 ms before the controller initialization */
    val = OLED_RESET_EXP_PIN;
    if (HAL_I2C_Mem_Write(&hi2c1, OLED_RESET_EXP_ADDR, reg_out,
                          I2C_MEMADD_SIZE_8BIT, &val, 1u,
                          OLED_I2C_TIMEOUT_MS) != HAL_OK)
    {
        return false;
    }
    HAL_Delay(1);
    return true;
}

bool oled_init(void)
{
    if (!oled_hw_reset())
    {
        return false;
    }

    /* Initialization sequence from the manual, Table 3 */
    oled_write_command(0xAE);             /* display off                       */
    oled_write_command_arg(0x20, 0x00);   /* memory addressing: horizontal     */
    oled_write_command(0xC8);             /* COM scan direction: remapped      */
    oled_write_command(0x40);             /* display start line: 0             */
    oled_write_command_arg(0x81, 0xFF);   /* contrast: 255                     */
    oled_write_command(0xA1);             /* SEG remap: SEG0 = column 127      */
    oled_write_command(0xA6);             /* normal (not inverted) colors      */
    oled_write_command_arg(0xA8, 0x3F);   /* multiplexer ratio: 64             */
    oled_write_command(0xA4);             /* display follows the GDDRAM        */
    oled_write_command_arg(0xD3, 0x00);   /* display offset: 0                 */
    oled_write_command_arg(0xD5, 0xF0);   /* clock: divide ratio 1, Fosc 15    */
    oled_write_command_arg(0xD9, 0x22);   /* precharge: phase1 2, phase2 2     */
    oled_write_command_arg(0xDA, 0x12);   /* COM pins configuration            */
    oled_write_command_arg(0xDB, 0x20);   /* VCOMH deselect ~0.77 x Vcc        */
    oled_write_command_arg(0x8D, 0x14);   /* charge pump on                    */

    /* Reset the GDDRAM write pointers to (0,0) - Table 4 of the manual */
    oled_write_command_arg2(0x21, 0x00, 0x7F); /* column window: 0..127       */
    oled_write_command_arg2(0x22, 0x00, 0x07); /* page window: 0..7           */

    oled_write_command(0xAF);             /* display on                        */

    oled_clear();
    oled_flush();
    return true;
}

/* ---------------- Frame buffer primitives ---------------------------------- */

void oled_fill(uint8_t color)
{
    memset(g_frame, (color != OLED_BLACK) ? 0xFFu : 0x00u, sizeof(g_frame));
}

void oled_clear(void)
{
    oled_fill(OLED_BLACK);
}

void oled_draw_pixel(uint16_t x, uint16_t y, uint8_t color)
{
    if ((x >= OLED_WIDTH) || (y >= OLED_HEIGHT))
    {
        return;
    }
    if (color != OLED_BLACK)
    {
        g_frame[x + (y / 8u) * OLED_WIDTH] |= (uint8_t)(1u << (y & 7u));
    }
    else
    {
        g_frame[x + (y / 8u) * OLED_WIDTH] &= (uint8_t)~(1u << (y & 7u));
    }
}

void oled_draw_hline(uint16_t x1, uint16_t x2, uint16_t y, uint8_t color)
{
    uint16_t x;
    for (x = x1; x <= x2; x++)
    {
        oled_draw_pixel(x, y, color);
    }
}

void oled_draw_vline(uint16_t x, uint16_t y1, uint16_t y2, uint8_t color)
{
    uint16_t y;
    for (y = y1; y <= y2; y++)
    {
        oled_draw_pixel(x, y, color);
    }
}

void oled_draw_line(int16_t x1, int16_t y1, int16_t x2, int16_t y2,
                    uint8_t color)
{
    int16_t dx = (x2 > x1) ? (x2 - x1) : (x1 - x2);
    int16_t dy = (y2 > y1) ? (y2 - y1) : (y1 - y2);
    int16_t sx = (x1 < x2) ? 1 : -1;
    int16_t sy = (y1 < y2) ? 1 : -1;
    int16_t err = dx - dy;

    for (;;)
    {
        oled_draw_pixel((uint16_t)x1, (uint16_t)y1, color);
        if ((x1 == x2) && (y1 == y2))
        {
            break;
        }
        {
            int16_t e2 = (int16_t)(err * 2);
            if (e2 > -dy)
            {
                err -= dy;
                x1 += sx;
            }
            if (e2 < dx)
            {
                err += dx;
                y1 += sy;
            }
        }
    }
}

void oled_draw_circle(int16_t cx, int16_t cy, int16_t r, uint8_t color)
{
    int16_t x = 0;
    int16_t y = r;
    int16_t d = 1 - r;

    while (x <= y)
    {
        oled_draw_pixel((uint16_t)(cx + x), (uint16_t)(cy + y), color);
        oled_draw_pixel((uint16_t)(cx - x), (uint16_t)(cy + y), color);
        oled_draw_pixel((uint16_t)(cx + x), (uint16_t)(cy - y), color);
        oled_draw_pixel((uint16_t)(cx - x), (uint16_t)(cy - y), color);
        oled_draw_pixel((uint16_t)(cx + y), (uint16_t)(cy + x), color);
        oled_draw_pixel((uint16_t)(cx - y), (uint16_t)(cy + x), color);
        oled_draw_pixel((uint16_t)(cx + y), (uint16_t)(cy - x), color);
        oled_draw_pixel((uint16_t)(cx - y), (uint16_t)(cy - x), color);
        if (d < 0)
        {
            d += (int16_t)(2 * x + 3);
        }
        else
        {
            d += (int16_t)(2 * (x - y) + 5);
            y--;
        }
        x++;
    }
}

char oled_draw_char(uint16_t x, uint16_t y, char ch, uint8_t color)
{
    uint16_t row;
    uint16_t col;
    uint8_t bit;

    if ((ch < (char)FONT7X10_FIRST) || (ch >= (char)(FONT7X10_FIRST + FONT7X10_COUNT)))
    {
        return 0;
    }
    if (((x + FONT7X10_WIDTH) > OLED_WIDTH) || ((y + FONT7X10_HEIGHT) > OLED_HEIGHT))
    {
        return 0;
    }

    for (row = 0u; row < FONT7X10_HEIGHT; row++)
    {
        uint16_t bits = Font7x10[(uint16_t)(ch - (char)FONT7X10_FIRST) * FONT7X10_HEIGHT + row];
        for (col = 0u; col < FONT7X10_WIDTH; col++)
        {
            bit = (uint8_t)((bits << col) & 0x8000u);
            oled_draw_pixel((uint16_t)(x + col), (uint16_t)(y + row),
                            (bit != 0u) ? color : (uint8_t)!color);
        }
    }
    return ch;
}

uint16_t oled_draw_str(uint16_t x, uint16_t y, const char *str, uint8_t color)
{
    uint16_t drawn = 0u;

    while (*str != '\0')
    {
        if (oled_draw_char(x, y, *str, color) == 0)
        {
            break; /* does not fit anymore */
        }
        x = (uint16_t)(x + FONT7X10_WIDTH);
        str++;
        drawn++;
    }
    return drawn;
}

/* ---------------- Flush ---------------------------------------------------------------- */

void oled_flush(void)
{
    /* One transaction: control byte 0x40 ("data", Co=0) + 1024 bytes.
     * The write pointer wraps automatically back to the start of the
     * GDDRAM, so the window set during initialization is kept. */
    (void)HAL_I2C_Mem_Write(&hi2c1, OLED_I2C_ADDR, 0x40u,
                            I2C_MEMADD_SIZE_8BIT, g_frame, sizeof(g_frame),
                            OLED_I2C_TIMEOUT_MS);
}
