/**
  ******************************************************************************
  * @file    compass.c
  * @brief   Compass application model and screen rendering. See compass.h.
  ******************************************************************************
  */
#include "compass.h"
#include "oled.h"
#include "protocol.h"

#include <math.h>
#include <stdio.h>

/* ---------------- Private helpers ------------------------------------------ */

/* Formats a signed integer, returns the number of characters written. */
static uint16_t fmt_int(char *buf, int32_t value)
{
    uint16_t pos = 0u;
    uint32_t mag;

    if (value < 0)
    {
        buf[pos] = '-';
        pos++;
        mag = (uint32_t)(-value);
    }
    else
    {
        mag = (uint32_t)value;
    }

    {
        char digits[10];
        uint16_t n = 0u;

        do
        {
            digits[n] = (char)('0' + (mag % 10u));
            n++;
            mag /= 10u;
        } while ((mag != 0u) && (n < sizeof(digits)));
        while (n != 0u)
        {
            n--;
            buf[pos] = digits[n];
            pos++;
        }
    }
    buf[pos] = '\0';
    return pos;
}

/* Axis mapping: magnetometer -> screen plane (sx right, sy up) */
static void compass_map_to_screen(const int32_t mg[3], float *sx, float *sy)
{
#if COMPASS_SWAP_XY
    float x = (float)mg[1];
    float y = (float)mg[0];
#else
    float x = (float)mg[0];
    float y = (float)mg[1];
#endif
#if COMPASS_INVERT_X
    x = -x;
#endif
#if COMPASS_INVERT_Y
    y = -y;
#endif
    *sx = x;
    *sy = y;
}

/* ---------------- Model ----------------------------------------------------- */

void compass_init(CompassModel *m)
{
    m->scale_pct[0] = COMPASS_SCALE_DEFAULT_PCT;
    m->scale_pct[1] = COMPASS_SCALE_DEFAULT_PCT;
    m->scale_pct[2] = COMPASS_SCALE_DEFAULT_PCT;
    m->mg[0] = 0;
    m->mg[1] = 0;
    m->mg[2] = 0;
    m->heading_deg10 = 0u;
    m->sensor_ok = false;
    m->initialized = false;
}

bool compass_set_scale(CompassModel *m, uint32_t x_pct, uint32_t y_pct,
                       uint32_t z_pct)
{
    if ((x_pct > PROTOCOL_SCALE_MAX_PCT) || (y_pct > PROTOCOL_SCALE_MAX_PCT) ||
        (z_pct > PROTOCOL_SCALE_MAX_PCT))
    {
        return false;
    }
    m->scale_pct[0] = (int32_t)x_pct;
    m->scale_pct[1] = (int32_t)y_pct;
    m->scale_pct[2] = (int32_t)z_pct;
    return true;
}

void compass_update(CompassModel *m, int32_t raw_x_mg, int32_t raw_y_mg,
                    int32_t raw_z_mg)
{
    /* Re-smoothing is applied to the SCALED value: when the scale factors
     * change the image switches to the new scale immediately, and the
     * smoothing history of the raw signal stays independent of the scale. */
    const int32_t scaled[3] = {
        raw_x_mg * m->scale_pct[0] / 100,
        raw_y_mg * m->scale_pct[1] / 100,
        raw_z_mg * m->scale_pct[2] / 100
    };
    uint32_t alpha = COMPASS_SMOOTH_ALPHA;
    int32_t i;

    if (!m->initialized)
    {
        alpha = 256u; /* first sample: no smoothing history yet */
        m->initialized = true;
    }
    for (i = 0; i < 3; i++)
    {
        /* Rounded division: the average converges to the exact value;
         * truncation toward zero would stop 1 mgauss short of it. */
        int32_t diff = scaled[i] - m->mg[i];
        diff = (diff * (int32_t)alpha + ((diff >= 0) ? 128 : -128)) / 256;
        m->mg[i] += diff;
    }

    /* Heading: the horizontal projection of the field vector mapped onto
     * the screen plane; 0 degrees = screen "up" (away from the user),
     * counted clockwise - like a real compass rose. */
    {
        float sx;
        float sy;

        compass_map_to_screen(m->mg, &sx, &sy);
        {
            /* atan2(x, y) with (x, y) = (right, up) gives the angle from
             * "up" clockwise to the vector */
            float rad = atan2f(sx, sy);
            float deg = rad * (180.0f / 3.14159265f);
            int32_t d10 = (int32_t)(deg * 10.0f);
            if (d10 < 0)
            {
                d10 += 3600;
            }
            m->heading_deg10 = (uint16_t)(d10 % 3600);
        }
    }

    m->sensor_ok = true;
}

void compass_set_sensor_fail(CompassModel *m)
{
    m->sensor_ok = false;
}

/* ---------------- Rendering ------------------------------------------------- */

/*
 * Screen layout (128x64):
 *   x=0..76 - text: field values by axes, heading, scale factors;
 *   x>=82   - compass dial: circle, arrow = horizontal field projection;
 *   Lab work 4: small frame counter in the top right corner.
 */
void compass_render(const CompassModel *m, int32_t frame_counter, int32_t fps)
{
    const uint16_t text_x = 0u;
    char line[16];

    oled_clear();

    if (m->sensor_ok && m->initialized)
    {
        oled_draw_str(text_x, 0u, "X:", OLED_WHITE);
        (void)fmt_int(line, m->mg[0]);
        oled_draw_str((uint16_t)(text_x + 14u), 0u, line, OLED_WHITE);

        oled_draw_str(text_x, 10u, "Y:", OLED_WHITE);
        (void)fmt_int(line, m->mg[1]);
        oled_draw_str((uint16_t)(text_x + 14u), 10u, line, OLED_WHITE);

        oled_draw_str(text_x, 20u, "Z:", OLED_WHITE);
        (void)fmt_int(line, m->mg[2]);
        oled_draw_str((uint16_t)(text_x + 14u), 20u, line, OLED_WHITE);

        oled_draw_str(text_x, 30u, "H:", OLED_WHITE);
        (void)fmt_int(line, (int32_t)(m->heading_deg10 / 10u));
        oled_draw_str((uint16_t)(text_x + 14u), 30u, line, OLED_WHITE);
    }
    else
    {
        oled_draw_str(text_x, 10u, "MAGNETOMETER", OLED_WHITE);
        oled_draw_str(text_x, 20u, "NOT FOUND", OLED_WHITE);
    }

    oled_draw_str(text_x, 40u, "SCALE %:", OLED_WHITE);
    {
        uint16_t x = text_x;

        (void)fmt_int(line, m->scale_pct[0]);
        x = (uint16_t)(x + oled_draw_str(x, 50u, line, OLED_WHITE));
        x = (uint16_t)(x + oled_draw_str(x, 50u, "/", OLED_WHITE));
        (void)fmt_int(line, m->scale_pct[1]);
        x = (uint16_t)(x + oled_draw_str(x, 50u, line, OLED_WHITE));
        x = (uint16_t)(x + oled_draw_str(x, 50u, "/", OLED_WHITE));
        (void)fmt_int(line, m->scale_pct[2]);
        (void)oled_draw_str(x, 50u, line, OLED_WHITE);
    }

    /* Compass dial */
    {
        const int16_t cx = 102;
        const int16_t cy = 32;
        const int16_t r_dial = 20;
        const int16_t r_arrow = 18;

        oled_draw_circle(cx, cy, r_dial, OLED_WHITE);
        /* center dot */
        oled_draw_pixel((uint16_t)cx, (uint16_t)cy, OLED_WHITE);

        if (m->sensor_ok && m->initialized)
        {
            float sx;
            float sy;
            float norm;

            compass_map_to_screen(m->mg, &sx, &sy);
            norm = sqrtf(sx * sx + sy * sy);
            if (norm >= 1.0f)
            {
                int16_t tip_x = (int16_t)(cx + sx / norm * r_arrow);
                int16_t tip_y = (int16_t)(cy - sy / norm * r_arrow);
                int16_t ax;
                int16_t ay;

                oled_draw_line(cx, cy, tip_x, tip_y, OLED_WHITE);

                /* Arrow head: two short lines at ~150 degrees */
                {
                    float ha = atan2f((float)(cy - tip_y), (float)(tip_x - cx));
                    const float a1 = ha + 2.62f; /* +150 deg */
                    const float a2 = ha - 2.62f; /* -150 deg */
                    const float hl = 5.0f;

                    ax = (int16_t)(tip_x + cosf(a1) * hl);
                    ay = (int16_t)(tip_y - sinf(a1) * hl);
                    oled_draw_line(tip_x, tip_y, ax, ay, OLED_WHITE);
                    ax = (int16_t)(tip_x + cosf(a2) * hl);
                    ay = (int16_t)(tip_y - sinf(a2) * hl);
                    oled_draw_line(tip_x, tip_y, ax, ay, OLED_WHITE);
                }
            }
        }
    }

    /* Lab work 4: frame counter (0..99) and measured FPS in the corner */
    if ((frame_counter >= 0) && (frame_counter <= 99))
    {
        (void)snprintf(line, sizeof(line), "F%02lu", (unsigned long)frame_counter);
        oled_draw_str(85u, 0u, line, OLED_WHITE);
        (void)snprintf(line, sizeof(line), "%lu", (unsigned long)fps);
        oled_draw_str(112u, 0u, line, OLED_WHITE);
    }
}
