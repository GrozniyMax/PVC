/**
  ******************************************************************************
  * @file    compass.h
  * @brief   Compass application model: per-axis scale factors, smoothing,
  *          heading calculation and rendering of the screen image.
  *
  *          The magnetometer axes are mapped onto the display plane with
  *          the COMPASS_* configuration constants below. The defaults follow
  *          the LSM9DS1 datasheet axis polarity for the module orientation
  *          used in the SDK-1.1M stand; the mapping is verified
  *          experimentally (see the lab report) and can be adjusted with
  *          the three constants without touching the rest of the code.
  ******************************************************************************
  */
#ifndef COMPASS_H
#define COMPASS_H

#include <stdint.h>
#include <stdbool.h>

/* Mapping of the magnetometer axes onto the screen plane (verified against
 * the datasheet and experimentally; see the report for the procedure):
 *   COMPASS_SWAP_XY  1 - exchange the X and Y axes before use;
 *   COMPASS_INVERT_X 1 - the screen "right" direction is -X;
 *   COMPASS_INVERT_Y 1 - the screen "up" direction is -Y. */
#define COMPASS_SWAP_XY     0
#define COMPASS_INVERT_X    0
#define COMPASS_INVERT_Y    0

/* Default scale factors required by the task */
#define COMPASS_SCALE_DEFAULT_PCT   100

/* Smoothing factor of the exponential average (0..255): the new sample
 * weight is alpha/256; 128 = 0.5 keeps the arrow responsive. */
#define COMPASS_SMOOTH_ALPHA    128u

/* Compass state shared between the sensor side, the UART side and the
 * display renderer */
typedef struct
{
    int32_t  scale_pct[3];      /* per-axis multipliers, 0..200 %            */
    int32_t  mg[3];             /* smoothed field AFTER scaling, mgauss      */
    uint16_t heading_deg10;     /* arrow direction, degrees x 10, 0..3599    */
    bool     sensor_ok;         /* last magnetometer read succeeded          */
    bool     initialized;       /* at least one successful read done         */
} CompassModel;

/* Resets the model to defaults (scale 100 %, no data yet). */
void compass_init(CompassModel *m);

/*
 * Applies new scale factors. Returns false (and changes nothing) when any
 * of them is outside the 0..200 % range.
 */
bool compass_set_scale(CompassModel *m, uint32_t x_pct, uint32_t y_pct,
                       uint32_t z_pct);

/*
 * Incorporates a fresh magnetometer sample (milligauss, without the scale
 * multipliers) into the model: exponential smoothing, per-axis scale
 * factors, heading calculation.
 */
void compass_update(CompassModel *m, int32_t raw_x_mg, int32_t raw_y_mg,
                    int32_t raw_z_mg);

/* Marks the sensor as failed (the display shows an explicit message). */
void compass_set_sensor_fail(CompassModel *m);

/*
 * Renders the whole screen image (text block + compass dial with the
 * arrow) into the oled frame buffer; call oled_flush() afterwards.
 * frame_counter: value displayed in the top right corner (Lab work 4),
 * pass a negative value to hide it.
 */
void compass_render(const CompassModel *m, int32_t frame_counter,
                    int32_t fps);

#endif /* COMPASS_H */
