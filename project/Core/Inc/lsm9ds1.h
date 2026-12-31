#ifndef LSM9DS1_H
#define LSM9DS1_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

typedef struct
{
    int16_t x;
    int16_t y;
    int16_t z;
} LSM9DS1_MagRaw;

HAL_StatusTypeDef LSM9DS1_Mag_Init(I2C_HandleTypeDef *hi2c);
HAL_StatusTypeDef LSM9DS1_Mag_Read(LSM9DS1_MagRaw *sample);
uint8_t LSM9DS1_Mag_Address(void);

#endif /* LSM9DS1_H */
