/**
  ******************************************************************************
  * @file    lsm9ds1.c
  * @brief   LSM9DS1 magnetometer driver over I2C1 (polling). See lsm9ds1.h.
  ******************************************************************************
  */
#include "lsm9ds1.h"
#include "i2c.h"

/* Possible I2C addresses of the magnetometer (HAL 8-bit form, R/W = 0) */
#define LSM9DS1_ADDR_A 0x3Cu   /* 7-bit 0x1E */
#define LSM9DS1_ADDR_B 0x3Eu   /* 7-bit 0x1F */

static uint8_t g_magnetometer_addr = 0u;

/* Timeout of a single I2C transaction: a 2..7 byte access takes well
 * under 0.2 ms at 400 kHz; 100 ms is a generous safety margin. */
#define LSM9DS1_I2C_TIMEOUT_MS 100u

/* Writes one register of the magnetometer. */
static bool lsm9ds1_write_reg(uint8_t reg, uint8_t value)
{
    return HAL_I2C_Mem_Write(&hi2c1, g_magnetometer_addr, reg,
                             I2C_MEMADD_SIZE_8BIT, &value, 1u,
                             LSM9DS1_I2C_TIMEOUT_MS) == HAL_OK;
}

/* Reads one register of the magnetometer. */
static bool lsm9ds1_read_reg(uint8_t reg, uint8_t *value)
{
    return HAL_I2C_Mem_Read(&hi2c1, g_magnetometer_addr, reg,
                            I2C_MEMADD_SIZE_8BIT, value, 1u,
                            LSM9DS1_I2C_TIMEOUT_MS) == HAL_OK;
}

bool lsm9ds1_init(void)
{
    static const uint8_t addresses[2] = { LSM9DS1_ADDR_A, LSM9DS1_ADDR_B };
    uint8_t i;
    uint8_t who = 0u;

    for (i = 0u; i < 2u; i++)
    {
        g_magnetometer_addr = addresses[i];
        if (lsm9ds1_read_reg(LSM9DS1_REG_WHO_AM_I_M, &who) &&
            (who == LSM9DS1_WHO_AM_I_M_VALUE))
        {
            break;
        }
        g_magnetometer_addr = 0u;
    }
    if (g_magnetometer_addr == 0u)
    {
        return false;
    }

    if (!lsm9ds1_write_reg(LSM9DS1_REG_CTRL_REG1_M, 0xF4u) ||
        !lsm9ds1_write_reg(LSM9DS1_REG_CTRL_REG2_M, 0x00u) ||
        !lsm9ds1_write_reg(LSM9DS1_REG_CTRL_REG3_M, 0x00u) ||
        !lsm9ds1_write_reg(LSM9DS1_REG_CTRL_REG4_M, 0x0Cu) ||
        !lsm9ds1_write_reg(LSM9DS1_REG_CTRL_REG5_M, 0x00u))
    {
        return false;
    }
    return true;
}

bool lsm9ds1_read_mgauss(int32_t *x_mg, int32_t *y_mg, int32_t *z_mg)
{
    uint8_t raw[6];
    int16_t x;
    int16_t y;
    int16_t z;

    if (g_magnetometer_addr == 0u)
    {
        return false;
    }

    /* Six consecutive output registers, little-endian: L first, then H */
    if (HAL_I2C_Mem_Read(&hi2c1, g_magnetometer_addr, LSM9DS1_REG_OUT_X_L_M,
                         I2C_MEMADD_SIZE_8BIT, raw, sizeof(raw),
                         LSM9DS1_I2C_TIMEOUT_MS) != HAL_OK)
    {
        return false;
    }

    x = (int16_t)((uint16_t)raw[0] | ((uint16_t)raw[1] << 8));
    y = (int16_t)((uint16_t)raw[2] | ((uint16_t)raw[3] << 8));
    z = (int16_t)((uint16_t)raw[4] | ((uint16_t)raw[5] << 8));

    /* LSB -> milligauss: value * 0.14; intermediate math in int32 */
    *x_mg = ((int32_t)x * LSM9DS1_SENS_MGAUSS_PER_LSB_NUM) /
            LSM9DS1_SENS_MGAUSS_PER_LSB_DEN;
    *y_mg = ((int32_t)y * LSM9DS1_SENS_MGAUSS_PER_LSB_NUM) /
            LSM9DS1_SENS_MGAUSS_PER_LSB_DEN;
    *z_mg = ((int32_t)z * LSM9DS1_SENS_MGAUSS_PER_LSB_NUM) /
            LSM9DS1_SENS_MGAUSS_PER_LSB_DEN;
    return true;
}

uint8_t lsm9ds1_get_address(void)
{
    return g_magnetometer_addr;
}
