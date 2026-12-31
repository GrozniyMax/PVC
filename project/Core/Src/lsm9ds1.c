#include "lsm9ds1.h"

#define LSM9DS1_WHO_AM_I_M       0x0FU
#define LSM9DS1_WHO_AM_I_VALUE   0x3DU
#define LSM9DS1_CTRL_REG1_M      0x20U
#define LSM9DS1_CTRL_REG2_M      0x21U
#define LSM9DS1_CTRL_REG3_M      0x22U
#define LSM9DS1_CTRL_REG4_M      0x23U
#define LSM9DS1_CTRL_REG5_M      0x24U
#define LSM9DS1_STATUS_REG_M     0x27U
#define LSM9DS1_OUT_X_L_M        0x28U

static I2C_HandleTypeDef *sensor_i2c;
static uint8_t sensor_address;

static HAL_StatusTypeDef ReadRegister(uint8_t reg, uint8_t *value)
{
    return HAL_I2C_Mem_Read(sensor_i2c, sensor_address, reg,
                            I2C_MEMADD_SIZE_8BIT, value, 1U, 20U);
}

static HAL_StatusTypeDef WriteRegister(uint8_t reg, uint8_t value)
{
    return HAL_I2C_Mem_Write(sensor_i2c, sensor_address, reg,
                             I2C_MEMADD_SIZE_8BIT, &value, 1U, 20U);
}

HAL_StatusTypeDef LSM9DS1_Mag_Init(I2C_HandleTypeDef *hi2c)
{
    static const uint8_t addresses[] = {0x1CU << 1U, 0x1EU << 1U};
    uint8_t who_am_i;
    size_t i;

    if (hi2c == NULL)
    {
        return HAL_ERROR;
    }
    sensor_i2c = hi2c;
    sensor_address = 0U;

    for (i = 0U; i < (sizeof(addresses) / sizeof(addresses[0])); ++i)
    {
        sensor_address = addresses[i];
        if ((ReadRegister(LSM9DS1_WHO_AM_I_M, &who_am_i) == HAL_OK) &&
            (who_am_i == LSM9DS1_WHO_AM_I_VALUE))
        {
            break;
        }
        sensor_address = 0U;
    }
    if (sensor_address == 0U)
    {
        return HAL_ERROR;
    }

    /* 20 Hz, ultra-high-performance XY, +/-4 gauss, continuous mode,
       ultra-high-performance Z, block-data-update enabled. */
    if ((WriteRegister(LSM9DS1_CTRL_REG1_M, 0x74U) != HAL_OK) ||
        (WriteRegister(LSM9DS1_CTRL_REG2_M, 0x00U) != HAL_OK) ||
        (WriteRegister(LSM9DS1_CTRL_REG3_M, 0x00U) != HAL_OK) ||
        (WriteRegister(LSM9DS1_CTRL_REG4_M, 0x0CU) != HAL_OK) ||
        (WriteRegister(LSM9DS1_CTRL_REG5_M, 0x40U) != HAL_OK))
    {
        sensor_address = 0U;
        return HAL_ERROR;
    }
    HAL_Delay(20U);
    return HAL_OK;
}

HAL_StatusTypeDef LSM9DS1_Mag_Read(LSM9DS1_MagRaw *sample)
{
    uint8_t data[6];

    if ((sample == NULL) || (sensor_i2c == NULL) || (sensor_address == 0U))
    {
        return HAL_ERROR;
    }
    /* Read the latest coherent sample on every scheduler tick. Waiting for
       ZYXDA here is unsafe when sensor ODR and polling frequency are close:
       clock drift can make every poll occur just before the flag is set.
       BDU keeps all six bytes from the same conversion. Bit 7 enables
       register-address auto-increment for the six-byte read. */
    if (HAL_I2C_Mem_Read(sensor_i2c, sensor_address,
                         LSM9DS1_OUT_X_L_M | 0x80U,
                         I2C_MEMADD_SIZE_8BIT, data, sizeof(data), 20U) != HAL_OK)
    {
        return HAL_ERROR;
    }
    sample->x = (int16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8U));
    sample->y = (int16_t)((uint16_t)data[2] | ((uint16_t)data[3] << 8U));
    sample->z = (int16_t)((uint16_t)data[4] | ((uint16_t)data[5] << 8U));
    return HAL_OK;
}

uint8_t LSM9DS1_Mag_Address(void)
{
    return (uint8_t)(sensor_address >> 1U);
}
