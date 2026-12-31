/**
  ******************************************************************************
  * @file    lsm9ds1.h
  * @brief   Driver of the iNEMO LSM9DS1 inertial module of the SDK-1.1M
  *          stand (I2C). Only the magnetometer part is used by the compass.
  *
  *          The LSM9DS1 answers at I2C address 0x1E or 0x1F depending on the
  *          SA1 pin wiring, so the driver probes both addresses and checks
  *          the WHO_AM_I_M register (0x3D). The magnetic field values are
  *          returned in milligauss: the +-4 gauss full scale (sensitivity
  *          0.14 mgauss/LSB) is selected at initialization.
  ******************************************************************************
  */
#ifndef LSM9DS1_H
#define LSM9DS1_H

#include <stdint.h>
#include <stdbool.h>

/* LSM9DS1 magnetometer register map (datasheet DS10326) */
#define LSM9DS1_REG_OFFSET_X_L_M   0x05u
#define LSM9DS1_REG_WHO_AM_I_M     0x0Fu
#define LSM9DS1_REG_CTRL_REG1_M    0x20u
#define LSM9DS1_REG_CTRL_REG2_M    0x21u
#define LSM9DS1_REG_CTRL_REG3_M    0x22u
#define LSM9DS1_REG_CTRL_REG4_M    0x23u
#define LSM9DS1_REG_CTRL_REG5_M    0x24u
#define LSM9DS1_REG_STATUS_REG_M   0x27u
#define LSM9DS1_REG_OUT_X_L_M      0x28u

#define LSM9DS1_WHO_AM_I_M_VALUE   0x3Du

/* Sensitivity of the magnetometer at the +-4 gauss full scale */
#define LSM9DS1_SENS_MGAUSS_PER_LSB_NUM 14u  /* 0.14 mgauss/LSB */
#define LSM9DS1_SENS_MGAUSS_PER_LSB_DEN 100u

/*
 * Detects the module (both possible I2C addresses), performs the power-on
 * configuration of the magnetometer:
 *   CTRL_REG1_M = 0xF4 - temperature compensation on, X/Y ultra-high
 *                        performance mode, ODR 20 Hz;
 *   CTRL_REG2_M = 0x00 - full scale +-4 gauss;
 *   CTRL_REG3_M = 0x00 - continuous conversion mode;
 *   CTRL_REG4_M = 0x0C - Z axis ultra-high performance mode.
 * Returns true on success (module found and configured).
 */
bool lsm9ds1_init(void);

/*
 * Reads the magnetic field vector in milligauss. The values are the latest
 * completed conversion of the sensor. Returns false on an I2C error.
 */
bool lsm9ds1_read_mgauss(int32_t *x_mg, int32_t *y_mg, int32_t *z_mg);

/* Returns the detected I2C address of the magnetometer (HAL 8-bit form). */
uint8_t lsm9ds1_get_address(void);

#endif /* LSM9DS1_H */
