/**
 * @file    imu_lsm303.h
 * @brief   LSM303DLHC accelerometer driver for STM32F429I-Discovery (I2C3).
 *
 * Uses the BSP IOE transport (IOE_Init / IOE_Read / IOE_Write / IOE_ReadMultiple)
 * from stm32f429i_discovery.c. The I2C bus is operated at 400 kHz, set via
 * -DBSP_I2C_SPEED=400000 in the Makefile.
 *
 * Only the accelerometer is used; the magnetometer (0x3CU address) is not
 * initialised by this driver.
 */

#ifndef IMU_LSM303_H
#define IMU_LSM303_H

#include <stdint.h>

/* I2C device address -------------------------------------------------------*/
/** 8-bit write address for the LSM303DLHC accelerometer (0x19 << 1) */
#define LSM303DLHC_ACC_I2C_ADDR   0x32U

/* Register addresses -------------------------------------------------------*/
#define LSM303DLHC_WHO_AM_I_ADDR  0x0FU
#define LSM303DLHC_CTRL_REG1_A    0x20U
#define LSM303DLHC_CTRL_REG4_A    0x23U
#define LSM303DLHC_OUT_X_L_A      0x28U

/* WHO_AM_I expected value --------------------------------------------------*/
#define LSM303DLHC_WHO_AM_I_VAL   0x33U

/* Sensitivity --------------------------------------------------------------*/
/**
 * g per LSB at +/-2 g full scale, high-resolution mode (12-bit, left-aligned).
 * Raw value is 16-bit; right-shift by 4 gives 12-bit, then multiply by 1 mg/LSB.
 * Datasheet: 1 mg/digit in HR mode at 2 g FS => 0.001 g/LSB.
 */
#define LSM303DLHC_ACC_SENSITIVITY_2G  0.001f

/* Public API ---------------------------------------------------------------*/

/**
 * @brief  Initialise the LSM303DLHC accelerometer via I2C3 (IOE transport).
 *         Configures 100 Hz ODR, +/-2 g high-resolution mode, all axes enabled.
 * @retval 1 on success, 0 if WHO_AM_I check fails.
 */
uint8_t IMU_LSM303_Init(void);

/**
 * @brief  Read acceleration for all three axes.
 * @param  ax  Output: acceleration along X axis in g.
 * @param  ay  Output: acceleration along Y axis in g.
 * @param  az  Output: acceleration along Z axis in g.
 */
void IMU_LSM303_ReadAccelG(float *ax, float *ay, float *az);

/**
 * @brief  Read raw WHO_AM_I register byte (diagnostic helper).
 * @retval WHO_AM_I value read from device.
 */
uint8_t IMU_LSM303_WhoAmI(void);

#endif /* IMU_LSM303_H */
