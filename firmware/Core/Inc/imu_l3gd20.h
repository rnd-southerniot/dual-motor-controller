/**
 * @file    imu_l3gd20.h
 * @brief   L3GD20 gyroscope driver for STM32F429I-Discovery (SPI5).
 *
 * Uses the BSP GYRO_IO transport (GYRO_IO_Init / GYRO_IO_Read / GYRO_IO_Write)
 * from stm32f429i_discovery.c. Do NOT call BSP_GYRO_Init() -- that function
 * belongs to a BSP extension not included in this repo.
 */

#ifndef IMU_L3GD20_H
#define IMU_L3GD20_H

#include <stdint.h>

/* Register addresses -------------------------------------------------------*/
#define L3GD20_WHO_AM_I_ADDR   0x0FU
#define L3GD20_CTRL_REG1_ADDR  0x20U
#define L3GD20_CTRL_REG4_ADDR  0x23U
#define L3GD20_OUT_X_L_ADDR    0x28U

/* WHO_AM_I expected values -------------------------------------------------*/
#define I_AM_L3GD20            0xD4U  /* standard silicon rev         */
#define I_AM_L3GD20_TR         0xD5U  /* tape-and-reel marking variant */

/* Sensitivity --------------------------------------------------------------*/
/** dps per LSB at 500 dps full-scale (datasheet: 17.50 mdps/digit) */
#define L3GD20_SENSITIVITY_500DPS  0.01750f

/* Public API ---------------------------------------------------------------*/

/**
 * @brief  Initialise the L3GD20 via SPI5 (GYRO_IO transport).
 *         Configures 380 Hz ODR, 500 dps full scale, all axes enabled.
 * @retval 1 on success, 0 if WHO_AM_I check fails.
 */
uint8_t IMU_L3GD20_Init(void);

/**
 * @brief  Read angular rate for all three axes.
 * @param  x_dps  Output: angular rate around X axis in degrees/second.
 * @param  y_dps  Output: angular rate around Y axis in degrees/second.
 * @param  z_dps  Output: angular rate around Z axis in degrees/second.
 */
void IMU_L3GD20_ReadDPS(float *x_dps, float *y_dps, float *z_dps);

/**
 * @brief  Read raw WHO_AM_I byte from the device.
 * @retval WHO_AM_I register value (diagnostic helper).
 */
uint8_t IMU_L3GD20_WhoAmI(void);

#endif /* IMU_L3GD20_H */
