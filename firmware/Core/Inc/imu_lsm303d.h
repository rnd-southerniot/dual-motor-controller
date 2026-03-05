#ifndef IMU_LSM303D_H
#define IMU_LSM303D_H

#include <stdint.h>

/* LSM303D I2C addresses (8-bit) */
#define LSM303D_ADDR_SA0_HIGH  0x3AU
#define LSM303D_ADDR_SA0_LOW   0x3CU

/* Register addresses */
#define LSM303D_WHO_AM_I       0x0FU
#define LSM303D_CTRL1          0x20U
#define LSM303D_CTRL2          0x21U
#define LSM303D_OUT_X_L_A      0x28U

/* Expected WHO_AM_I */
#define LSM303D_WHO_AM_I_VAL   0x49U

/* Sensitivity at +/-2g: 0.061 mg/LSB */
#define LSM303D_ACC_SENSITIVITY_2G  0.000061f

uint8_t IMU_LSM303D_Init(void);
void    IMU_LSM303D_ReadAccelG(float *ax, float *ay, float *az);
uint8_t IMU_LSM303D_WhoAmI(void);
uint8_t IMU_LSM303D_Available(void);

#endif /* IMU_LSM303D_H */
