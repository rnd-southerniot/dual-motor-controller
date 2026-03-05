/**
 * @file    imu_l3gd20.c
 * @brief   L3GD20 gyroscope driver — BSP GYRO_IO transport (SPI5, PC1 CS).
 *
 * Transport layer: GYRO_IO_Init / GYRO_IO_Read / GYRO_IO_Write defined in
 * Drivers/BSP/STM32F429I-Discovery/stm32f429i_discovery.c.
 *
 * Register configuration:
 *   CTRL_REG1 = 0xAF -> ODR 380 Hz, BW 20 Hz, power on, XYZ enabled
 *   CTRL_REG4 = 0x10 -> 500 dps full scale, continuous update
 */

#include "imu_l3gd20.h"
#include "stm32f429i_discovery.h"

/* GYRO_IO functions are defined in stm32f429i_discovery.c but not declared   */
/* in its header (they are BSP-internal link functions). Declare them here.   */
extern void    GYRO_IO_Init(void);
extern void    GYRO_IO_Write(uint8_t *pBuffer, uint8_t WriteAddr, uint16_t NumByteToWrite);
extern void    GYRO_IO_Read(uint8_t *pBuffer, uint8_t ReadAddr, uint16_t NumByteToRead);

/* ---------------------------------------------------------------------------
 * Public functions
 * ---------------------------------------------------------------------------*/

/**
 * @brief  Initialise the L3GD20 gyroscope.
 * @retval 1 on success, 0 if WHO_AM_I does not match.
 */
uint8_t IMU_L3GD20_Init(void)
{
    uint8_t who = 0U;
    uint8_t ctrl = 0U;

    /* Configure SPI5, GPIOF, and gyro CS pin (PC1) */
    GYRO_IO_Init();

    /* Read WHO_AM_I to verify the device is present */
    GYRO_IO_Read(&who, L3GD20_WHO_AM_I_ADDR, 1U);

    /* Accept 0xD3 (I3G4250D), 0xD4 (L3GD20), 0xD5 (tape-and-reel), 0xD7 (L3GD20H) */
    if ((who != 0xD3U) && (who != I_AM_L3GD20) && (who != I_AM_L3GD20_TR) && (who != 0xD7U))
    {
        return 0U;
    }

    /* CTRL_REG1: ODR=380 Hz, BW=20 Hz, PD=1 (normal), Zen=Yen=Xen=1 */
    /* Bit pattern: 1010 1111 = 0xAF */
    ctrl = 0xAFU;
    GYRO_IO_Write(&ctrl, L3GD20_CTRL_REG1_ADDR, 1U);

    /* CTRL_REG4: BDU=0, BLE=0, FS=01 (500 dps), ST=00, SIM=0 */
    /* Bit pattern: 0001 0000 = 0x10 */
    ctrl = 0x10U;
    GYRO_IO_Write(&ctrl, L3GD20_CTRL_REG4_ADDR, 1U);

    return 1U;
}

/**
 * @brief  Read angular rate for all three axes.
 * @param  x_dps  Output: angular rate around X axis in degrees/second.
 * @param  y_dps  Output: angular rate around Y axis in degrees/second.
 * @param  z_dps  Output: angular rate around Z axis in degrees/second.
 */
void IMU_L3GD20_ReadDPS(float *x_dps, float *y_dps, float *z_dps)
{
    uint8_t buf[6];
    int16_t raw_x, raw_y, raw_z;

    /* Read 6 output registers starting at OUT_X_L (auto-increment via BSP) */
    GYRO_IO_Read(buf, L3GD20_OUT_X_L_ADDR, 6U);

    /* Assemble little-endian 16-bit signed values */
    raw_x = (int16_t)((uint16_t)buf[1] << 8U | (uint16_t)buf[0]);
    raw_y = (int16_t)((uint16_t)buf[3] << 8U | (uint16_t)buf[2]);
    raw_z = (int16_t)((uint16_t)buf[5] << 8U | (uint16_t)buf[4]);

    /* Scale to degrees per second */
    *x_dps = (float)raw_x * L3GD20_SENSITIVITY_500DPS;
    *y_dps = (float)raw_y * L3GD20_SENSITIVITY_500DPS;
    *z_dps = (float)raw_z * L3GD20_SENSITIVITY_500DPS;
}

/**
 * @brief  Read raw WHO_AM_I register byte (diagnostic helper).
 * @retval WHO_AM_I value read from device.
 */
uint8_t IMU_L3GD20_WhoAmI(void)
{
    uint8_t who = 0U;
    GYRO_IO_Read(&who, L3GD20_WHO_AM_I_ADDR, 1U);
    return who;
}
