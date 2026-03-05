/**
 * @file    imu_lsm303.c
 * @brief   LSM303DLHC accelerometer driver — BSP IOE transport (I2C3).
 *
 * Transport layer: IOE_Init / IOE_Read / IOE_Write / IOE_ReadMultiple defined
 * in Drivers/BSP/STM32F429I-Discovery/stm32f429i_discovery.c.
 *
 * I2C speed is set to 400 kHz via -DBSP_I2C_SPEED=400000 in the Makefile,
 * which overrides the BSP default of 100 kHz.
 *
 * Register configuration:
 *   CTRL_REG1_A = 0x57 -> ODR 100 Hz, normal mode, XYZ enabled
 *   CTRL_REG4_A = 0x88 -> BDU=1, +/-2 g full scale, high-resolution
 */

#include "imu_lsm303.h"
#include "stm32f429i_discovery.h"

/* IOE functions are defined in stm32f429i_discovery.c but not declared in its */
/* header (they are BSP-internal link functions). Declare them here.           */
extern void     IOE_Init(void);
extern void     IOE_Write(uint8_t Addr, uint8_t Reg, uint8_t Value);
extern uint8_t  IOE_Read(uint8_t Addr, uint8_t Reg);
extern uint16_t IOE_ReadMultiple(uint8_t Addr, uint8_t Reg, uint8_t *pBuffer, uint16_t Length);

/* ---------------------------------------------------------------------------
 * Public functions
 * ---------------------------------------------------------------------------*/

/**
 * @brief  Initialise the LSM303DLHC accelerometer.
 * @retval 1 on success, 0 if WHO_AM_I does not match 0x33.
 */
uint8_t IMU_LSM303_Init(void)
{
    uint8_t who = 0U;

    /* Initialise I2C3 at BSP_I2C_SPEED (400 kHz) */
    IOE_Init();

    /* Read WHO_AM_I to verify the accelerometer is responding */
    who = IOE_Read(LSM303DLHC_ACC_I2C_ADDR, LSM303DLHC_WHO_AM_I_ADDR);
    if (who != LSM303DLHC_WHO_AM_I_VAL)
    {
        return 0U;
    }

    /* CTRL_REG1_A: ODR=100 Hz (0101), LPen=0, Zen=Yen=Xen=1 */
    /* Bit pattern: 0101 0111 = 0x57 */
    IOE_Write(LSM303DLHC_ACC_I2C_ADDR, LSM303DLHC_CTRL_REG1_A, 0x57U);

    /* CTRL_REG4_A: BDU=1, BLE=0, FS=00 (+/-2 g), HR=1, ST=00, SIM=0 */
    /* Bit pattern: 1000 1000 = 0x88 */
    IOE_Write(LSM303DLHC_ACC_I2C_ADDR, LSM303DLHC_CTRL_REG4_A, 0x88U);

    return 1U;
}

/**
 * @brief  Read acceleration for all three axes.
 * @param  ax  Output: acceleration along X axis in g.
 * @param  ay  Output: acceleration along Y axis in g.
 * @param  az  Output: acceleration along Z axis in g.
 */
uint8_t IMU_LSM303_WhoAmI(void)
{
    return IOE_Read(LSM303DLHC_ACC_I2C_ADDR, LSM303DLHC_WHO_AM_I_ADDR);
}

void IMU_LSM303_ReadAccelG(float *ax, float *ay, float *az)
{
    uint8_t buf[6];
    int16_t raw_x, raw_y, raw_z;

    /* Read 6 output registers with auto-increment (OR 0x80 sets MSB=1) */
    IOE_ReadMultiple(LSM303DLHC_ACC_I2C_ADDR,
                     LSM303DLHC_OUT_X_L_A | 0x80U,
                     buf,
                     6U);

    /* Assemble little-endian 16-bit values (left-aligned 12-bit in HR mode) */
    raw_x = (int16_t)((uint16_t)buf[1] << 8U | (uint16_t)buf[0]);
    raw_y = (int16_t)((uint16_t)buf[3] << 8U | (uint16_t)buf[2]);
    raw_z = (int16_t)((uint16_t)buf[5] << 8U | (uint16_t)buf[4]);

    /* Right-shift by 4 to extract 12-bit signed value (HR mode, left-aligned) */
    raw_x >>= 4;
    raw_y >>= 4;
    raw_z >>= 4;

    /* Scale to g */
    *ax = (float)raw_x * LSM303DLHC_ACC_SENSITIVITY_2G;
    *ay = (float)raw_y * LSM303DLHC_ACC_SENSITIVITY_2G;
    *az = (float)raw_z * LSM303DLHC_ACC_SENSITIVITY_2G;
}
