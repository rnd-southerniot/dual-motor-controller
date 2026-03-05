#include "imu_lsm303d.h"
#include "stm32f429i_discovery.h"

extern void     IOE_Init(void);
extern void     IOE_Write(uint8_t Addr, uint8_t Reg, uint8_t Value);
extern uint8_t  IOE_Read(uint8_t Addr, uint8_t Reg);
extern uint16_t IOE_ReadMultiple(uint8_t Addr, uint8_t Reg, uint8_t *pBuffer, uint16_t Length);

static uint8_t g_addr = 0;
static uint8_t g_available = 0;

uint8_t IMU_LSM303D_Init(void)
{
    IOE_Init();

    /* Auto-detect I2C address: try SA0=HIGH first, then SA0=LOW */
    uint8_t who;

    who = IOE_Read(LSM303D_ADDR_SA0_HIGH, LSM303D_WHO_AM_I);
    if (who == LSM303D_WHO_AM_I_VAL) {
        g_addr = LSM303D_ADDR_SA0_HIGH;
    } else {
        who = IOE_Read(LSM303D_ADDR_SA0_LOW, LSM303D_WHO_AM_I);
        if (who == LSM303D_WHO_AM_I_VAL) {
            g_addr = LSM303D_ADDR_SA0_LOW;
        } else {
            g_available = 0;
            return 0U;
        }
    }

    /* CTRL1: 100Hz ODR (0110), BDU=0, XYZ enabled (111) = 0x67 */
    IOE_Write(g_addr, LSM303D_CTRL1, 0x67U);

    /* CTRL2: +/-2g full scale (000), default filters = 0x00 */
    IOE_Write(g_addr, LSM303D_CTRL2, 0x00U);

    g_available = 1;
    return 1U;
}

uint8_t IMU_LSM303D_WhoAmI(void)
{
    if (g_addr == 0) return 0;
    return IOE_Read(g_addr, LSM303D_WHO_AM_I);
}

void IMU_LSM303D_ReadAccelG(float *ax, float *ay, float *az)
{
    if (!g_available) {
        *ax = 0.0f;
        *ay = 0.0f;
        *az = 0.0f;
        return;
    }

    uint8_t buf[6];
    /* Auto-increment: set MSB of sub-address register */
    IOE_ReadMultiple(g_addr, LSM303D_OUT_X_L_A | 0x80U, buf, 6U);

    int16_t raw_x = (int16_t)((uint16_t)buf[1] << 8U | (uint16_t)buf[0]);
    int16_t raw_y = (int16_t)((uint16_t)buf[3] << 8U | (uint16_t)buf[2]);
    int16_t raw_z = (int16_t)((uint16_t)buf[5] << 8U | (uint16_t)buf[4]);

    /* LSM303D is 16-bit (no right-shift needed, unlike LSM303DLHC 12-bit) */
    *ax = (float)raw_x * LSM303D_ACC_SENSITIVITY_2G;
    *ay = (float)raw_y * LSM303D_ACC_SENSITIVITY_2G;
    *az = (float)raw_z * LSM303D_ACC_SENSITIVITY_2G;
}

uint8_t IMU_LSM303D_Available(void)
{
    return g_available;
}
