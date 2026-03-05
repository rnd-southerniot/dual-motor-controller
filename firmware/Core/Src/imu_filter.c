#include "imu_filter.h"
#include "imu_l3gd20.h"
#include "imu_lsm303d.h"
#include "imu_lsm303.h"
#include "stm32f4xx_hal.h"
#include <math.h>

/* Accel source: 0=none, 1=LSM303D (external), 2=LSM303DLHC (on-board) */
static uint8_t g_accel_source = 0;
static float g_tilt_deg  = 0.0f;
static float g_rate_dps  = 0.0f;
static float g_bias_dps  = 0.0f;

static void read_accel(float *ax, float *ay, float *az)
{
    if (g_accel_source == 1)
        IMU_LSM303D_ReadAccelG(ax, ay, az);
    else
        IMU_LSM303_ReadAccelG(ax, ay, az);
}

void IMU_Filter_Init(void)
{
    float sum = 0.0f;
    float dummy_x, dummy_y, dummy_z;

    /* Gyro bias calibration */
    for (int i = 0; i < IMU_BIAS_SAMPLES; i++) {
        IMU_L3GD20_ReadDPS(&dummy_x, &dummy_y, &dummy_z);
        sum += dummy_z;
        HAL_Delay(5);
    }
    g_bias_dps = sum / (float)IMU_BIAS_SAMPLES;

    /* Determine accel source: prefer external LSM303D, fall back to on-board LSM303DLHC */
    if (IMU_LSM303D_Available()) {
        g_accel_source = 1;
    } else if (IMU_LSM303_WhoAmI() == 0x33U) {
        g_accel_source = 2;
    } else {
        g_accel_source = 0;
    }

    /* Always seed at 0 — robot must be held upright at boot/recal.
     * Accel seed would give the physical board tilt, not the balance point. */
    g_tilt_deg = 0.0f;
}

void IMU_Filter_Update(float dt)
{
    float gx, gy, gz;

    IMU_L3GD20_ReadDPS(&gx, &gy, &gz);
    gz -= g_bias_dps;
    g_rate_dps = gz;

    if (g_accel_source) {
        float ax, ay, az;
        read_accel(&ax, &ay, &az);
        float accel_angle = atan2f(ay, az) * RAD_TO_DEG;

        g_tilt_deg = IMU_FILTER_ALPHA * (g_tilt_deg + gz * dt)
                   + (1.0f - IMU_FILTER_ALPHA) * accel_angle;
    } else {
        g_tilt_deg += gz * dt;
    }
}

float IMU_GetTiltDeg(void)
{
    return g_tilt_deg;
}

float IMU_GetRateDPS(void)
{
    return g_rate_dps;
}
