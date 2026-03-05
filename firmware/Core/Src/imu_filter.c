#include "imu_filter.h"
#include "imu_l3gd20.h"
#include "imu_lsm303d.h"
#include "stm32f4xx_hal.h"
#include <math.h>

static float g_tilt_deg  = 0.0f;
static float g_bias_dps  = 0.0f;
static uint8_t g_accel_available = 0;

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

    /* Check if external LSM303D accelerometer is available */
    g_accel_available = IMU_LSM303D_Available();

    if (g_accel_available) {
        /* Seed tilt from accelerometer */
        float ax, ay, az;
        IMU_LSM303D_ReadAccelG(&ax, &ay, &az);
        g_tilt_deg = atan2f(ay, az) * RAD_TO_DEG;
    } else {
        /* No accelerometer — must be held upright at boot */
        g_tilt_deg = 0.0f;
    }
}

void IMU_Filter_Update(float dt)
{
    float gx, gy, gz;

    IMU_L3GD20_ReadDPS(&gx, &gy, &gz);
    gz -= g_bias_dps;

    if (g_accel_available) {
        /* Complementary filter: fuse gyro + accelerometer */
        float ax, ay, az;
        IMU_LSM303D_ReadAccelG(&ax, &ay, &az);
        float accel_angle = atan2f(ay, az) * RAD_TO_DEG;

        g_tilt_deg = IMU_FILTER_ALPHA * (g_tilt_deg + gz * dt)
                   + (1.0f - IMU_FILTER_ALPHA) * accel_angle;
    } else {
        /* Pure gyro integration fallback */
        g_tilt_deg += gz * dt;
    }
}

float IMU_GetTiltDeg(void)
{
    return g_tilt_deg;
}
