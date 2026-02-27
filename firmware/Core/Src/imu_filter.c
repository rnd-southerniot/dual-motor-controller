/**
 * @file    imu_filter.c
 * @brief   Complementary filter for tilt angle estimation.
 *
 * Fuses L3GD20 gyroscope (bias-corrected) and LSM303DLHC accelerometer into
 * a single tilt angle estimate. The filter is:
 *
 *   tilt = ALPHA * (tilt + gz * dt) + (1 - ALPHA) * accel_angle
 *
 * where ALPHA = 0.98 (trust gyro for fast dynamics, accel for drift correction).
 *
 * Axis convention: atan2f(ay, az) — Y-forward, Z-up board mounting.
 * If the physical axis is wrong, only the atan2f arguments and gz selection
 * need changing (validated empirically in plan 02-03).
 */

#include "imu_filter.h"
#include "imu_l3gd20.h"
#include "imu_lsm303.h"
#include "stm32f4xx_hal.h"
#include <math.h>

/* ---- Module state ---- */
static float g_tilt_deg  = 0.0f;   /**< Current tilt angle estimate (degrees) */
static float g_bias_dps  = 0.0f;   /**< Gyro Z-axis static bias (degrees/sec) */

/* ---- Public API ---- */

/**
 * @brief  Calibrate gyro bias and seed initial tilt from accelerometer.
 *
 *         Collects IMU_BIAS_SAMPLES (200) gyro readings at 5 ms intervals
 *         (~1 second total), averages the Z-axis to obtain the static bias.
 *         Then reads the accelerometer once to set the starting tilt angle.
 *
 *         HAL_Delay() is acceptable here because this runs once at boot,
 *         before the super-loop and control tick begin.
 */
void IMU_Filter_Init(void)
{
    float sum = 0.0f;
    float dummy_x, dummy_y, dummy_z;

    /* Gyro bias calibration: average IMU_BIAS_SAMPLES Z-axis readings */
    for (int i = 0; i < IMU_BIAS_SAMPLES; i++) {
        IMU_L3GD20_ReadDPS(&dummy_x, &dummy_y, &dummy_z);
        sum += dummy_z;
        HAL_Delay(5);   /* 5 ms * 200 samples = ~1 second */
    }
    g_bias_dps = sum / (float)IMU_BIAS_SAMPLES;

    /* Seed initial tilt angle from accelerometer (avoids startup transient) */
    float ax, ay, az;
    IMU_LSM303_ReadAccelG(&ax, &ay, &az);
    g_tilt_deg = atan2f(ay, az) * RAD_TO_DEG;
}

/**
 * @brief  Update tilt estimate using complementary filter.
 * @param  dt  Seconds since last call (nominal 0.004 s at 250 Hz).
 */
void IMU_Filter_Update(float dt)
{
    float gx, gy, gz;
    float ax, ay, az;

    /* Read sensors */
    IMU_L3GD20_ReadDPS(&gx, &gy, &gz);
    IMU_LSM303_ReadAccelG(&ax, &ay, &az);

    /* Subtract static bias from gyro Z axis */
    gz -= g_bias_dps;

    /* Accelerometer tilt angle (Y-forward, Z-up convention) */
    float accel_angle = atan2f(ay, az) * RAD_TO_DEG;

    /* Complementary filter: ALPHA trusts gyro, (1-ALPHA) trusts accel */
    g_tilt_deg = IMU_FILTER_ALPHA * (g_tilt_deg + gz * dt)
               + (1.0f - IMU_FILTER_ALPHA) * accel_angle;
}

/**
 * @brief  Return current tilt angle estimate.
 * @retval Tilt angle in degrees.
 */
float IMU_GetTiltDeg(void)
{
    return g_tilt_deg;
}
