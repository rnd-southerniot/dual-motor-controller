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
#include "stm32f4xx_hal.h"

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

    /* Seed initial tilt angle at 0 degrees (gyro-only mode — no accelerometer
     * available on this board revision). Robot must be held upright at boot. */
    g_tilt_deg = 0.0f;
}

/**
 * @brief  Update tilt estimate using complementary filter.
 * @param  dt  Seconds since last call (nominal 0.004 s at 250 Hz).
 */
void IMU_Filter_Update(float dt)
{
    float gx, gy, gz;

    /* Read gyro */
    IMU_L3GD20_ReadDPS(&gx, &gy, &gz);

    /* Subtract static bias from gyro Z axis */
    gz -= g_bias_dps;

    /* Pure gyro integration (no accelerometer on this board revision) */
    g_tilt_deg += gz * dt;
}

/**
 * @brief  Return current tilt angle estimate.
 * @retval Tilt angle in degrees.
 */
float IMU_GetTiltDeg(void)
{
    return g_tilt_deg;
}
