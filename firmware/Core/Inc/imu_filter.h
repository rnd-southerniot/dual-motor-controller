/**
 * @file    imu_filter.h
 * @brief   Complementary filter for tilt angle estimation.
 *
 * Fuses L3GD20 gyroscope and LSM303DLHC accelerometer into a single
 * tilt angle estimate using a first-order complementary filter.
 * Gyro bias is calibrated at boot using IMU_BIAS_SAMPLES readings.
 */

#ifndef IMU_FILTER_H
#define IMU_FILTER_H

#include <stdint.h>

/** Gyro trust factor (1 - accel trust factor). Higher = trust gyro more.
 *  Used when external accelerometer (LSM303D) is available.
 *  Falls back to 1.0 (pure gyro) if no accelerometer detected. */
#define IMU_FILTER_ALPHA  0.96f

/** Number of gyro samples used for bias calibration at boot (~1 second). */
#define IMU_BIAS_SAMPLES  200

/** Conversion factor: radians to degrees (180 / pi). */
#define RAD_TO_DEG        57.2957795f

/**
 * @brief  Initialise the complementary filter.
 *
 *         Performs gyro bias calibration by collecting IMU_BIAS_SAMPLES (200)
 *         gyroscope readings over ~1 second and averaging them to compute the
 *         static bias. Also seeds the initial tilt angle from the accelerometer.
 *         Call once at boot before the control loop starts.
 */
void IMU_Filter_Init(void);

/**
 * @brief  Update the complementary filter with a new sensor sample.
 * @param  dt  Time delta since last call in seconds.
 *
 *         Reads both sensors, subtracts gyro bias, and applies the
 *         complementary filter:
 *         tilt = ALPHA * (tilt + gz * dt) + (1 - ALPHA) * accel_angle
 *
 *         Call at 250 Hz (dt = 0.004 s) inside the control tick.
 */
void IMU_Filter_Update(float dt);

/**
 * @brief  Return the current tilt angle estimate in degrees.
 * @retval Tilt angle in degrees.
 */
float IMU_GetTiltDeg(void);

/**
 * @brief  Return the current gyro tilt rate (bias-corrected) in deg/s.
 * @retval Angular rate around the tilt axis in degrees per second.
 */
float IMU_GetRateDPS(void);

#endif /* IMU_FILTER_H */
