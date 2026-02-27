/**
 * @file    imu_filter.h
 * @brief   Complementary filter stub for tilt angle estimation.
 *
 * This stub satisfies the build for plan 02-01. The full implementation
 * (gyro + accelerometer fusion) is provided in plan 02-02.
 */

#ifndef IMU_FILTER_H
#define IMU_FILTER_H

#include <stdint.h>

/**
 * @brief  Initialise the complementary filter state.
 *         Stub: does nothing until plan 02-02 is implemented.
 */
void IMU_Filter_Init(void);

/**
 * @brief  Update the complementary filter with a new sensor sample.
 * @param  dt  Time delta since last call in seconds.
 *             Stub: does nothing until plan 02-02 is implemented.
 */
void IMU_Filter_Update(float dt);

/**
 * @brief  Return the current tilt angle estimate in degrees.
 * @retval Tilt angle in degrees (stub returns 0.0f).
 */
float IMU_GetTiltDeg(void);

#endif /* IMU_FILTER_H */
