/**
 * @file    imu_filter.c
 * @brief   Complementary filter stub — full implementation in plan 02-02.
 *
 * All functions are intentionally empty or return zero. The complementary
 * filter algorithm (gyroscope + accelerometer fusion) will be implemented
 * in plan 02-02 once both sensor drivers are validated.
 */

#include "imu_filter.h"

/**
 * @brief  Initialise the complementary filter state.
 *         Stub: no-op until plan 02-02.
 */
void IMU_Filter_Init(void)
{
    /* Stub: implemented in plan 02-02 */
}

/**
 * @brief  Update the complementary filter with a new sensor sample.
 * @param  dt  Time delta since last call in seconds (unused in stub).
 */
void IMU_Filter_Update(float dt)
{
    (void)dt; /* suppress unused-parameter warning */
}

/**
 * @brief  Return current tilt angle estimate.
 * @retval 0.0f (stub — real fusion implemented in plan 02-02).
 */
float IMU_GetTiltDeg(void)
{
    return 0.0f;
}
