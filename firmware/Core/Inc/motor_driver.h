#ifndef MOTOR_DRIVER_H
#define MOTOR_DRIVER_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

typedef struct {
    TIM_HandleTypeDef htim;
    uint8_t ready;
    int16_t current_pwm;
    /* Diagnostic: HAL return codes from init */
    HAL_StatusTypeDef init_rc_pwm;
    HAL_StatusTypeDef init_rc_ch;
    HAL_StatusTypeDef init_rc_start;
} MotorDriver;

void    Motor_Init(MotorDriver *drv);
void    Motor_SetOutput(MotorDriver *drv, int16_t pwm_permille);
void    Motor_Stop(MotorDriver *drv);
void    Motor_EmergencyStop(MotorDriver *drv);
int16_t Motor_GetPWM(const MotorDriver *drv);
void    Motor_DebugDump(const MotorDriver *drv);

#endif /* MOTOR_DRIVER_H */
