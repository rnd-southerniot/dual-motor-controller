#ifndef MOTOR_DRIVER_H
#define MOTOR_DRIVER_H

#include "stm32f4xx_hal.h"
#include "motor_config.h"
#include <stdint.h>

typedef struct {
    TIM_HandleTypeDef htim;
    uint32_t        pwm_channel;
    GPIO_TypeDef   *dir_port;
    uint16_t        dir_a_pin;
    uint16_t        dir_b_pin;
    uint8_t ready;
    int16_t current_pwm;
    /* Diagnostic: HAL return codes from init */
    HAL_StatusTypeDef init_rc_pwm;
    HAL_StatusTypeDef init_rc_ch;
    HAL_StatusTypeDef init_rc_start;
} MotorDriver;

void    Motor_Init(MotorDriver *drv, const MotorConfig *cfg);
void    Motor_SetOutput(MotorDriver *drv, int16_t pwm_permille);
void    Motor_Stop(MotorDriver *drv);
void    Motor_EmergencyStop(MotorDriver *drv);
int16_t Motor_GetPWM(const MotorDriver *drv);
void    Motor_DebugDump(const MotorDriver *drv);

#endif /* MOTOR_DRIVER_H */
