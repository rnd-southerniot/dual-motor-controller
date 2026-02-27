#ifndef MOTOR_CONFIG_H
#define MOTOR_CONFIG_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

#define NUM_MOTORS  2

typedef struct {
    /* PWM */
    GPIO_TypeDef   *pwm_port;
    uint16_t        pwm_pin;
    uint8_t         pwm_af;
    TIM_TypeDef    *pwm_timer;
    uint32_t        pwm_channel;

    /* Direction */
    GPIO_TypeDef   *dir_port;
    uint16_t        dir_a_pin;
    uint16_t        dir_b_pin;

    /* Encoder */
    GPIO_TypeDef   *enc_port;
    uint16_t        enc_a_pin;
    uint16_t        enc_b_pin;
} MotorConfig;

/* Global config table — defined in motor_config.c */
extern const MotorConfig g_motor_config[NUM_MOTORS];

#endif /* MOTOR_CONFIG_H */
