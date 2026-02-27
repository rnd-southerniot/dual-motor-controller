#include "motor_config.h"
#include "board_config.h"

const MotorConfig g_motor_config[NUM_MOTORS] = {
    /* Motor 1: PB4 PWM (TIM3_CH1), PA5/PA7 dir, PC4/PC5 encoder */
    {
        .pwm_port    = MOTOR1_PWM_GPIO_PORT,
        .pwm_pin     = MOTOR1_PWM_PIN,
        .pwm_af      = GPIO_AF2_TIM3,
        .pwm_timer   = MOTOR1_PWM_TIMER,
        .pwm_channel = MOTOR1_PWM_CHANNEL,
        .dir_port    = MOTOR1_DIR_GPIO_PORT,
        .dir_a_pin   = MOTOR1_DIR_A_PIN,
        .dir_b_pin   = MOTOR1_DIR_B_PIN,
        .enc_port    = MOTOR1_ENC_GPIO_PORT,
        .enc_a_pin   = MOTOR1_ENC_A_PIN,
        .enc_b_pin   = MOTOR1_ENC_B_PIN,
    },
    /* Motor 2: PD12 PWM (TIM4_CH1), PD14/PD15 dir, PE9/PE11 encoder */
    {
        .pwm_port    = MOTOR2_PWM_GPIO_PORT,
        .pwm_pin     = MOTOR2_PWM_PIN,
        .pwm_af      = GPIO_AF2_TIM4,
        .pwm_timer   = MOTOR2_PWM_TIMER,
        .pwm_channel = MOTOR2_PWM_CHANNEL,
        .dir_port    = MOTOR2_DIR_GPIO_PORT,
        .dir_a_pin   = MOTOR2_DIR_A_PIN,
        .dir_b_pin   = MOTOR2_DIR_B_PIN,
        .enc_port    = MOTOR2_ENC_GPIO_PORT,
        .enc_a_pin   = MOTOR2_ENC_A_PIN,
        .enc_b_pin   = MOTOR2_ENC_B_PIN,
    },
};
