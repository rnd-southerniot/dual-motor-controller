#include "motor_driver.h"
#include "motor_config.h"
#include "board_config.h"
#include "uart_protocol.h"

static int16_t clamp_pwm(int32_t val)
{
    if (val > MOTOR_PWM_MAX_PERMILLE) return (int16_t)MOTOR_PWM_MAX_PERMILLE;
    if (val < MOTOR_PWM_MIN_PERMILLE) return (int16_t)MOTOR_PWM_MIN_PERMILLE;
    return (int16_t)val;
}

static int32_t abs_i32(int32_t v) { return (v < 0) ? -v : v; }

void Motor_Init(MotorDriver *drv, const MotorConfig *cfg)
{
    GPIO_InitTypeDef gpio = {0};
    TIM_OC_InitTypeDef oc = {0};
    HAL_StatusTypeDef rc;

    /* Store per-instance pin config */
    drv->pwm_channel = cfg->pwm_channel;
    drv->dir_port    = cfg->dir_port;
    drv->dir_a_pin   = cfg->dir_a_pin;
    drv->dir_b_pin   = cfg->dir_b_pin;

    /* Direction pins */
    gpio.Pin   = cfg->dir_a_pin | cfg->dir_b_pin;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(cfg->dir_port, &gpio);
    HAL_GPIO_WritePin(cfg->dir_port,
                      cfg->dir_a_pin | cfg->dir_b_pin, GPIO_PIN_RESET);

    /* PWM pin */
    gpio.Pin       = cfg->pwm_pin;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = cfg->pwm_af;
    HAL_GPIO_Init(cfg->pwm_port, &gpio);

    /* Timer PWM configuration */
    drv->htim.Instance               = cfg->pwm_timer;
    drv->htim.Init.Prescaler         = MOTOR_PWM_PRESCALER;
    drv->htim.Init.CounterMode       = TIM_COUNTERMODE_UP;
    drv->htim.Init.Period            = MOTOR_PWM_PERIOD;
    drv->htim.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    drv->htim.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    rc = HAL_TIM_PWM_Init(&drv->htim);
    drv->init_rc_pwm = rc;

    oc.OCMode     = TIM_OCMODE_PWM1;
    oc.Pulse      = 0;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    rc = HAL_TIM_PWM_ConfigChannel(&drv->htim, &oc, cfg->pwm_channel);
    drv->init_rc_ch = rc;

    rc = HAL_TIM_PWM_Start(&drv->htim, cfg->pwm_channel);
    drv->init_rc_start = rc;

    drv->current_pwm = 0;
    drv->ready = 1;
}

void Motor_SetOutput(MotorDriver *drv, int16_t pwm_permille)
{
    uint32_t pulse;
    int16_t bounded;

    if (!drv->ready) return;

    bounded = clamp_pwm((int32_t)pwm_permille);

    if (bounded > 0) {
        HAL_GPIO_WritePin(drv->dir_port, drv->dir_a_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(drv->dir_port, drv->dir_b_pin, GPIO_PIN_RESET);
    } else if (bounded < 0) {
        HAL_GPIO_WritePin(drv->dir_port, drv->dir_a_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(drv->dir_port, drv->dir_b_pin, GPIO_PIN_SET);
    } else {
        HAL_GPIO_WritePin(drv->dir_port,
                          drv->dir_a_pin | drv->dir_b_pin, GPIO_PIN_RESET);
    }

    pulse = (uint32_t)(abs_i32((int32_t)bounded) * (int32_t)(MOTOR_PWM_PERIOD + 1U)) / 1000U;
    if (pulse > MOTOR_PWM_PERIOD) {
        pulse = MOTOR_PWM_PERIOD;
    }
    __HAL_TIM_SET_COMPARE(&drv->htim, drv->pwm_channel, pulse);

    drv->current_pwm = bounded;
}

void Motor_Stop(MotorDriver *drv)
{
    if (!drv->ready) return;
    HAL_GPIO_WritePin(drv->dir_port,
                      drv->dir_a_pin | drv->dir_b_pin, GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(&drv->htim, drv->pwm_channel, 0);
    drv->current_pwm = 0;
}

void Motor_EmergencyStop(MotorDriver *drv)
{
    if (!drv->ready) return;
    /* Active brake: both direction pins high */
    HAL_GPIO_WritePin(drv->dir_port,
                      drv->dir_a_pin | drv->dir_b_pin, GPIO_PIN_SET);
    __HAL_TIM_SET_COMPARE(&drv->htim, drv->pwm_channel, MOTOR_PWM_PERIOD);
    drv->current_pwm = 0;
}

int16_t Motor_GetPWM(const MotorDriver *drv)
{
    return drv->current_pwm;
}

void Motor_DebugDump(const MotorDriver *drv)
{
    TIM_TypeDef *tim = drv->htim.Instance;
    uint32_t ccr = __HAL_TIM_GET_COMPARE(&drv->htim, drv->pwm_channel);

    UART_Sendf("MOTOR_DEBUG HAL: pwm_init=%d ch_cfg=%d start=%d\r\n",
               (int)drv->init_rc_pwm, (int)drv->init_rc_ch,
               (int)drv->init_rc_start);
    UART_Sendf("MOTOR_DEBUG TIM: CR1=0x%04lX ARR=%lu PSC=%lu CNT=%lu\r\n",
               (unsigned long)tim->CR1, (unsigned long)tim->ARR,
               (unsigned long)tim->PSC, (unsigned long)tim->CNT);
    UART_Sendf("MOTOR_DEBUG TIM: CCR=%lu CCER=0x%04lX\r\n",
               (unsigned long)ccr, (unsigned long)tim->CCER);
    UART_Sendf("MOTOR_DEBUG DIR: IN1=%lu IN2=%lu PWM=%d\r\n",
               (unsigned long)((drv->dir_port->ODR >> __builtin_ctz(drv->dir_a_pin)) & 1),
               (unsigned long)((drv->dir_port->ODR >> __builtin_ctz(drv->dir_b_pin)) & 1),
               (int)drv->current_pwm);
}
