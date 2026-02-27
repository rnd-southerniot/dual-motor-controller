#include "motor_driver.h"
#include "board_config.h"
#include "uart_protocol.h"

static int16_t clamp_pwm(int32_t val)
{
    if (val > MOTOR_PWM_MAX_PERMILLE) return (int16_t)MOTOR_PWM_MAX_PERMILLE;
    if (val < MOTOR_PWM_MIN_PERMILLE) return (int16_t)MOTOR_PWM_MIN_PERMILLE;
    return (int16_t)val;
}

static int32_t abs_i32(int32_t v) { return (v < 0) ? -v : v; }

void Motor_Init(MotorDriver *drv)
{
    GPIO_InitTypeDef gpio = {0};
    TIM_OC_InitTypeDef oc = {0};
    HAL_StatusTypeDef rc;

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_TIM3_CLK_ENABLE();

    /* Direction pins: PA5 (IN1), PA7 (IN2) */
    gpio.Pin   = MOTOR_DIR_A_PIN | MOTOR_DIR_B_PIN;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(MOTOR_DIR_GPIO_PORT, &gpio);
    HAL_GPIO_WritePin(MOTOR_DIR_GPIO_PORT,
                      MOTOR_DIR_A_PIN | MOTOR_DIR_B_PIN, GPIO_PIN_RESET);

    /* PWM pin: PB4 -> TIM3_CH1 */
    gpio.Pin       = MOTOR_PWM_PIN;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = MOTOR_PWM_AF;
    HAL_GPIO_Init(MOTOR_PWM_GPIO_PORT, &gpio);

    /* TIM3 PWM configuration */
    drv->htim.Instance               = MOTOR_PWM_TIMER;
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
    rc = HAL_TIM_PWM_ConfigChannel(&drv->htim, &oc, MOTOR_PWM_CHANNEL);
    drv->init_rc_ch = rc;

    rc = HAL_TIM_PWM_Start(&drv->htim, MOTOR_PWM_CHANNEL);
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
        HAL_GPIO_WritePin(MOTOR_DIR_GPIO_PORT, MOTOR_DIR_A_PIN, GPIO_PIN_SET);
        HAL_GPIO_WritePin(MOTOR_DIR_GPIO_PORT, MOTOR_DIR_B_PIN, GPIO_PIN_RESET);
    } else if (bounded < 0) {
        HAL_GPIO_WritePin(MOTOR_DIR_GPIO_PORT, MOTOR_DIR_A_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(MOTOR_DIR_GPIO_PORT, MOTOR_DIR_B_PIN, GPIO_PIN_SET);
    } else {
        HAL_GPIO_WritePin(MOTOR_DIR_GPIO_PORT,
                          MOTOR_DIR_A_PIN | MOTOR_DIR_B_PIN, GPIO_PIN_RESET);
    }

    pulse = (uint32_t)(abs_i32((int32_t)bounded) * (int32_t)(MOTOR_PWM_PERIOD + 1U)) / 1000U;
    if (pulse > MOTOR_PWM_PERIOD) {
        pulse = MOTOR_PWM_PERIOD;
    }
    __HAL_TIM_SET_COMPARE(&drv->htim, MOTOR_PWM_CHANNEL, pulse);

    drv->current_pwm = bounded;
}

void Motor_Stop(MotorDriver *drv)
{
    if (!drv->ready) return;
    HAL_GPIO_WritePin(MOTOR_DIR_GPIO_PORT,
                      MOTOR_DIR_A_PIN | MOTOR_DIR_B_PIN, GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(&drv->htim, MOTOR_PWM_CHANNEL, 0);
    drv->current_pwm = 0;
}

void Motor_EmergencyStop(MotorDriver *drv)
{
    if (!drv->ready) return;
    /* Active brake: both direction pins high */
    HAL_GPIO_WritePin(MOTOR_DIR_GPIO_PORT,
                      MOTOR_DIR_A_PIN | MOTOR_DIR_B_PIN, GPIO_PIN_SET);
    __HAL_TIM_SET_COMPARE(&drv->htim, MOTOR_PWM_CHANNEL, MOTOR_PWM_PERIOD);
    drv->current_pwm = 0;
}

int16_t Motor_GetPWM(const MotorDriver *drv)
{
    return drv->current_pwm;
}

void Motor_DebugDump(const MotorDriver *drv)
{
    TIM_TypeDef *tim = MOTOR_PWM_TIMER;
    uint32_t moder   = MOTOR_PWM_GPIO_PORT->MODER;
    uint32_t afrl    = MOTOR_PWM_GPIO_PORT->AFR[0];
    uint32_t dir_odr = MOTOR_DIR_GPIO_PORT->ODR;

    /* PB4 = bit positions 8:9 in MODER, bits 16:19 in AFR[0] */
    uint32_t pb4_moder = (moder >> (4 * 2)) & 0x3;
    uint32_t pb4_af    = (afrl >> (4 * 4)) & 0xF;

    uint32_t pa5_odr = (dir_odr >> 5) & 1;
    uint32_t pa7_odr = (dir_odr >> 7) & 1;

    UART_Sendf("MOTOR_DEBUG HAL: pwm_init=%d ch_cfg=%d start=%d\r\n",
               (int)drv->init_rc_pwm, (int)drv->init_rc_ch,
               (int)drv->init_rc_start);
    UART_Sendf("MOTOR_DEBUG TIM3: CR1=0x%04lX ARR=%lu PSC=%lu CNT=%lu\r\n",
               (unsigned long)tim->CR1, (unsigned long)tim->ARR,
               (unsigned long)tim->PSC, (unsigned long)tim->CNT);
    UART_Sendf("MOTOR_DEBUG TIM3: CCR1=%lu CCER=0x%04lX\r\n",
               (unsigned long)tim->CCR1, (unsigned long)tim->CCER);
    UART_Sendf("MOTOR_DEBUG PB4: MODER=%lu AF=%lu (expect MODER=2 AF=2)\r\n",
               (unsigned long)pb4_moder, (unsigned long)pb4_af);
    UART_Sendf("MOTOR_DEBUG DIR: PA5(IN1)=%lu PA7(IN2)=%lu  PWM=%d\r\n",
               (unsigned long)pa5_odr, (unsigned long)pa7_odr,
               (int)drv->current_pwm);
}
