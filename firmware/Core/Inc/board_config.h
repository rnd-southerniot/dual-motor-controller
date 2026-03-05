#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

#include "stm32f4xx_hal.h"

/* ---- Clock configuration ---- */
#define HSE_FREQ_HZ             8000000U
#define SYSCLK_FREQ_HZ         180000000U
#define AHB_FREQ_HZ            180000000U
#define APB1_FREQ_HZ           45000000U
#define APB2_FREQ_HZ           90000000U
/* APB1 timer clock = APB1 * 2 = 90 MHz (prescaler > 1) */
#define APB1_TIMER_FREQ_HZ     90000000U

/* ---- Motor 1 PWM (TIM3 CH1 on PB4) ---- */
#define MOTOR1_PWM_GPIO_PORT    GPIOB
#define MOTOR1_PWM_PIN          GPIO_PIN_4
#define MOTOR1_PWM_AF           GPIO_AF2_TIM3
#define MOTOR1_PWM_TIMER        TIM3
#define MOTOR1_PWM_CHANNEL      TIM_CHANNEL_1

/* ---- Motor 2 PWM (TIM4 CH2 on PB7) ---- */
#define MOTOR2_PWM_GPIO_PORT    GPIOB
#define MOTOR2_PWM_PIN          GPIO_PIN_7
#define MOTOR2_PWM_AF           GPIO_AF2_TIM4
#define MOTOR2_PWM_TIMER        TIM4
#define MOTOR2_PWM_CHANNEL      TIM_CHANNEL_2

/* ---- Common PWM parameters ---- */
#define MOTOR_PWM_PRESCALER     0U
#define MOTOR_PWM_PERIOD        4499U   /* 90 MHz / 4500 = 20 kHz */
#define MOTOR_PWM_MIN_PERMILLE  (-1000)
#define MOTOR_PWM_MAX_PERMILLE  1000
#define MOTOR_DEADZONE_PWM      430     /* Min PWM to overcome friction */
#define MOTOR_DEADZONE_THRESH   30      /* Commands below this are treated as zero */

/* ---- Motor 1 direction (PA5=IN1, PA7=IN2) ---- */
/* A/B swapped so positive PWM = forward (toward front of robot) */
#define MOTOR1_DIR_GPIO_PORT    GPIOA
#define MOTOR1_DIR_A_PIN        GPIO_PIN_7
#define MOTOR1_DIR_B_PIN        GPIO_PIN_5

/* ---- Motor 2 direction (PD4=IN1, PD5=IN2) ---- */
/* A/B swapped so positive PWM = forward (toward front of robot) */
#define MOTOR2_DIR_GPIO_PORT    GPIOD
#define MOTOR2_DIR_A_PIN        GPIO_PIN_5
#define MOTOR2_DIR_B_PIN        GPIO_PIN_4

/* ---- Motor 1 encoder (PC4=ChA, PC5=ChB) ---- */
/* A/B swapped to match motor direction swap (positive PWM = positive encoder) */
#define MOTOR1_ENC_GPIO_PORT    GPIOC
#define MOTOR1_ENC_A_PIN        GPIO_PIN_4
#define MOTOR1_ENC_B_PIN        GPIO_PIN_5

/* ---- Motor 2 encoder (PB9=ChA, PB8=ChB) ---- */
/* A/B swapped to match motor direction swap (positive PWM = positive encoder) */
#define MOTOR2_ENC_GPIO_PORT    GPIOB
#define MOTOR2_ENC_A_PIN        GPIO_PIN_8
#define MOTOR2_ENC_B_PIN        GPIO_PIN_9

/* ---- UART (USART1: PA9=TX, PA10=RX) ---- */
#define UART_INSTANCE           USART1
#define UART_GPIO_PORT          GPIOA
#define UART_TX_PIN             GPIO_PIN_9
#define UART_RX_PIN             GPIO_PIN_10
#define UART_AF                 GPIO_AF7_USART1
#define UART_BAUD               115200U

/* ---- LEDs ---- */
#define STATUS_LED              LED3    /* PG13 */
#define HEARTBEAT_LED           LED4    /* PG14 */

/* ---- Motor specs (GB37Y3530 / FIT0186 class) ---- */
#define MOTOR_SPEC_NOLOAD_RPM   251.0f
#define ENCODER_CPR             2231U   /* measured: 4x quadrature decoding */
#define MOTOR_MAX_SPEED_CPS     ((MOTOR_SPEC_NOLOAD_RPM * (float)ENCODER_CPR) / 60.0f)

/* ---- Timing ---- */
#define ENCODER_POLL_MS         1U      /* 1 kHz encoder polling */
#define CONTROL_LOOP_MS         4U      /* 250 Hz control loop */
#define TELEMETRY_MS            20U     /* 50 Hz telemetry */
#define HEARTBEAT_MS            250U    /* 4 Hz heartbeat */

/* ---- UART buffer ---- */
#define UART_RX_BUF_LEN        128U
#define UART_TX_BUF_LEN        256U
#define UART_RX_RING_SIZE      256U    /* ISR ring buffer for RX */

/* ---- Default control gains ---- */
#define DEFAULT_SPEED_KP        0.50f
#define DEFAULT_SPEED_KI        1.75f
#define DEFAULT_SPEED_KD        0.00f
#define DEFAULT_POSITION_KP     1.45f
#define DEFAULT_POSITION_KI     0.00f
#define DEFAULT_POSITION_KD     0.12f

/* ---- Safety thresholds ---- */
#define SAFETY_STALL_TIMEOUT_MS     3000U
#define SAFETY_CMD_TIMEOUT_MS       10000U
#define SAFETY_WINDUP_TIMEOUT_MS    2000U

/* ---- Function prototypes ---- */
void Board_ClockConfig(void);
void Board_GpioInit(void);

#endif /* BOARD_CONFIG_H */
