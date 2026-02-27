#include "board_config.h"
#include "stm32f429i_discovery.h"

void Board_ClockConfig(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    /* HSE 8 MHz -> PLL 180 MHz: (8/8)*360/2 = 180 */
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState       = RCC_HSE_ON;
    osc.PLL.PLLState   = RCC_PLL_ON;
    osc.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLM       = 8;
    osc.PLL.PLLN       = 360;
    osc.PLL.PLLP       = RCC_PLLP_DIV2;
    osc.PLL.PLLQ       = 7;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
        while (1) {}
    }

    if (HAL_PWREx_EnableOverDrive() != HAL_OK) {
        while (1) {}
    }

    /* HCLK=180, APB1=45, APB2=90 */
    clk.ClockType      = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK |
                          RCC_CLOCKTYPE_PCLK1  | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV4;
    clk.APB2CLKDivider = RCC_HCLK_DIV2;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_5) != HAL_OK) {
        while (1) {}
    }
}

void Board_GpioInit(void)
{
    /* Enable GPIO clocks for all used ports */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();   /* Motor 2 PWM + direction */
    __HAL_RCC_GPIOE_CLK_ENABLE();   /* Motor 2 encoder */
    __HAL_RCC_GPIOG_CLK_ENABLE();

    /* Enable timer clocks for both motors */
    __HAL_RCC_TIM3_CLK_ENABLE();    /* Motor 1 PWM */
    __HAL_RCC_TIM4_CLK_ENABLE();    /* Motor 2 PWM */

    /* LEDs and button via BSP */
    BSP_LED_Init(STATUS_LED);
    BSP_LED_Init(HEARTBEAT_LED);
    BSP_PB_Init(BUTTON_KEY, BUTTON_MODE_GPIO);
}
