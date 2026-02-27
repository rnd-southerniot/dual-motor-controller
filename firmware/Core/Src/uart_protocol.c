#include "uart_protocol.h"
#include "board_config.h"
#include <string.h>
#include <stdio.h>
#include <stdarg.h>

static UART_HandleTypeDef g_uart;
static char g_rx_buf[UART_RX_BUF_LEN];
static uint16_t g_rx_pos;
static char g_tx_buf[UART_TX_BUF_LEN];

/* Interrupt-driven RX ring buffer.
 * ISR writes bytes here so nothing is lost during blocking TX. */
static volatile uint8_t  g_rx_ring[UART_RX_RING_SIZE];
static volatile uint16_t g_rx_ring_head;   /* ISR writes here */
static volatile uint16_t g_rx_ring_tail;   /* PollRx reads here */

void UART_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART1_CLK_ENABLE();

    gpio.Pin       = UART_TX_PIN | UART_RX_PIN;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_PULLUP;
    gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = UART_AF;
    HAL_GPIO_Init(UART_GPIO_PORT, &gpio);

    g_uart.Instance          = UART_INSTANCE;
    g_uart.Init.BaudRate     = UART_BAUD;
    g_uart.Init.WordLength   = UART_WORDLENGTH_8B;
    g_uart.Init.StopBits     = UART_STOPBITS_1;
    g_uart.Init.Parity       = UART_PARITY_NONE;
    g_uart.Init.Mode         = UART_MODE_TX_RX;
    g_uart.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    g_uart.Init.OverSampling = UART_OVERSAMPLING_16;
    HAL_UART_Init(&g_uart);

    g_rx_pos = 0;
    g_rx_ring_head = 0;
    g_rx_ring_tail = 0;

    /* Enable RXNE interrupt so bytes are captured even during TX */
    HAL_NVIC_SetPriority(USART1_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
    __HAL_UART_ENABLE_IT(&g_uart, UART_IT_RXNE);
}

void UART_Send(const char *str)
{
    uint16_t len = (uint16_t)strlen(str);
    /* Use 200ms timeout so long responses like HELP (>500 bytes) don't truncate.
     * At 115200 baud, 500 bytes = ~43ms; 50ms was too close to the boundary. */
    HAL_UART_Transmit(&g_uart, (const uint8_t *)str, len, 200);
}

void UART_Sendf(const char *fmt, ...)
{
    va_list args;
    int len;

    va_start(args, fmt);
    len = vsnprintf(g_tx_buf, sizeof(g_tx_buf), fmt, args);
    va_end(args);

    if (len > 0) {
        if ((uint16_t)len > sizeof(g_tx_buf) - 1U) {
            len = (int)(sizeof(g_tx_buf) - 1U);
        }
        HAL_UART_Transmit(&g_uart, (const uint8_t *)g_tx_buf, (uint16_t)len, 50);
    }
}

void UART_PollRx(void)
{
    /* Read bytes from the ISR ring buffer instead of HAL_UART_Receive */
    while (g_rx_ring_tail != g_rx_ring_head) {
        uint8_t ch = g_rx_ring[g_rx_ring_tail];
        g_rx_ring_tail = (g_rx_ring_tail + 1U) % UART_RX_RING_SIZE;

        if (ch == '\n' || ch == '\r') {
            if (g_rx_pos > 0) {
                g_rx_buf[g_rx_pos] = '\0';
                UART_ProcessCommand(g_rx_buf);
                g_rx_pos = 0;
            }
        } else if (g_rx_pos < UART_RX_BUF_LEN - 1U) {
            g_rx_buf[g_rx_pos++] = (char)ch;
        }
    }
}

UART_HandleTypeDef *UART_GetHandle(void)
{
    return &g_uart;
}

/* USART1 interrupt handler — captures RX bytes into ring buffer */
void USART1_IRQHandler(void)
{
    uint32_t sr = UART_INSTANCE->SR;

    /* RXNE: byte available */
    if (sr & USART_SR_RXNE) {
        uint8_t ch = (uint8_t)(UART_INSTANCE->DR & 0xFFU);
        uint16_t next = (g_rx_ring_head + 1U) % UART_RX_RING_SIZE;
        if (next != g_rx_ring_tail) {
            g_rx_ring[g_rx_ring_head] = ch;
            g_rx_ring_head = next;
        }
    }

    /* Clear overrun error (reading SR then DR clears it) */
    if (sr & USART_SR_ORE) {
        (void)UART_INSTANCE->DR;
    }
}
