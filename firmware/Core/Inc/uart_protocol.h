#ifndef UART_PROTOCOL_H
#define UART_PROTOCOL_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

void UART_Init(void);
void UART_Send(const char *str);
void UART_Sendf(const char *fmt, ...);
void UART_PollRx(void);

/* Command callback — implemented in main.c */
void UART_ProcessCommand(const char *cmd);

/* Access to UART handle for HAL operations */
UART_HandleTypeDef *UART_GetHandle(void);

#endif /* UART_PROTOCOL_H */
