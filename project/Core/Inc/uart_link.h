#ifndef UART_LINK_H
#define UART_LINK_H

#include "stm32f4xx_hal.h"
#include <stddef.h>
#include <stdint.h>

void UART_Link_Init(UART_HandleTypeDef *huart);
void UART_Link_Service(void);
int UART_Link_ReadByte(uint8_t *byte);
HAL_StatusTypeDef UART_Link_Write(const uint8_t *data, size_t length);
HAL_StatusTypeDef UART_Link_WriteString(const char *text);
uint8_t UART_Link_TakeOverflow(void);

#endif /* UART_LINK_H */
