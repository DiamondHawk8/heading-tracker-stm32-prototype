#ifndef HEADING_APP_H
#define HEADING_APP_H
#include "stm32l4xx_hal.h"
void HeadingApp_Init(UART_HandleTypeDef *uart);
void HeadingApp_Poll(void);
#endif
