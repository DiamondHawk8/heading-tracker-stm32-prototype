#ifndef RAW_SENSOR_APP_H
#define RAW_SENSOR_APP_H
#include "stm32l4xx_hal.h"
void RawSensorApp_Init(UART_HandleTypeDef *uart);
void RawSensorApp_Poll(void);
#endif
