#ifndef REII_RF_STM32_H
#define REII_RF_STM32_H

#include "stm32f4xx_hal.h"

/* Call after CubeMX initialises GPIO, SPI2 and USART1. This owns the main loop. */
void reii_rf_stm32_run(SPI_HandleTypeDef *spi, UART_HandleTypeDef *uart);

#endif
