#include "reii_rf_stm32.h"

static void initialise_pins(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    /* Set the radio's idle levels before enabling the outputs. */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_6, GPIO_PIN_RESET);

    GPIO_InitTypeDef output = {
        .Pin = GPIO_PIN_12,
        .Mode = GPIO_MODE_OUTPUT_PP,
        .Pull = GPIO_NOPULL,
        .Speed = GPIO_SPEED_FREQ_LOW,
    };
    HAL_GPIO_Init(GPIOB, &output);
    output.Pin = GPIO_PIN_6;
    HAL_GPIO_Init(GPIOC, &output);

    GPIO_InitTypeDef spi_pins = {
        .Pin = GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15,
        .Mode = GPIO_MODE_AF_PP,
        .Pull = GPIO_NOPULL,
        .Speed = GPIO_SPEED_FREQ_MEDIUM,
        .Alternate = GPIO_AF5_SPI2,
    };
    HAL_GPIO_Init(GPIOB, &spi_pins);

    GPIO_InitTypeDef uart_pins = {
        .Pin = GPIO_PIN_9 | GPIO_PIN_10,
        .Mode = GPIO_MODE_AF_PP,
        .Pull = GPIO_PULLUP,
        .Speed = GPIO_SPEED_FREQ_LOW,
        .Alternate = GPIO_AF7_USART1,
    };
    HAL_GPIO_Init(GPIOA, &uart_pins);
}

void SysTick_Handler(void)
{
    HAL_IncTick();
}

int main(void)
{
    /* Start from reset with the 16 MHz HSI and undivided APB clocks. */
    HAL_Init();
    initialise_pins();
    __HAL_RCC_SPI2_CLK_ENABLE();
    __HAL_RCC_USART1_CLK_ENABLE();

    SPI_HandleTypeDef spi = {
        .Instance = SPI2,
        .Init = {
            .Mode = SPI_MODE_MASTER,
            .Direction = SPI_DIRECTION_2LINES,
            .DataSize = SPI_DATASIZE_8BIT,
            .CLKPolarity = SPI_POLARITY_LOW,
            .CLKPhase = SPI_PHASE_1EDGE,
            .NSS = SPI_NSS_SOFT,
            /* Use a 250 kHz SPI clock for the wired radio bench. */
            .BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64,
            .FirstBit = SPI_FIRSTBIT_MSB,
            .TIMode = SPI_TIMODE_DISABLE,
            .CRCCalculation = SPI_CRCCALCULATION_DISABLE,
        },
    };
    UART_HandleTypeDef uart = {
        .Instance = USART1,
        .Init = {
            .BaudRate = 115200,
            .WordLength = UART_WORDLENGTH_8B,
            .StopBits = UART_STOPBITS_1,
            .Parity = UART_PARITY_NONE,
            .Mode = UART_MODE_TX_RX,
            .HwFlowCtl = UART_HWCONTROL_NONE,
            .OverSampling = UART_OVERSAMPLING_16,
        },
    };

    if (HAL_UART_Init(&uart) == HAL_OK && HAL_SPI_Init(&spi) == HAL_OK) {
        reii_rf_stm32_run(&spi, &uart);
    }
    for (;;) {
    }
}
