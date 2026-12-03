#include "spiBus.h"
#include "main.h"

extern SPI_HandleTypeDef hspi3;

void spiBusInit(void)
{
    HAL_GPIO_WritePin(SPI3_CS_GPIO_Port, SPI3_CS_Pin, GPIO_PIN_SET);
}

uint8_t spiBusTransfer(const uint8_t *tx, uint16_t txLength,
                       uint8_t *rx, uint16_t rxLength)
{
    HAL_StatusTypeDef status = HAL_OK;

    if ((txLength == 0u && rxLength == 0u) ||
        (txLength != 0u && tx == NULL) ||
        (rxLength != 0u && rx == NULL)) {
        return 0;
    }

    HAL_GPIO_WritePin(SPI3_CS_GPIO_Port, SPI3_CS_Pin, GPIO_PIN_RESET);

    if (txLength != 0u) {
        status = HAL_SPI_Transmit(&hspi3, (uint8_t *)tx, txLength,
                                  SPI_BUS_TIMEOUT_MS);
    }
    if (status == HAL_OK && rxLength != 0u) {
        status = HAL_SPI_Receive(&hspi3, rx, rxLength, SPI_BUS_TIMEOUT_MS);
    }

    HAL_GPIO_WritePin(SPI3_CS_GPIO_Port, SPI3_CS_Pin, GPIO_PIN_SET);
    return status == HAL_OK;
}
