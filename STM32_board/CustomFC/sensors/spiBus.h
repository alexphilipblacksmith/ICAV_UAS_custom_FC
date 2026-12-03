#ifndef SPIBUS_H
#define SPIBUS_H

#include "stm32f4xx_hal.h"

// SPI3 IMU bus. SPI3 and the PB6 chip-select GPIO are configured by CubeMX.
#define SPI_BUS_TIMEOUT_MS 10u

void spiBusInit(void); // Leave the ICM42688P deselected (CS high).

// One chip-select window: send tx bytes, then clock in rxLength bytes.
// Either phase may be empty. Returns 1 on success, 0 on HAL/argument error.
uint8_t spiBusTransfer(const uint8_t *tx, uint16_t txLength,
                       uint8_t *rx, uint16_t rxLength);

#endif
