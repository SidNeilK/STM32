#ifndef SRAM_H
#define SRAM_H

#include <stdbool.h>
#include <stdint.h>
#include "stm32l4xx_hal.h"

HAL_StatusTypeDef SRAM_Init(void);
HAL_StatusTypeDef SRAM_ReadByte(uint32_t address, uint8_t *value);
HAL_StatusTypeDef SRAM_WriteByte(uint32_t address, uint8_t value);
bool SRAM_SelfTest(void);

#endif
