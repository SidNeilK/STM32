#ifndef CAN_H
#define CAN_H

#include "main.h"
#include <stddef.h>
#include <stdint.h>

/* 16 MHz PCLK1: 16 TQ/bit, 100 kbit/s, 87.5% sample point. */
#define GPS_CAN_PRESCALER 10U
#define GPS_CAN_ID        0x101U

extern CAN_HandleTypeDef hcan1;

HAL_StatusTypeDef CAN_GPS_Start(void);
HAL_StatusTypeDef CAN_GPS_Receive(CAN_RxHeaderTypeDef *header, uint8_t data[8]);
uint8_t CAN_GPS_FormatCoordinates(char *out, size_t size,
                                  const uint8_t latitude[8],
                                  const uint8_t longitude[8]);

#endif /* CAN_H */
