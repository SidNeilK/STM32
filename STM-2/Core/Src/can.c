/* CAN1 driver: receives GPS packets from the external GPS board.
 * Polled (no CAN interrupt), so stm32l4xx_it.c needs no changes. */
#include "can.h"
#include <stdio.h>
#include <string.h>

HAL_StatusTypeDef CAN_GPS_Start(void)
{
  CAN_FilterTypeDef filter = {0};

  if (HAL_CAN_GetState(&hcan1) == HAL_CAN_STATE_LISTENING)
  {
    return HAL_OK;
  }
  if (HAL_CAN_GetState(&hcan1) != HAL_CAN_STATE_RESET)
  {
    (void)HAL_CAN_DeInit(&hcan1); /* retry after an earlier failure */
  }

  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = GPS_CAN_PRESCALER;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_2TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_13TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = DISABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = DISABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    return HAL_ERROR;
  }

  filter.FilterBank = 0;
  filter.FilterMode = CAN_FILTERMODE_IDMASK;
  filter.FilterScale = CAN_FILTERSCALE_32BIT;
  filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
  filter.FilterActivation = ENABLE;
  filter.SlaveStartFilterBank = 14;
  if (HAL_CAN_ConfigFilter(&hcan1, &filter) != HAL_OK)
  {
    return HAL_ERROR;
  }

  return HAL_CAN_Start(&hcan1);
}

HAL_StatusTypeDef CAN_GPS_Receive(CAN_RxHeaderTypeDef *header, uint8_t data[8])
{
  if (HAL_CAN_GetRxFifoFillLevel(&hcan1, CAN_RX_FIFO0) == 0U)
  {
    return HAL_BUSY;
  }
  if (HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, header, data) != HAL_OK)
  {
    return HAL_ERROR;
  }
  return HAL_OK;
}

static uint8_t IsDigit(uint8_t value)
{
  return value >= (uint8_t)'0' && value <= (uint8_t)'9';
}

/* GPS Board v3.0 sends "LA00.00N" and "LO000.0E" as separate CAN frames. */
uint8_t CAN_GPS_FormatCoordinates(char *out, size_t size,
                                  const uint8_t latitude[8],
                                  const uint8_t longitude[8])
{
  char latText[6];
  char lonText[6];

  if (out == NULL || size == 0U || latitude == NULL || longitude == NULL ||
      memcmp(latitude, "LA", 2U) != 0 ||
      memcmp(longitude, "LO", 2U) != 0 ||
      !IsDigit(latitude[2]) || !IsDigit(latitude[3]) ||
      latitude[4] != (uint8_t)'.' || !IsDigit(latitude[5]) ||
      !IsDigit(latitude[6]) ||
      (latitude[7] != (uint8_t)'N' && latitude[7] != (uint8_t)'S') ||
      !IsDigit(longitude[2]) || !IsDigit(longitude[3]) ||
      !IsDigit(longitude[4]) || longitude[5] != (uint8_t)'.' ||
      !IsDigit(longitude[6]) ||
      (longitude[7] != (uint8_t)'E' && longitude[7] != (uint8_t)'W'))
  {
    return 0U;
  }

  memcpy(latText, &latitude[2], 5U);
  latText[5] = '\0';
  memcpy(lonText, &longitude[2], 5U);
  lonText[5] = '\0';

  if (strcmp(latText, "00.00") == 0 && latitude[7] == (uint8_t)'N' &&
      strcmp(lonText, "000.0") == 0 && longitude[7] == (uint8_t)'E')
  {
    (void)snprintf(out, size,
                   "\r\nGPS: NO LOCK\r\nGPS LA%s%cLO%s%c\r\n",
                   latText, latitude[7], lonText, longitude[7]);
  }
  else
  {
    (void)snprintf(out, size,
                   "\r\nLatitude: %s %c, Longitude: %s %c\r\n",
                   latText, latitude[7], lonText, longitude[7]);
  }
  return 1U;
}
