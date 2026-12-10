/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    spi.h
  * @brief   This file contains all the function prototypes for
  *          the spi.c file
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __SPI_H__
#define __SPI_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */
#include <stdbool.h>

/* USER CODE END Includes */

extern SPI_HandleTypeDef hspi1;
extern SPI_HandleTypeDef hspi2;
extern DMA_HandleTypeDef hdma_spi1_rx;
extern DMA_HandleTypeDef hdma_spi1_tx;

/* USER CODE BEGIN Private defines */
#define BUFFER_MAX_SIZE 32768U

/* USER CODE END Private defines */

void MX_SPI1_Init(void);

/* USER CODE BEGIN Prototypes */
typedef enum
{
  CAMERA_CAPTURE_OK = 0,
  CAMERA_CAPTURE_SPI_TRANSFER_FAILED,
  CAMERA_CAPTURE_CONTROLLER_NOT_RESPONDING,
  CAMERA_CAPTURE_SENSOR_NOT_RESPONDING,
  CAMERA_CAPTURE_TIMEOUT,
  CAMERA_CAPTURE_INVALID_FIFO_LENGTH,
  CAMERA_CAPTURE_DMA_START_FAILED
} CameraCaptureStatus_t;

typedef enum
{
  CAMERA_STAGE_IDLE = 0U,
  CAMERA_STAGE_CONTROLLER_CHECK,
  CAMERA_STAGE_SENSOR_CHECK,
  CAMERA_STAGE_WAIT_CAPTURE,
  CAMERA_STAGE_READ_FIFO_LENGTH,
  CAMERA_STAGE_START_DMA,
  CAMERA_STAGE_DMA_ACTIVE,
  CAMERA_STAGE_DMA_COMPLETE,
  CAMERA_STAGE_READ_FIFO,
  CAMERA_STAGE_SEND_ESP32,
  CAMERA_STAGE_DONE,
  CAMERA_STAGE_FAILED
} CameraCaptureStage_t;

extern uint8_t *picbuf;
extern volatile bool receive_OK;
extern volatile uint32_t jpeglen;
extern volatile CameraCaptureStage_t cameraCaptureStage;
extern volatile uint8_t cameraTestRegister;
HAL_StatusTypeDef SPI1_TransferByte(uint8_t txData, uint8_t *rxData);
bool DMA1_RX(uint8_t *buffer, uint32_t length);
extern volatile uint32_t sendlen;
CameraCaptureStatus_t SingleCapTransfer(void);
bool SendImageToESP(const uint8_t *buffer, uint32_t length);

/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __SPI_H__ */
